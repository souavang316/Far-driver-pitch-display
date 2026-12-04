// ============================================================================
// fd_write.cpp — see fd_write.h. Also logs a read-only report of the allow-listed
// registers once per boot, so they can be compared with the FarDriver app.
// ============================================================================
#include "fd_write.h"
#include "fd_proto.h"
#include "fd_mirror.h"
#include "fd_ble.h"
#include "app_state.h"
#include "ridelog.h"
#include <SD_MMC.h>
#include <esp_heap_caps.h>

int fdIdx(const char* key);                // main.cpp

// maxRel: largest change per save as a fraction of the controller value (0 = any)
// maxAbs: largest change per save in the card's units (0 = any)
struct Allow { const char* key; float lo, hi; float maxRel, maxAbs; const char* label; };
static const Allow ALLOW[] = {
    { "th_start", 0.50f, 2.00f, 0,     0, "THR LOW" },
    { "th_end",   2.50f, 4.90f, 0,     0, "THR HIGH" },
    { "line_max", 10,    450,   0.25f, 0, "LINE A" },
    { "p_cmline", 10,    450,   0.25f, 0, "BOOST LINE" },
    { "p_cmph",   10,    850,   0.25f, 0, "BOOST PH" },
    { "t_decel",  4,     224,   0,     0, "DEC" },
    { "t_return", 0,     192,   0,     0, "RETURN" },
    { "ph_max",   10,    850,   0.25f, 0, "PHASE A" },
    { "t_accel",  2,     224,   0,     0, "ACC" },
    // regen: reg 0x30 / 0x31, whole word = amps (confirmed: app change 10/15 -> 5/10 showed up as 0x30 10->5, 0x31 15->10)
    { "ebs_amp",  0,     30,    0,     5, "BRAKE A" },
    { "r_maxbrk", 0,     30,    0,     5, "MAX BRAKE A" },
};
#define ALLOW_N (sizeof(ALLOW) / sizeof(ALLOW[0]))
static const uint8_t ALLOWED_ADDR[] = { 0x08, 0x19, 0x1A, 0x26, 0x27, 0x2B, 0x2C, 0x2D, 0x2F, 0x30, 0x31 };   // 0x1A: REGEN button only
#define REG_BRAKE    0x30
#define REG_MAXBRAKE 0x31
#define REG_REGENMODE 0x1A                 // regen mode, bits 0-1 only (REGEN ON/OFF button)
#define REGEN_MODE_MASK 0x0003
#define REGEN_MODE_OFF 1                   // what the FarDriver app writes for regen off
#define REGEN_MODE_DEFAULT_ON 3            // throttle-release regen (this bike's setting before OFF)

static const Allow* allowOf(int i) {
    if (i < 0 || i >= FD_PARAM_COUNT) return nullptr;
    for (size_t k = 0; k < ALLOW_N; k++) if (strcmp(fdParams[i].key, ALLOW[k].key) == 0) return &ALLOW[k];
    return nullptr;
}
static bool addrAllowed(uint8_t a) {
    for (uint8_t x : ALLOWED_ADDR) if (x == a) return true;
    return false;
}
bool fdWritable(int i) { return allowOf(i) != nullptr; }

enum St : uint8_t { W_IDLE, W_WRITE, W_VERIFY, W_SAVE, W_SAVECHK, W_REVERT };
static St st = W_IDLE;

// ------------------------------------------------------------------ plan
struct Job { uint8_t addr; uint16_t oldW, newW; char what[40]; };
#define MAX_JOBS 8
static Job jobs[MAX_JOBS]; static int nJobs = 0;
static bool planned[260];                  // params included in the current plan
static bool touched[260];                  // changed BY HAND on the settings page since the last READ/SAVE/UNDO
void fdTouch(int i)       { if (i >= 0 && i < (int)sizeof(touched)) touched[i] = true; }
void fdUntouch(int i)     { if (i >= 0 && i < (int)sizeof(touched)) touched[i] = false; }
void fdUntouchAll()       { memset(touched, 0, sizeof(touched)); }
bool fdTouched(int i)     { return i >= 0 && i < (int)sizeof(touched) && touched[i]; }
static char planText[128] = "";            // "THR HIGH 4->4.05, ACC 128->136" (built from the FINAL plan)
static float planFrom[260], planTo[260];   // controller value -> new value per planned card
static bool regenPlan = false;             // the current plan came from the REGEN ON/OFF button (not the SAVE button)
#define MAX_CARDS_PER_SAVE 4                // so the confirmation list always fits on screen

static int jobFor(uint8_t addr) {
    for (int k = 0; k < nJobs; k++) if (jobs[k].addr == addr) return k;
    if (nJobs >= MAX_JOBS) return -1;
    Job& j = jobs[nJobs]; j.addr = addr; j.oldW = j.newW = fdMem[addr]; j.what[0] = 0;
    return nJobs++;
}

static int jobFind(uint8_t addr) { for (int k = 0; k < nJobs; k++) if (jobs[k].addr == addr) return k; return -1; }
// Brake Current <= Max Brake Current after the plan runs. A register not in the plan counts with what the
// controller streams NOW (so the check also catches the phone app changing the other one between taps).
static bool regenPairOk(bool useNew) {
    int kB = jobFind(REG_BRAKE), kM = jobFind(REG_MAXBRAKE);
    if (kB < 0 && kM < 0) return true;                             // no regen register in the plan
    uint16_t b = kB >= 0 ? (useNew ? jobs[kB].newW : jobs[kB].oldW) : fdMem[REG_BRAKE];
    uint16_t m = kM >= 0 ? (useNew ? jobs[kM].newW : jobs[kM].oldW) : fdMem[REG_MAXBRAKE];
    if ((kB < 0 && !fdMemHas(REG_BRAKE)) || (kM < 0 && !fdMemHas(REG_MAXBRAKE))) return false;   // other half unknown: refuse
    return b <= m;
}

// both regen registers changing: order them so Brake is never above Max Brake between the two writes
// (raising Brake past the old Max -> Max first; lowering Max below the old Brake -> Brake first)
static void orderRegenJobs() {
    int kB = jobFind(REG_BRAKE), kM = jobFind(REG_MAXBRAKE);
    if (kB >= 0 && kM >= 0) {
        bool maxFirst = jobs[kB].newW > jobs[kM].oldW;
        if ((maxFirst && kB < kM) || (!maxFirst && kM < kB)) { Job t = jobs[kB]; jobs[kB] = jobs[kM]; jobs[kM] = t; }
    }
}

static St stNow() { return st; }
int fdWritePlan(char* msg, size_t msgLen) {
    if (stNow() != 0) { snprintf(msg, msgLen, "WRITE IN PROGRESS"); return 0; }   // never touch the plan mid-sequence
    nJobs = 0; msg[0] = 0; planText[0] = 0; regenPlan = false;
    memset(planned, 0, sizeof(planned));
    int skipped = 0; const char* why = "";
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        if (!fdEdited(i)) continue;
        const Allow* A = allowOf(i);
        if (!A) continue;                                          // dash-only setting
        // Only a card the rider changed BY HAND on this page is ever sent. Profile loads, dash
        // defaults, battery set-up, quick-tune pages and anything else that moves a card never are.
        if (!fdTouched(i)) continue;
        uint8_t addr, shift, bits; float mul; bool sgn, tf;
        if (!fdParamField(i, addr, shift, bits, mul, sgn, tf) || !addrAllowed(addr) || sgn || tf) { skipped++; why = "NOT WRITABLE"; continue; }
        float ctrl;
        if (!fd.commsActive || !fdCtrlValue(i, ctrl)) { skipped++; why = "NO CONTROLLER DATA"; continue; }
        // the card must have started from the controller's real value (READ), or the change is meaningless
        if (fabsf(fdBase[i] - ctrl) > fdParams[i].step * 0.5f + 1e-3f) { skipped++; why = "TAP READ FIRST"; continue; }
        float v = fdParams[i].val;
        if (v < A->lo || v > A->hi) { skipped++; why = "OUT OF SAFE RANGE"; continue; }
        if (A->maxRel > 0 && ctrl > 0 && fabsf(v - ctrl) > ctrl * A->maxRel + 1e-3f) { skipped++; why = "MAX 25% CHANGE PER SAVE"; continue; }
        if (A->maxAbs > 0 && fabsf(v - ctrl) > A->maxAbs + 1e-3f) { skipped++; why = "MAX 5 A CHANGE PER SAVE"; continue; }
        uint32_t raw = (uint32_t)lroundf(v / mul);
        uint32_t maxRaw = (bits >= 16) ? 0xFFFF : ((1u << bits) - 1);
        if (raw > maxRaw) { skipped++; why = "OUT OF RANGE"; continue; }
        int k = jobFor(addr);
        if (k < 0) { skipped++; why = "TOO MANY"; continue; }
        uint16_t mask = (uint16_t)(maxRaw << shift);
        jobs[k].newW = (uint16_t)((jobs[k].newW & ~mask) | ((raw << shift) & mask));
        if (i < (int)sizeof(planned)) { planned[i] = true; planFrom[i] = ctrl; planTo[i] = v; }
        size_t L = strlen(jobs[k].what);
        snprintf(jobs[k].what + L, sizeof(jobs[k].what) - L, "%s%s %g->%g", L ? ", " : "", fdParams[i].key, ctrl, v);
    }
    // throttle window sanity on the final word
    for (int k = 0; k < nJobs; k++) if (jobs[k].addr == 0x08) {
        float lo = (jobs[k].newW & 0xFF) * 0.05f, hi = (jobs[k].newW >> 8) * 0.05f;
        if (hi < lo + 1.0f) { jobs[k].newW = jobs[k].oldW; skipped++; why = "THROTTLE HIGH TOO CLOSE TO LOW"; }
    }
    // regen sanity on the final words: Brake Current never above Max Brake Current
    if (!regenPairOk(true)) {
        for (int k = 0; k < nJobs; k++) if (jobs[k].addr == REG_BRAKE || jobs[k].addr == REG_MAXBRAKE) jobs[k].newW = jobs[k].oldW;
        skipped++; why = "BRAKE A ABOVE MAX BRAKE A";
    }
    // drop no-op registers, and un-plan every card that lived in a dropped register
    for (int k = 0; k < nJobs; ) {
        if (jobs[k].newW == jobs[k].oldW) {
            uint8_t a0 = jobs[k].addr;
            for (int i = 0; i < FD_PARAM_COUNT && i < (int)sizeof(planned); i++) {
                uint8_t ad, sh, bi; float mu; bool sg, tf;
                if (planned[i] && fdParamField(i, ad, sh, bi, mu, sg, tf) && ad == a0) planned[i] = false;
            }
            jobs[k] = jobs[--nJobs];
        } else k++;
    }
    orderRegenJobs();
    // the list the rider confirms is built from exactly what is left
    int cards = 0;
    for (int i = 0; i < FD_PARAM_COUNT && i < (int)sizeof(planned); i++) cards += planned[i];
    if (cards > MAX_CARDS_PER_SAVE) {
        nJobs = 0; memset(planned, 0, sizeof(planned));
        snprintf(msg, msgLen, "%d CHANGES - MAX %d PER SAVE", cards, MAX_CARDS_PER_SAVE);
        planText[0] = 0;
        return 0;
    }
    planText[0] = 0;
    for (int i = 0; i < FD_PARAM_COUNT && i < (int)sizeof(planned); i++) if (planned[i]) {
        size_t P = strlen(planText);
        snprintf(planText + P, sizeof(planText) - P, "%s%s %g->%g", P ? ", " : "", allowOf(i)->label, planFrom[i], planTo[i]);
    }
    if (!nJobs) { memset(planned, 0, sizeof(planned)); planText[0] = 0; }
    if (skipped) snprintf(msg, msgLen, "%d NOT SENT: %s", skipped, why);
    return nJobs;
}
int  fdWritePending()    { return nJobs; }
// ---- the settings page SAVE button (moved here from main.cpp so it can be tested on a PC)
// 1st tap: dashSave() + build the plan, list it. 2nd tap within 6 s: run it.
const char* fdSaveTap(bool stopped, bool released, void (*dashSave)()) {
    static uint32_t armUntil = 0;
    static char m[224];
    if (stNow() != 0) { snprintf(m, sizeof(m), "WRITE IN PROGRESS - WAIT"); return m; }   // no re-plan, no dash save mid-write
    if (nJobs && !regenPlan && armUntil && (int32_t)(millis() - armUntil) < 0) {
        armUntil = 0;
        fdWriteCommit(stopped, released, m, sizeof(m));
        return m;
    }
    armUntil = 0;
    char why[48];
    int n = fdWritePlan(why, sizeof(why));        // before dashSave() moves fdBase
    if (dashSave) dashSave();
    // cards in the plan keep "base = controller", so they stay marked as pending until the controller has them
    for (int i = 0; i < FD_PARAM_COUNT; i++) { float c; if (fdWritePlanned(i) && fdCtrlValue(i, c)) fdBase[i] = c; }
    fdUntouchAll();
    for (int i = 0; i < FD_PARAM_COUNT; i++) if (fdWritePlanned(i)) fdTouch(i);   // still pending
    if (n) {
        armUntil = millis() + 6000; if (!armUntil) armUntil = 1;
        snprintf(m, sizeof(m), "TAP SAVE AGAIN TO WRITE: %s%s%s", fdWritePlanText(), why[0] ? "  /  " : "", why);
        return m;
    }
    if (why[0]) { snprintf(m, sizeof(m), "SAVED ON DASH - %s", why); return m; }
    return nullptr;                                // dashSave()'s own toast stands
}

bool fdWritePlanned(int i) { return nJobs && i >= 0 && i < (int)sizeof(planned) && planned[i]; }
const char* fdWritePlanText() { return planText; }
void fdWriteCancelPlan() { if (stNow() != 0) return; nJobs = 0; memset(planned, 0, sizeof(planned)); planText[0] = 0; regenPlan = false; }

// ---- REGEN ON/OFF button: the controller's regen mode, reg 0x1A bits 0-1 (the FarDriver app's follow / regen
// mode). Confirmed on this bike: switching it off in the app changed 0x1A 2A17 -> 2A15 (mode 3 -> 1) and every
// roll-off after that showed no regen current. Brake / Max Brake Current are NOT touched (the controller
// refuses 0 there). Only those 2 bits ever change; every other bit of 0x1A must stay exactly as it is.
// Runs the SAME sequence as SAVE: two taps, wheel stopped, throttle released, SD backup, write, wait for the
// controller to stream it back, SAVE, and on any failure the old word goes back with no SAVE.
static uint8_t regenMemMode = 0xFF, regenPendMode = 0xFF;   // mode before OFF (main.cpp: NVS); 0xFF = none
static bool regenMemNew = false;
static bool regenModeOk(uint8_t md) { return md == 0 || md == 2 || md == 3; }         // a regen-ON mode
void fdRegenSetRemembered(uint8_t mode) { regenMemMode = regenModeOk(mode) ? mode : 0xFF; }   // nothing / bad value -> none
bool fdRegenTakeRemembered(uint8_t& mode) { if (!regenMemNew) return false; regenMemNew = false; mode = regenMemMode; return true; }
int fdRegenState() {
    if (!fd.commsActive || !fdMemHas(REG_REGENMODE)) return -1;
    return (fdMem[REG_REGENMODE] & REGEN_MODE_MASK) == REGEN_MODE_OFF ? 0 : 1;
}
const char* fdRegenTap(bool stopped, bool released) {
    static uint32_t armUntil = 0;
    static char m[160];
    if (stNow() != 0) { snprintf(m, sizeof(m), "WRITE IN PROGRESS - WAIT"); return m; }
    if (nJobs && regenPlan && armUntil && (int32_t)(millis() - armUntil) < 0) {     // 2nd tap: run it
        armUntil = 0;
        fdWriteCommit(stopped, released, m, sizeof(m));
        return m;
    }
    armUntil = 0;
    fdWriteCancelPlan();
    int s = fdRegenState();
    if (s < 0) { snprintf(m, sizeof(m), "NO CONTROLLER DATA - REGEN NOT CHANGED"); return m; }
    uint16_t w0 = fdMem[REG_REGENMODE];
    uint8_t md0 = w0 & REGEN_MODE_MASK, md1;
    bool off = s == 1;
    if (off) { md1 = REGEN_MODE_OFF; regenPendMode = md0; }
    else md1 = regenModeOk(regenMemMode) ? regenMemMode : REGEN_MODE_DEFAULT_ON;
    nJobs = 0; memset(planned, 0, sizeof(planned)); planText[0] = 0;
    int k = jobFor(REG_REGENMODE);
    jobs[k].newW = (uint16_t)((w0 & ~REGEN_MODE_MASK) | md1);
    snprintf(jobs[k].what, sizeof(jobs[k].what), "regen %s: mode %u->%u", off ? "OFF" : "ON", md0, md1);
    int iF = fdIdx("x_follow");
    if (iF >= 0 && iF < (int)sizeof(planned)) { planned[iF] = true; planFrom[iF] = md0; planTo[iF] = md1; }
    snprintf(planText, sizeof(planText), "REGEN %s (MODE %u->%u)", off ? "OFF" : "ON", md0, md1);
    regenPlan = true;
    armUntil = millis() + 6000; if (!armUntil) armUntil = 1;
    snprintf(m, sizeof(m), "TAP REGEN AGAIN TO TURN REGEN %s (CONTROLLER MODE %u->%u)", off ? "OFF" : "ON", md0, md1);
    return m;
}

// ------------------------------------------------------------------ sequence
static int cur = 0;
static uint32_t tSent = 0, tState = 0;
static uint8_t tries = 0;
static char status[64] = "";
static bool statusNew = false;
static int revertUpTo = 0;

void fdWriteReset() { st = W_IDLE; nJobs = 0; cur = 0; regenPlan = false; regenPendMode = 0xFF; memset(planned, 0, sizeof(planned)); planText[0] = 0; memset(touched, 0, sizeof(touched)); }
static void setStatus(const char* s) { strncpy(status, s, sizeof(status) - 1); status[sizeof(status) - 1] = 0; statusNew = true; }
bool fdWriteBusy() { return st != W_IDLE; }
const char* fdWriteStatus() { return status; }
bool fdWriteTakeStatusChange() { bool b = statusNew; statusNew = false; return b; }

static void sendWrite(uint8_t addr, uint16_t w) {
    if (!addrAllowed(addr)) return;                               // belt and braces
    uint8_t f[8]; fdBuildWrite(addr, w, f);
    fdSendActive(f, 8);
    eventLog("CTRL WRITE: reg 0x%02X <- 0x%04X  [%02X %02X %02X %02X %02X %02X %02X %02X]", addr, w, f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
}
static void sendSave() {
    uint8_t f[8]; fdBuildWrite(0xA0, 0x0488, f);                   // the ONLY system command the dash can send
    fdSendActive(f, 8);
    eventLog("CTRL WRITE: SAVE  [%02X %02X %02X %02X %02X %02X %02X %02X]", f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
}

static void startRevert(int upTo, const char* why) {
    eventLog("CTRL WRITE: ABORTED (%s) - restoring old values, NOT saving", why);
    revertUpTo = upTo; cur = 0; st = W_REVERT; tState = millis();
    char m[64]; snprintf(m, sizeof(m), "WRITE STOPPED: %s - NOTHING SAVED", why); setStatus(m);
}

bool fdWriteCommit(bool stopped, bool released, char* msg, size_t msgLen) {
    if (st != W_IDLE) { snprintf(msg, msgLen, "WRITE ALREADY RUNNING"); return false; }
    if (!nJobs)       { snprintf(msg, msgLen, "NOTHING TO WRITE"); return false; }
    if (!fd.commsActive) { snprintf(msg, msgLen, "CONTROLLER NOT CONNECTED"); return false; }
    if (!stopped)     { snprintf(msg, msgLen, "STOP THE WHEEL FIRST"); return false; }
    if (!released)    { snprintf(msg, msgLen, "RELEASE THE THROTTLE FIRST"); return false; }
    // the plan must still match what the controller has now
    for (int k = 0; k < nJobs; k++) if (fdMem[jobs[k].addr] != jobs[k].oldW) { snprintf(msg, msgLen, "CONTROLLER CHANGED - SAVE AGAIN"); nJobs = 0; memset(planned, 0, sizeof(planned)); return false; }
    for (int k = 0; k < nJobs; k++) if (jobs[k].addr == REG_REGENMODE && (!regenPlan || ((jobs[k].oldW ^ jobs[k].newW) & ~REGEN_MODE_MASK))) {
        snprintf(msg, msgLen, "REGEN MODE WRITE REFUSED"); nJobs = 0; memset(planned, 0, sizeof(planned)); return false; }
    if (!regenPairOk(true)) { snprintf(msg, msgLen, "CONTROLLER CHANGED - SAVE AGAIN"); nJobs = 0; memset(planned, 0, sizeof(planned)); return false; }   // e.g. Max Brake lowered in the app
    char name[40];
    if (!fdBackupToSd(name, sizeof(name))) { snprintf(msg, msgLen, "SD BACKUP FAILED - NOT WRITING"); return false; }
    eventLog("CTRL WRITE: backup %s written, %d register(s) to write via %s", name, nJobs, fdBleLinked() ? "Bluetooth" : "wire");
    for (int k = 0; k < nJobs; k++) eventLog("CTRL WRITE: plan reg 0x%02X 0x%04X -> 0x%04X (%s)", jobs[k].addr, jobs[k].oldW, jobs[k].newW, jobs[k].what);
    cur = 0; st = W_WRITE; tries = 0;
    snprintf(msg, msgLen, "WRITING %d TO CONTROLLER...", nJobs);
    setStatus(msg);
    return true;
}

// ---- roll-off / brake events: how hard the rear wheel slows with and without the brake (regen)
// One events.txt line per event: starts when the throttle is released (or the brake goes on) with the
// wheel turning; ends when the throttle comes back, the wheel nearly stops, or after 5 s.
static void fdRollOffTick(bool released) {
    static bool on = false, braked = false;
    static uint32_t t0 = 0, tLast = 0, tBrake = 0;
    static uint16_t rpm0 = 0, rpmBrake = 0;
    static float v0 = 0, vMax = 0, iMin = 0;
    static uint16_t rpmLast = 0;
    uint32_t now = millis();
    if (!fd.commsActive) { on = false; return; }
    uint16_t rpm = fd.motorRPM;
    bool brake = fdCfg.brake;
    if (!on) {
        if ((released || brake) && rpm > 300) {
            on = true; braked = brake; t0 = tLast = now; rpm0 = rpmLast = rpm;
            tBrake = brake ? now : 0; rpmBrake = brake ? rpm : 0;
            v0 = vMax = fd.batteryVoltage; iMin = fd.lineAmps;
        }
        return;
    }
    if (brake && !braked) { braked = true; tBrake = now; rpmBrake = rpm; }
    if (fd.batteryVoltage > vMax) vMax = fd.batteryVoltage;
    if (fd.lineAmps < iMin) iMin = fd.lineAmps;
    if (rpm != rpmLast) { rpmLast = rpm; tLast = now; }
    bool end = (!released && !brake) || rpm < 100 || now - t0 > 5000;
    if (!end) return;
    on = false;
    float dt = (tLast - t0) / 1000.0f;
    if (dt < 0.25f || rpm0 < 300) return;                                   // too short to measure
    float decel = (rpm0 - rpmLast) / dt;                                    // rpm per second
    if (braked) {
        float dtb = tLast > tBrake ? (tLast - tBrake) / 1000.0f : 0;
        float decB = dtb > 0.2f ? (rpmBrake - rpmLast) / dtb : 0;
        eventLog("ROLL-OFF WITH BRAKE: %u -> %u rpm in %.2f s (%.0f rpm/s overall, %.0f rpm/s while braking), peak line %.1f A, volts %.1f -> %.1f",
                 rpm0, rpmLast, dt, decel, decB, iMin, v0, vMax);
    } else {
        eventLog("ROLL-OFF COAST: %u -> %u rpm in %.2f s (%.0f rpm/s), peak line %.1f A, volts %.1f -> %.1f",
                 rpm0, rpmLast, dt, decel, iMin, v0, vMax);
    }
}

// ---- once per boot: snapshot EVERY controller register to SD and log what changed since the last boot.
// Purpose: find the register behind an app setting (e.g. the EABS / regen mode) by changing it in the
// FarDriver app and rebooting - the dash names the register(s) that changed. Read-only, nothing written.
#define REG_SNAP     "/spotter/ctrl_regs.csv"
#define REG_SNAP_OLD "/spotter/ctrl_regs_prev.csv"
static uint16_t snapVal[256]; static bool snapHas[256];
static void fdRegSnapshotJob(void*) {                     // runs in the SD writer task (single card owner)
    static uint16_t prev[256]; static bool havePrev[256];
    memset(havePrev, 0, sizeof(havePrev));
    if (File f = SD_MMC.open(REG_SNAP, FILE_READ)) {        // last boot's table
        char line[24]; int n = 0;
        while (f.available() && n < 300) {
            size_t k = f.readBytesUntil('\n', line, sizeof(line) - 1); line[k] = 0; n++;
            unsigned a, v; if (sscanf(line, "%x,%x", &a, &v) == 2 && a < 256) { prev[a] = v; havePrev[a] = true; }
        }
        f.close();
        SD_MMC.remove(REG_SNAP_OLD); SD_MMC.rename(REG_SNAP, REG_SNAP_OLD);
    }
    const size_t BUFN = 256 * 12 + 16;
    static char* buf = nullptr;                                    // PSRAM: keeps internal RAM for Bluetooth
    if (!buf) buf = (char*)heap_caps_malloc(BUFN, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) { eventLog("CTRL REGS: snapshot skipped (no memory)"); return; }
    size_t L = snprintf(buf, BUFN, "addr,value\n");
    int have = 0, changed = 0;
    for (int a = 0; a < 256; a++) {
        if (!snapHas[a]) continue;
        have++;
        L += snprintf(buf + L, BUFN - L, "%02X,%04X\n", a, snapVal[a]);
        if (a < 0xE0 && havePrev[a] && prev[a] != snapVal[a]) {      // 0xE0+ = live data (rpm, amps...): always changes
            changed++;
            if (changed <= 24) eventLog("CTRL REGS CHANGED since last boot: 0x%02X %04X -> %04X (%u -> %u)", a, prev[a], snapVal[a], prev[a], snapVal[a]);
        }
    }
    File o = SD_MMC.open(REG_SNAP, FILE_WRITE);
    size_t w = o ? o.write((const uint8_t*)buf, L) : 0;
    if (o) o.close();
    eventLog("CTRL REGS: snapshot of %d registers %s %s (%u bytes); %d changed since last boot%s", have, w == L ? "saved to" : "FAILED to save to",
             REG_SNAP, (unsigned)w, changed, changed > 24 ? " (first 24 listed)" : "");
}
static void fdRegSnapshotTick() {
    static bool done = false; static uint32_t linkSince = 0;
    if (done) return;
    if (!fd.commsActive) { linkSince = 0; return; }
    if (!linkSince) linkSince = millis();
    if (millis() - linkSince < 20000) return;              // 20 s of link: the controller has sent its whole table
    LogStatus ls; logGetStatus(ls);
    if (!ls.sdOk) { done = true; return; }
    for (int a = 0; a < 256; a++) { snapHas[a] = fdMemHas(a); snapVal[a] = fdMem[a]; }   // copy now, write in the SD task
    if (logRunInWriter(fdRegSnapshotJob, nullptr)) done = true;
}

void fdWriteTick(bool stopped, bool released) {
    // ---- once per boot: read-only report of the allow-listed registers
    static bool reported = false;
    if (!reported && fd.commsActive) {
        bool all = true;
        for (uint8_t a : ALLOWED_ADDR) all &= fdMemHas(a);
        if (all) {
            reported = true;
            eventLog("CTRL REGS: Throttle Low %.2f V, High %.2f V | Max line %.1f A | Max phase %.1f A | Boost line %.1f A, phase %.1f A",
                     (fdMem[0x08] & 0xFF) * 0.05f, (fdMem[0x08] >> 8) * 0.05f, fdMem[0x19] * 0.25f, fdMem[0x2D] * 0.25f,
                     fdMem[0x26] * 0.25f, fdMem[0x27] * 0.25f);
            eventLog("CTRL REGS: Acc %u | Dec %u | Throttle return/free %u (high byte %u) | raw 08=%04X 19=%04X 26=%04X 27=%04X 2B=%04X 2C=%04X 2D=%04X 2F=%04X",
                     fdMem[0x2F], fdMem[0x2B], fdMem[0x2C] & 0xFF, fdMem[0x2C] >> 8,
                     fdMem[0x08], fdMem[0x19], fdMem[0x26], fdMem[0x27], fdMem[0x2B], fdMem[0x2C], fdMem[0x2D], fdMem[0x2F]);
        }
    }

    // ---- once per boot: regen / brake settings (read-only, for the regen loop-save work)
    static bool regenReported = false;
    if (!regenReported && fd.commsActive) {
        bool all = fdMemHas(0x0B) && fdMemHas(0x30) && fdMemHas(0x31) && fdMemHas(0xC9) && fdMemHas(0xCF);
        for (uint8_t a = 0x92; a <= 0x9B; a++) all &= fdMemHas(a);
        if (all) {
            regenReported = true;
            char cv[96]; size_t L = 0;
            for (uint8_t a = 0x92; a <= 0x9B; a++)            // signed % per speed point, low byte then high byte
                L += snprintf(cv + L, sizeof(cv) - L, "%d/%d ", (int)(int8_t)(fdMem[a] & 0xFF), (int)(int8_t)(fdMem[a] >> 8));
            eventLog("CTRL REGEN: brake current %u, max brake current %u, return-brake word C9=%04X, regen accel CF=%04X, brake/park config 0B=%04X",
                     fdMem[0x30], fdMem[0x31], fdMem[0xC9], fdMem[0xCF], fdMem[0x0B]);
            eventLog("CTRL REGEN: curve %% (500 rpm .. 9000 rpm): %s", cv);
        }
    }
    fdRegSnapshotTick();
    fdRollOffTick(released);

    if (st == W_IDLE) return;
    uint32_t now = millis();

    // safety: conditions must hold for the whole sequence (revert itself keeps going)
    if (st == W_WRITE || st == W_VERIFY || st == W_SAVE) {       // once SAVE is sent, just finish
        const char* bad = !fd.commsActive ? "LINK LOST" : (!stopped ? "WHEEL MOVED" : (!released ? "THROTTLE OPENED" : nullptr));
        if (bad) { startRevert(st == W_SAVE ? nJobs : cur + 1, bad); return; }
    }

    switch (st) {
    case W_WRITE:
        sendWrite(jobs[cur].addr, jobs[cur].newW);
        tSent = now; st = W_VERIFY;
        break;
    case W_VERIFY: {
        const Job& j = jobs[cur];
        if (fdMemMs[j.addr] > tSent + 50 && fdMem[j.addr] == j.newW) {          // streamed back with the new value
            eventLog("CTRL WRITE: reg 0x%02X confirmed 0x%04X", j.addr, j.newW);
            cur++; tries = 0;
            if (cur >= nJobs) { st = W_SAVE; }
            else st = W_WRITE;
        } else if (now - tSent > 3000) {
            if (++tries < 2) { st = W_WRITE; }                    // one resend
            else {
                eventLog("CTRL WRITE: reg 0x%02X wanted 0x%04X, controller reports 0x%04X (%s)", j.addr, j.newW, fdMem[j.addr],
                         fdMemMs[j.addr] > tSent ? "fresh frame - the controller refused or changed the value" : "no fresh frame since the write");
                startRevert(cur + 1, "VALUE NOT CONFIRMED");
            }
        }
        break;
    }
    case W_SAVE:
        sendSave();
        tSent = now; st = W_SAVECHK;
        setStatus("SAVING IN CONTROLLER...");
        break;
    case W_SAVECHK: {
        if (now - tSent < 2500) break;                            // let the controller store + stream a round
        bool ok = true;
        for (int k = 0; k < nJobs; k++) ok &= (fdMem[jobs[k].addr] == jobs[k].newW && fdMemMs[jobs[k].addr] > tSent);
        if (ok || now - tSent > 6000) {
            eventLog("CTRL WRITE: SAVE sent, values after save %s", ok ? "confirmed" : "NOT re-confirmed (check in FarDriver app)");
            char m[64]; snprintf(m, sizeof(m), ok ? "CONTROLLER UPDATED (%d)" : "SAVED - CHECK VALUES IN APP", nJobs); setStatus(m);
            // the controller has these now: the cards are no longer "edited"
            for (int i = 0; i < FD_PARAM_COUNT && i < (int)sizeof(planned); i++) { float c; if (planned[i] && fdCtrlValue(i, c)) { fdBase[i] = c; if (regenPlan) fdParams[i].val = c; } }
            if (regenPlan && ok && (fdMem[REG_REGENMODE] & REGEN_MODE_MASK) == REGEN_MODE_OFF && regenModeOk(regenPendMode)) {
                regenMemMode = regenPendMode; regenMemNew = true;
                eventLog("CTRL WRITE: regen OFF - remembered mode %u for REGEN ON", regenMemMode);
            }
            regenPendMode = 0xFF;
            nJobs = 0; memset(planned, 0, sizeof(planned)); fdUntouchAll(); st = W_IDLE; regenPlan = false;
        }
        break;
    }
    case W_REVERT:
        if (cur < revertUpTo && cur < nJobs) {
            if (now - tState > 150) {                             // space the writes out; undo in REVERSE order of writing
                int k = (revertUpTo < nJobs ? revertUpTo : nJobs) - 1 - cur;   // (keeps Brake <= Max Brake while undoing too)
                sendWrite(jobs[k].addr, jobs[k].oldW);
                cur++; tState = now;
            }
        } else {
            eventLog("CTRL WRITE: old values re-sent; power-cycle the controller to be sure nothing changed");
            nJobs = 0; memset(planned, 0, sizeof(planned)); st = W_IDLE; regenPlan = false; regenPendMode = 0xFF;
        }
        break;
    default: st = W_IDLE; break;
    }
}
