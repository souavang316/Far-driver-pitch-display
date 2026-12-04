// ============================================================================
// SPOTTER controller-write test bench (host PC).
// Compiles the REAL firmware files fd_proto.cpp, fd_mirror.cpp, fd_write.cpp and
// fd_params_table.h against a simulated FarDriver controller that streams frames
// exactly like the real one (55-frame rotation, CRC) over Bluetooth or wire, and
// executes the write / save frames it receives (RAM vs flash, power cycles,
// owner-lock, link loss, corruption, third-party changes).
// ============================================================================
#define ARDUINO 1
#include "shim/Arduino.h"
#include "shim/SD_MMC.h"
#include <map>
#include <set>
#include <random>

uint32_t g_ms = 1000;
HardwareSerial Serial, Serial1;
SdShim SD_MMC;

#include "app_state.h"
#include "ridelog.h"
#include "fd_ble.h"

// ---------------------------------------------------------------- dash globals (main.cpp stand-ins)
#include "fd_params_table.h"
TelemetryState fd;
float fdBase[260], fdDefault[260];
uint8_t targetCtrlTemp = 180, targetMtrTemp = 230;
int FDI_PH_MAX = -1, FDI_LINE_MAX = -1, FDI_TH_START = -1, FDI_TH_END = -1, FDI_POLES = -1, FDI_CTRL_F = -1, FDI_MTR_F = -1;
int fdIdx(const char* key) { for (int i = 0; i < FD_PARAM_COUNT; i++) if (strcmp(fdParams[i].key, key) == 0) return i; return -1; }
void fdSetVal(int i, float v) {                         // copied from main.cpp
    if (i < 0 || i >= FD_PARAM_COUNT) return;
    FarDriverParam& P = fdParams[i];
    if (P.step > 0) v = P.minVal + roundf((v - P.minVal) / P.step) * P.step;
    if (v < P.minVal) v = P.minVal;
    if (v > P.maxVal) v = P.maxVal;
    P.val = v;
}
static float tableDefault[260];

// ---------------------------------------------------------------- logging / SD / BLE stubs
static std::vector<std::string> evlog;
static bool g_sdOk = true;
void eventLog(const char* fmt, ...) { char b[300]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a); evlog.push_back(b); }
void logGetStatus(LogStatus& o) { o = LogStatus(); o.sdOk = g_sdOk; }
bool clockValid() { return false; }
bool logRunInWriter(void (*)(void*), void*) { return false; }   // SD writer task: register snapshot not exercised here
static bool g_bleLinked = true;
static std::deque<uint8_t> bleRx; static std::vector<uint8_t> bleTx;
void fdBleWrite(const uint8_t* d, size_t n) { if (g_bleLinked) bleTx.insert(bleTx.end(), d, d + n); }
size_t fdBleRead(uint8_t* b, size_t mx) { size_t k = 0; while (k < mx && !bleRx.empty()) { b[k++] = bleRx.front(); bleRx.pop_front(); } return k; }
bool fdBleLinked() { return g_bleLinked; }

// ---------------------------------------------------------------- firmware under test
#include "fd_proto.cpp"
#include "fd_mirror.cpp"
#include "fd_write.cpp"

// ---------------------------------------------------------------- simulated controller
struct WriteRec { uint8_t addr; uint16_t val; uint32_t t; };
struct Ctrl {
    uint16_t ram[256], flash[256];
    bool useBle = true, dead = false, ignoreWrites = false, offByOne = false;
    bool refuseZeroBrake = true;      // the real controller ignores Brake Current 0 (events.txt: never confirmed)
    int corruptEvery = 0;             // corrupt one stream byte every N frames (0 = never)
    int frame = 0; uint32_t nextMs = 0; int sent = 0;
    std::vector<WriteRec> writes; int saves = 0, badSys = 0, badFrames = 0, unknownCmd = 0;
    int regenBad = 0;                 // times the controller held Brake (0x30) above Max Brake (0x31), even for a moment
    void init() {
        for (int a = 0; a < 256; a++) ram[a] = 0;
        // the rider's real values from events.txt (before the v17 bug)
        ram[0x08] = 0x5010; ram[0x19] = 0x008C; ram[0x26] = 0x0280; ram[0x27] = 0x03C0;
        ram[0x2B] = 0x0080; ram[0x2C] = 0x0300; ram[0x2D] = 0x0320; ram[0x2F] = 0x0080;
        ram[0x14] = 15; ram[0x15] = 7000; ram[0x0B] = 0x0042; ram[0x1A] = 0x2A17; ram[0x21] = 0x0021;   // 0x1A: this bike, regen mode 3 (throttle release)
        ram[0x30] = 5; ram[0x31] = 10;                                  // regen: Brake 5 A, Max Brake 10 A (ride 38)
        memcpy(flash, ram, sizeof(ram));
    }
    void powerCycle() { memcpy(ram, flash, sizeof(ram)); }
    void consume(std::vector<uint8_t>& tx) {
        size_t i = 0;
        while (i + 8 <= tx.size()) {
            const uint8_t* f = &tx[i];
            if (f[0] != 0xAA) { badFrames++; i++; continue; }
            if (f[1] == 0xC6) {
                uint8_t a = 0x3C, b = 0x7F;
                for (int k = 0; k < 6; k++) { uint8_t x = a ^ f[k]; a = b ^ FD_CRC_HI[x]; b = FD_CRC_LO[x]; }
                if (f[6] != a || f[7] != b || f[2] != f[3]) { badFrames++; i += 8; continue; }
                uint16_t v = f[4] | (f[5] << 8);
                writes.push_back({ f[2], v, g_ms });
                if (f[2] == 0xA0) { if (v == 0x0488) { saves++; memcpy(flash, ram, sizeof(ram)); } else badSys++; }
                else if (refuseZeroBrake && f[2] == 0x30 && v == 0) { /* ignored, like the real one */ }
                else if (!ignoreWrites) { ram[f[2]] = offByOne ? v + 1 : v; if (ram[0x30] > ram[0x31]) regenBad++; }
            } else if (f[1] == 0x13) { /* open / keep-alive */ }
            else unknownCmd++;
            i += 8;
        }
        tx.erase(tx.begin(), tx.begin() + i);
    }
    void tick() {
        consume(Serial1.tx);
        consume(bleTx);
        if (dead || (int32_t)(g_ms - nextMs) < 0) return;
        nextMs = g_ms + 31;                                      // ~32 frames/s like the Bluetooth link
        uint8_t m[16]; m[0] = 0xAA; m[1] = 0x80 | frame;
        uint8_t base = FD_ADDR[frame];
        for (int k = 0; k < 6; k++) { int a = base + k; uint16_t w = a <= 0xFF ? ram[a] : 0; m[2 + 2 * k] = w; m[3 + 2 * k] = w >> 8; }
        uint8_t a = 0x3C, b = 0x7F;
        for (int k = 0; k < 14; k++) { uint8_t x = a ^ m[k]; a = b ^ FD_CRC_HI[x]; b = FD_CRC_LO[x]; }
        m[14] = a; m[15] = b;
        sent++;
        if (corruptEvery && sent % corruptEvery == 0) m[2 + (sent % 12)] ^= 0x10;
        auto& q = useBle ? bleRx : Serial1.rx;
        if (!useBle || g_bleLinked) for (int k = 0; k < 16; k++) q.push_back(m[k]);
        frame = (frame + 1) % 55;
    }
} C;

// ---------------------------------------------------------------- dash actions (mirror main.cpp handlers)
static bool S_stopped = true, S_released = true;
static std::vector<std::string> toasts;
static std::set<int> handTouched;                 // what the "rider" changed by hand since READ / SAVE
static void dashSave() { for (int i = 0; i < FD_PARAM_COUNT; i++) fdBase[i] = fdParams[i].val; }   // saveAllFdParams core
static void run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 5) {
        g_ms += 5;
        C.tick();
        fdProtoTick();
        fdWriteTick(fd.commsActive && S_stopped, S_released);
        if (fdWriteTakeStatusChange()) toasts.push_back(fdWriteStatus());
    }
}
static int P(const char* k) { int i = fdIdx(k); if (i < 0) { printf("no param %s\n", k); exit(2); } return i; }
static void READ() { fdReadAllFromController(); fdUntouchAll(); fdWriteCancelPlan(); handTouched.clear(); }
static void plus(int i, int n = 1)  { for (int k = 0; k < n; k++) { fdTouch(i); fdSetVal(i, fdParams[i].val + fdParams[i].step); } handTouched.insert(i); }
static void minus(int i, int n = 1) { for (int k = 0; k < n; k++) { fdTouch(i); fdSetVal(i, fdParams[i].val - fdParams[i].step); } handTouched.insert(i); }
static void keypad(int i, float v)  { fdSetVal(i, v); fdTouch(i); handTouched.insert(i); }
static void slider(int i, float f)  { fdSetVal(i, fdParams[i].minVal + f * (fdParams[i].maxVal - fdParams[i].minVal)); fdTouch(i); handTouched.insert(i); }
static void undoCard(int i) { fdParams[i].val = fdBase[i]; fdUntouch(i); handTouched.erase(i); }
static void tileUndo(int cat) { for (int i = 0; i < FD_PARAM_COUNT; i++) if (fdParams[i].category == cat) { if (fdEdited(i)) fdParams[i].val = fdBase[i]; fdUntouch(i); handTouched.erase(i); } }
static void profileDefaults() { for (int i = 0; i < FD_PARAM_COUNT; i++) fdSetVal(i, fdDefault[i]); }      // builtin profile load
static void profileValues(std::map<std::string, float> kv) { for (auto& p : kv) fdSetVal(P(p.first.c_str()), p.second); }
static std::string lastSaveToast;
static std::string regenTap() { const char* t = fdRegenTap(fd.commsActive && S_stopped, S_released); std::string s = t ? t : ""; toasts.push_back(s); return s; }
static std::string saveTap() { const char* t = fdSaveTap(fd.commsActive && S_stopped, S_released, dashSave); lastSaveToast = t ? t : "(dash save toast)"; toasts.push_back(lastSaveToast); return lastSaveToast; }

// ---------------------------------------------------------------- checks
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; printf("   FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

static int fails = 0, checks = 0;
static void freshBoot(bool ble = true) {
    checks++; if (C.regenBad) { fails++; printf("   FAIL: controller held Brake above Max Brake %d time(s) in the previous scenario\n", C.regenBad); }
    g_ms += 100000;
    C = Ctrl(); C.init(); C.useBle = ble;
    g_bleLinked = true; g_sdOk = true; S_stopped = S_released = true;
    bleRx.clear(); bleTx.clear(); Serial1.rx.clear(); Serial1.tx.clear();
    memset(fdMem, 0, sizeof(fdMem)); memset(fdMemMs, 0, sizeof(fdMemMs)); fdMemClear();
    fd = TelemetryState();
    for (int i = 0; i < FD_PARAM_COUNT; i++) { fdParams[i].val = tableDefault[i]; fdDefault[i] = fdBase[i] = tableDefault[i]; }
    fdWriteReset(); handTouched.clear(); toasts.clear(); evlog.clear(); fdCfg = FdConfigReadback();
    // wait for a full rotation (the real dash sees this within ~2 s)
    run(4000);
}
static std::vector<WriteRec> regWrites() { std::vector<WriteRec> v; for (auto& w : C.writes) v.push_back(w); return v; }
static int writesTo(uint8_t a) { int n = 0; for (auto& w : C.writes) n += w.addr == a; return n; }
static void noWritesAtAll(const char* why) { CHECK(C.writes.empty(), "%s: expected no write frames, got %zu (first reg 0x%02X)", why, C.writes.size(), C.writes.empty() ? 0 : C.writes[0].addr); }

// ---------------------------------------------------------------- scenarios
static void scenarios(bool ble) {
    const char* L = ble ? "BT" : "WIRE";
    int iAcc = P("t_accel"), iDec = P("t_decel"), iPh = P("ph_max"), iLine = P("line_max"), iThS = P("th_start"), iThE = P("th_end"),
        iRet = P("t_return"), iBl = P("p_cmline"), iBp = P("p_cmph"), iSensor = P("m_sensor"), iPoles = P("pole_prs");

    printf("[%s] 1 no READ, edit Acc, SAVE x2 -> refused (TAP READ FIRST)\n", L);
    freshBoot(ble); plus(iAcc); { auto t = saveTap(); CHECK(has(t, "TAP READ FIRST"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("1");

    printf("[%s] 2 READ, Acc 128->136, SAVE x2 -> exactly one write + save\n", L);
    freshBoot(ble); READ(); CHECK(fdParams[iAcc].val == 128, "READ acc=%g", fdParams[iAcc].val);
    plus(iAcc); { auto t = saveTap(); CHECK(has(t, "TAP SAVE AGAIN TO WRITE: ACC 128->136") && !has(t, ","), "toast='%s'", t.c_str()); }
    CHECK(C.writes.empty(), "nothing may be sent on the first tap");
    { auto t = saveTap(); CHECK(has(t, "WRITING 1"), "toast='%s'", t.c_str()); } run(8000);
    CHECK(C.ram[0x2F] == 136 && C.flash[0x2F] == 136, "ram %u flash %u", C.ram[0x2F], C.flash[0x2F]);
    CHECK(C.saves == 1 && writesTo(0x2F) >= 1 && C.writes.size() == (size_t)writesTo(0x2F) + 1, "writes %zu saves %d", C.writes.size(), C.saves);
    CHECK(!toasts.empty() && has(toasts.back(), "CONTROLLER UPDATED (1)"), "final toast '%s'", toasts.empty() ? "" : toasts.back().c_str());
    CHECK(!fdEdited(iAcc), "card should be clean after the controller confirms");
    { int before = (int)C.writes.size(); saveTap(); saveTap(); run(8000); CHECK((int)C.writes.size() == before, "re-SAVE after success must send nothing"); }

    printf("[%s] 3 THE v17 BUG: never-READ cards (dash defaults) + one hand edit -> only the hand edit is ever written\n", L);
    freshBoot(ble);
    // Throttle High card is synced from the stream (no READ); Acc/Dec/Phase cards still hold dash defaults
    CHECK(fabsf(fdParams[iThE].val - 4.00f) < 0.01f, "th_end synced %g", fdParams[iThE].val);
    CHECK(fdParams[iAcc].val != 128, "acc card should still be the dash default (%g)", fdParams[iAcc].val);
    plus(iThE, 7);                                         // 4.00 -> 4.35 like the rider did
    { auto t = saveTap(); CHECK(has(t, "THR HIGH 4->4.35") && !has(t, "ACC") && !has(t, "DEC") && !has(t, "PHASE"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000);
    CHECK(C.ram[0x08] == 0x5710 && C.ram[0x2F] == 0x80 && C.ram[0x2B] == 0x80 && C.ram[0x2D] == 0x320, "ram 08=%04X 2F=%04X 2B=%04X 2D=%04X", C.ram[0x08], C.ram[0x2F], C.ram[0x2B], C.ram[0x2D]);
    // the next SAVE taps (this is where v17 wrote Acc 32 / Dec 16 / Phase 240)
    plus(iThS, 4);                                         // 0.80 -> 1.00
    { auto t = saveTap(); CHECK(has(t, "THR LOW 0.8->1") && !has(t, "ACC") && !has(t, "DEC") && !has(t, "PHASE"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000);
    CHECK(C.ram[0x2F] == 0x80 && C.ram[0x2B] == 0x80 && C.ram[0x2D] == 0x320, "UNTOUCHED REGISTERS CHANGED: 2F=%04X 2B=%04X 2D=%04X", C.ram[0x2F], C.ram[0x2B], C.ram[0x2D]);
    CHECK(C.ram[0x08] == 0x5714, "08=%04X", C.ram[0x08]);
    for (int k = 0; k < 3; k++) { saveTap(); run(500); saveTap(); run(6000); }
    for (auto& w : C.writes) CHECK(w.addr == 0x08 || w.addr == 0xA0, "unexpected write to reg 0x%02X", w.addr);

    printf("[%s] 4 profile load (dash defaults / custom) after READ -> SAVE x2 writes nothing\n", L);
    freshBoot(ble); READ(); profileDefaults(); saveTap(); saveTap(); run(8000); noWritesAtAll("4a");
    freshBoot(ble); READ(); profileValues({ { "t_accel", 200 }, { "ph_max", 230 }, { "th_end", 4.2f } }); saveTap(); saveTap(); run(8000); noWritesAtAll("4b");
    // profile then a hand edit of ONE card: only that card
    freshBoot(ble); READ(); profileValues({ { "t_accel", 200 }, { "t_decel", 40 } }); minus(iDec); { auto t = saveTap(); CHECK(has(t, "DEC 128->32") && !has(t, "ACC"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000); CHECK(C.ram[0x2F] == 0x80 && C.ram[0x2B] == 32, "2F=%04X 2B=%04X", C.ram[0x2F], C.ram[0x2B]);

    printf("[%s] 5 edit survives 20 s of controller re-sends before SAVE\n", L);
    freshBoot(ble); plus(iThE); run(20000); CHECK(fabsf(fdParams[iThE].val - 4.05f) < 0.01f, "th_end card snapped back to %g", fdParams[iThE].val);
    { auto t = saveTap(); CHECK(has(t, "THR HIGH 4->4.05"), "toast='%s'", t.c_str()); } run(3000);
    CHECK(fabsf(fdParams[iThE].val - 4.05f) < 0.01f, "pending card snapped back to %g between taps", fdParams[iThE].val);
    saveTap(); run(8000); CHECK(C.ram[0x08] == 0x5110, "08=%04X", C.ram[0x08]);

    printf("[%s] 6 Throttle Low + High together -> one register, both bytes\n", L);
    freshBoot(ble); plus(iThS, 2); minus(iThE, 2); { auto t = saveTap(); CHECK(has(t, "THR LOW 0.8->0.9") && has(t, "THR HIGH 4->3.9"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000); CHECK(C.ram[0x08] == ((78 << 8) | 18), "08=%04X", C.ram[0x08]); CHECK(writesTo(0x08) == 1, "writes to 08: %d", writesTo(0x08));

    printf("[%s] 7 Throttle High within 1 V of Low -> refused\n", L);
    freshBoot(ble); keypad(iThS, 2.0f); keypad(iThE, 2.6f); { auto t = saveTap(); CHECK(has(t, "TOO CLOSE"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("7");

    printf("[%s] 8 current limits: +30%% refused, +20%% allowed, -25%% allowed\n", L);
    freshBoot(ble); READ(); keypad(iPh, 260); { auto t = saveTap(); CHECK(has(t, "25%"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("8a");
    freshBoot(ble); READ(); keypad(iPh, 240); saveTap(); saveTap(); run(8000); CHECK(C.ram[0x2D] == 960 && C.flash[0x2D] == 960, "2D=%u", C.ram[0x2D]);
    freshBoot(ble); READ(); keypad(iLine, 26.25f); saveTap(); saveTap(); run(8000); CHECK(C.ram[0x19] == 0x8C, "line 35 -> 26.25 (card step 5 snaps to 25 = -28%%) must be refused, ram=%u", C.ram[0x19]);
    freshBoot(ble); READ(); keypad(iLine, 30); saveTap(); saveTap(); run(8000); CHECK(C.ram[0x19] == 120, "line 35->30 ram=%u", C.ram[0x19]);

    printf("[%s] 9 wheel moves mid-write -> old values restored, NO save\n", L);
    freshBoot(ble); READ(); plus(iAcc); plus(iDec); saveTap(); saveTap(); run(60); S_stopped = false; run(8000); S_stopped = true;
    CHECK(C.saves == 0, "saves=%d", C.saves); CHECK(C.ram[0x2F] == 0x80 && C.ram[0x2B] == 0x80, "ram 2F=%04X 2B=%04X", C.ram[0x2F], C.ram[0x2B]);
    CHECK(has(toasts.back(), "WHEEL MOVED") && has(toasts.back(), "NOTHING SAVED"), "toast '%s'", toasts.back().c_str());

    printf("[%s] 10 throttle open / wheel turning at the 2nd tap -> refused, nothing sent\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); S_released = false; { auto t = saveTap(); CHECK(has(t, "RELEASE THE THROTTLE"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("10a");
    freshBoot(ble); READ(); plus(iAcc); saveTap(); S_stopped = false; { auto t = saveTap(); CHECK(has(t, "STOP THE WHEEL"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("10b");
    S_stopped = true; S_released = true;
    printf("[%s] 10c throttle opened DURING the write -> restored, no save\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(40); S_released = false; run(8000); S_released = true;
    CHECK(C.saves == 0 && C.ram[0x2F] == 0x80, "saves %d 2F=%04X", C.saves, C.ram[0x2F]);

    printf("[%s] 11 controller ignores writes (owner lock) -> not confirmed, NO save\n", L);
    freshBoot(ble); C.ignoreWrites = true; READ(); plus(iAcc); saveTap(); saveTap(); run(12000);
    CHECK(C.saves == 0, "saves=%d", C.saves); CHECK(has(toasts.back(), "NOT CONFIRMED"), "toast '%s'", toasts.back().c_str());
    CHECK(writesTo(0x2F) >= 2, "expected a resend before giving up (%d)", writesTo(0x2F));

    printf("[%s] 12 controller stores a DIFFERENT value -> not confirmed, old value restored, NO save\n", L);
    freshBoot(ble); C.offByOne = true; READ(); plus(iAcc); saveTap(); saveTap(); run(12000); C.offByOne = false; run(3000);
    CHECK(C.saves == 0, "saves=%d", C.saves);
    CHECK(C.ram[0x2F] == 0x81, "after revert (sim adds +1) ram=%u — revert frame sent with the old value", C.ram[0x2F]);
    { bool sentOld = false; for (auto& w : C.writes) if (w.addr == 0x2F && w.val == 0x80) sentOld = true; CHECK(sentOld, "revert frame with old value 0x0080 not sent"); }

    printf("[%s] 13 link lost mid-write -> stopped, NO save\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(20); C.dead = true; run(8000);
    CHECK(C.saves == 0, "saves=%d", C.saves); CHECK(has(toasts.back(), "LINK LOST") || has(toasts.back(), "NOT CONFIRMED"), "toast '%s'", toasts.back().c_str());

    printf("[%s] 14 2nd tap too late (7 s) -> re-plans and asks again, sends nothing\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); run(7000); { auto t = saveTap(); CHECK(has(t, "TAP SAVE AGAIN TO WRITE: ACC 128->136"), "toast='%s'", t.c_str()); } run(3000); noWritesAtAll("14");
    saveTap(); run(8000); CHECK(C.ram[0x2F] == 136, "third tap within 6 s writes: %u", C.ram[0x2F]);

    printf("[%s] 15 card UNDO / tile UNDO -> nothing to write\n", L);
    freshBoot(ble); READ(); plus(iAcc); undoCard(iAcc); saveTap(); saveTap(); run(8000); noWritesAtAll("15a");
    freshBoot(ble); READ(); plus(iAcc); minus(iDec); tileUndo(CAT_THROTTLE); saveTap(); saveTap(); run(8000); noWritesAtAll("15b");
    freshBoot(ble); READ(); plus(iAcc); minus(iAcc); saveTap(); saveTap(); run(8000); noWritesAtAll("15c (+ then - = no change)");

    printf("[%s] 16 keypad off-step value snaps; list shows the value actually sent\n", L);
    freshBoot(ble); keypad(iThE, 4.33f); { auto t = saveTap(); CHECK(has(t, "THR HIGH 4->4.35"), "toast='%s'", t.c_str()); } saveTap(); run(8000); CHECK(C.ram[0x08] == 0x5710, "08=%04X", C.ram[0x08]);

    printf("[%s] 17 dash-only cards (sensor, pole pairs, toggles) are never written\n", L);
    freshBoot(ble); READ(); plus(iSensor); plus(iPoles, 3); plus(P("x_cruise")); saveTap(); saveTap(); run(8000); noWritesAtAll("17");

    printf("[%s] 18 Throttle Return keeps the other half of its register\n", L);
    freshBoot(ble); READ(); plus(iRet, 5); saveTap(); saveTap(); run(8000); CHECK(C.ram[0x2C] == 0x0305, "2C=%04X (high byte must stay 03)", C.ram[0x2C]);

    printf("[%s] 19 controller changed by the phone app between taps -> refused\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); C.ram[0x2F] = 0x90; run(3000); { auto t = saveTap(); CHECK(has(t, "CONTROLLER CHANGED"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("19");

    printf("[%s] 20 corrupted stream bytes never fake a confirmation\n", L);
    freshBoot(ble); C.corruptEvery = 3; C.ignoreWrites = true; READ(); plus(iAcc); saveTap(); saveTap(); run(12000);
    CHECK(C.saves == 0, "saves %d with corrupted stream", C.saves); CHECK(fdCfg.crcErrors > 0, "CRC errors expected");

    printf("[%s] 21 no SD card -> no backup -> nothing written\n", L);
    freshBoot(ble); g_sdOk = false; READ(); plus(iAcc); saveTap(); { auto t = saveTap(); CHECK(has(t, "BACKUP FAILED"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("21");

    printf("[%s] 22 power cycles: saved change survives, failed change does not\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(8000); C.powerCycle(); CHECK(C.ram[0x2F] == 136, "after power cycle %u", C.ram[0x2F]);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(40); S_stopped = false; run(6000); S_stopped = true; C.powerCycle(); CHECK(C.ram[0x2F] == 0x80, "after failed write + power cycle %u", C.ram[0x2F]);

    printf("[%s] 23 restore the rider's settings: Acc 32->128, Dec 16->128, Phase 240->200\n", L);
    freshBoot(ble); C.ram[0x2F] = 32; C.ram[0x2B] = 16; C.ram[0x2D] = 960; memcpy(C.flash, C.ram, sizeof(C.ram)); run(4000);
    READ(); keypad(iAcc, 128); keypad(iDec, 128); keypad(iPh, 200);
    { auto t = saveTap(); CHECK(has(t, "ACC 32->128") && has(t, "DEC 16->128") && has(t, "PHASE A 240->200"), "toast='%s'", t.c_str()); }
    saveTap(); run(12000); C.powerCycle();
    CHECK(C.ram[0x2F] == 128 && C.ram[0x2B] == 128 && C.ram[0x2D] == 800, "2F=%u 2B=%u 2D=%u", C.ram[0x2F], C.ram[0x2B], C.ram[0x2D]);
    CHECK(C.saves == 1, "one save for the batch (%d)", C.saves);

    printf("[%s] 24 boost currents + slider drag + several cards at once\n", L);
    freshBoot(ble); READ(); plus(iBl, 2); minus(iBp, 2); slider(iAcc, 0.7f);
    { auto t = saveTap(); CHECK(has(t, "BOOST LINE") && has(t, "BOOST PH") && has(t, "ACC"), "toast='%s'", t.c_str()); }
    saveTap(); run(15000); CHECK(C.ram[0x26] == (160 + 10) * 4 && C.ram[0x27] == (240 - 10) * 4, "26=%u 27=%u", C.ram[0x26], C.ram[0x27]);

    printf("[%s] 26 SAVE tapped again WHILE writing -> ignored, nothing extra sent\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(20); plus(iDec); { auto t = saveTap(); CHECK(has(t, "IN PROGRESS"), "toast='%s'", t.c_str()); }
    saveTap(); run(10000); CHECK(C.ram[0x2B] == 0x80 && C.ram[0x2F] == 136, "2B=%u 2F=%u", C.ram[0x2B], C.ram[0x2F]);
    for (auto& w : C.writes) CHECK(w.addr == 0x2F || w.addr == 0xA0, "unexpected reg 0x%02X", w.addr);

    printf("[%s] 27 READ tapped WHILE writing -> write finishes normally, one save\n", L);
    freshBoot(ble); READ(); plus(iAcc); saveTap(); saveTap(); run(20); READ(); run(10000);
    CHECK(C.ram[0x2F] == 136 && C.saves == 1, "2F=%u saves=%d", C.ram[0x2F], C.saves);

    printf("[%s] 28 five changes at once -> refused (max 4), nothing sent\n", L);
    freshBoot(ble); READ(); plus(iAcc); plus(iDec); plus(iRet); plus(iBl); plus(iThE); { auto t = saveTap(); CHECK(has(t, "MAX 4"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("28");

    printf("[%s] 29 throttle window rejected + Acc edited -> list shows ONLY Acc, only Acc sent\n", L);
    freshBoot(ble); READ(); keypad(iThS, 2.0f); keypad(iThE, 2.6f); plus(iAcc);
    { auto t = saveTap(); CHECK(has(t, "ACC 128->136") && !has(t, "THR LOW") && !has(t, "THR HIGH") && has(t, "TOO CLOSE"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000); CHECK(C.ram[0x08] == 0x5010 && C.ram[0x2F] == 136, "08=%04X 2F=%u", C.ram[0x08], C.ram[0x2F]);

    int iBrk = P("ebs_amp"), iMaxB = P("r_maxbrk");
    auto setRegen = [&](uint16_t b, uint16_t m) { C.ram[0x30] = b; C.ram[0x31] = m; memcpy(C.flash, C.ram, sizeof(C.ram)); run(4000); };
    auto writeIdx = [&](uint8_t a, uint16_t v) { for (size_t k = 0; k < C.writes.size(); k++) if (C.writes[k].addr == a && C.writes[k].val == v) return (int)k; return -1; };

    printf("[%s] 30 regen: READ, Brake 5->10 A (Max 10) -> written + saved, survives power cycle\n", L);
    freshBoot(ble); READ(); CHECK(fdParams[iBrk].val == 5 && fdParams[iMaxB].val == 10, "READ brake %g max %g", fdParams[iBrk].val, fdParams[iMaxB].val);
    keypad(iBrk, 10); { auto t = saveTap(); CHECK(has(t, "TAP SAVE AGAIN TO WRITE: BRAKE A 5->10"), "toast='%s'", t.c_str()); }
    saveTap(); run(8000); C.powerCycle();
    CHECK(C.ram[0x30] == 10 && C.ram[0x31] == 10 && C.saves == 1, "30=%u 31=%u saves %d", C.ram[0x30], C.ram[0x31], C.saves);
    for (auto& w : C.writes) CHECK(w.addr == 0x30 || w.addr == 0xA0, "unexpected reg 0x%02X", w.addr);

    printf("[%s] 31 regen: more than 5 A per save -> refused, nothing sent\n", L);
    freshBoot(ble); READ(); keypad(iMaxB, 16); { auto t = saveTap(); CHECK(has(t, "MAX 5 A"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("31a");
    freshBoot(ble); READ(); keypad(iMaxB, 4); { auto t = saveTap(); CHECK(has(t, "MAX 5 A"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("31b");
    freshBoot(ble); READ(); keypad(iMaxB, 15); saveTap(); saveTap(); run(8000); CHECK(C.ram[0x31] == 15 && C.saves == 1, "max 10->15 (exactly 5 A) 31=%u", C.ram[0x31]);

    printf("[%s] 32 regen: Brake above Max Brake -> refused, nothing sent\n", L);
    freshBoot(ble); READ(); keypad(iBrk, 10); keypad(iMaxB, 7); { auto t = saveTap(); CHECK(has(t, "ABOVE MAX BRAKE") && !has(t, "TAP SAVE AGAIN"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("32a");
    freshBoot(ble); READ(); keypad(iBrk, 9); keypad(iAcc, 136);                  // Brake 5->9 alone would pass, but Max stays 10: OK
    { auto t = saveTap(); CHECK(has(t, "BRAKE A 5->9") && has(t, "ACC 128->136"), "toast='%s'", t.c_str()); } saveTap(); run(10000);
    CHECK(C.ram[0x30] == 9 && C.ram[0x2F] == 136, "30=%u 2F=%u", C.ram[0x30], C.ram[0x2F]);

    printf("[%s] 33 regen: above the 30 A cap -> refused\n", L);
    freshBoot(ble); setRegen(25, 28); READ(); keypad(iMaxB, 32); { auto t = saveTap(); CHECK(has(t, "OUT OF SAFE RANGE"), "toast='%s'", t.c_str()); } saveTap(); run(8000); noWritesAtAll("33");

    printf("[%s] 34 regen: both raised past the old Max -> Max written FIRST, Brake never above Max\n", L);
    freshBoot(ble); setRegen(10, 10); READ(); keypad(iBrk, 15); keypad(iMaxB, 15); saveTap(); saveTap(); run(12000);
    CHECK(C.ram[0x30] == 15 && C.ram[0x31] == 15 && C.saves == 1, "30=%u 31=%u saves %d", C.ram[0x30], C.ram[0x31], C.saves);
    CHECK(writeIdx(0x31, 15) >= 0 && writeIdx(0x30, 15) > writeIdx(0x31, 15), "order: max at %d, brake at %d", writeIdx(0x31, 15), writeIdx(0x30, 15));
    printf("[%s] 34b regen: both lowered below the old Brake -> Brake written FIRST\n", L);
    freshBoot(ble); setRegen(10, 10); READ(); keypad(iBrk, 5); keypad(iMaxB, 6); saveTap(); saveTap(); run(12000);
    CHECK(C.ram[0x30] == 5 && C.ram[0x31] == 6, "30=%u 31=%u", C.ram[0x30], C.ram[0x31]);
    CHECK(writeIdx(0x30, 5) >= 0 && writeIdx(0x31, 6) > writeIdx(0x30, 5), "order: brake at %d, max at %d", writeIdx(0x30, 5), writeIdx(0x31, 6));
    printf("[%s] 34c regen: both raised, wheel moves after the first write -> undone in reverse, NO save\n", L);
    freshBoot(ble); setRegen(10, 10); READ(); keypad(iBrk, 15); keypad(iMaxB, 15); saveTap(); saveTap(); run(400); S_stopped = false; run(8000); S_stopped = true;
    CHECK(C.saves == 0 && C.ram[0x30] == 10 && C.ram[0x31] == 10, "saves %d 30=%u 31=%u", C.saves, C.ram[0x30], C.ram[0x31]);

    printf("[%s] 34d regen: both raised, wheel moves after BOTH were sent -> undone Brake first, then Max\n", L);
    freshBoot(ble); setRegen(10, 10); READ(); keypad(iBrk, 15); keypad(iMaxB, 15); saveTap(); saveTap();
    for (int k = 0; k < 2000 && writeIdx(0x30, 15) < 0; k++) run(5);
    S_stopped = false; run(8000); S_stopped = true;
    CHECK(writeIdx(0x30, 15) >= 0, "brake write never sent");
    CHECK(C.saves == 0 && C.ram[0x30] == 10 && C.ram[0x31] == 10, "saves %d 30=%u 31=%u", C.saves, C.ram[0x30], C.ram[0x31]);
    CHECK(writeIdx(0x30, 10) >= 0 && writeIdx(0x31, 10) > writeIdx(0x30, 10), "undo order: brake at %d, max at %d", writeIdx(0x30, 10), writeIdx(0x31, 10));

    printf("[%s] 35 regen: phone app lowers Max Brake between the taps (only Brake planned) -> refused\n", L);
    freshBoot(ble); READ(); keypad(iBrk, 10); saveTap(); C.ram[0x31] = 8; run(3000); { auto t = saveTap(); CHECK(has(t, "CONTROLLER CHANGED"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("35");

    // ---- REGEN ON/OFF button: regen mode = reg 0x1A bits 0-1 (3 = throttle-release regen, 1 = off)
    uint8_t md = 0;
    auto setMode = [&](uint16_t w) { C.ram[0x1A] = w; memcpy(C.flash, C.ram, sizeof(C.ram)); run(4000); };
    printf("[%s] 36 regen OFF: 0x1A 2A17 -> 2A15 after 2 taps (only bits 0-1), saved, survives power cycle, mode 3 remembered\n", L);
    freshBoot(ble); fdRegenSetRemembered(0xFF); fdRegenTakeRemembered(md); CHECK(fdRegenState() == 1, "state %d", fdRegenState());
    { auto t = regenTap(); CHECK(has(t, "TAP REGEN AGAIN TO TURN REGEN OFF") && has(t, "3->1"), "toast='%s'", t.c_str()); }
    run(3000); noWritesAtAll("36 first tap");
    { auto t = regenTap(); CHECK(has(t, "WRITING 1"), "toast='%s'", t.c_str()); } run(12000); C.powerCycle(); run(4000);
    CHECK(C.ram[0x1A] == 0x2A15 && C.saves == 1 && fdRegenState() == 0, "1A=%04X saves %d state %d", C.ram[0x1A], C.saves, fdRegenState());
    CHECK(C.ram[0x30] == 5 && C.ram[0x31] == 10, "brake currents must not change: %u/%u", C.ram[0x30], C.ram[0x31]);
    CHECK(fdRegenTakeRemembered(md) && md == 3, "remembered mode %u", md);
    for (auto& w : C.writes) CHECK(w.addr == 0x1A || w.addr == 0xA0, "unexpected reg 0x%02X", w.addr);

    printf("[%s] 37 regen ON: mode 1 -> back to the remembered 3, other bits untouched\n", L);
    C.writes.clear(); C.saves = 0;
    { auto t = regenTap(); CHECK(has(t, "TURN REGEN ON") && has(t, "1->3"), "toast='%s'", t.c_str()); } regenTap(); run(12000);
    CHECK(C.ram[0x1A] == 0x2A17 && C.saves == 1 && fdRegenState() == 1, "1A=%04X saves %d", C.ram[0x1A], C.saves);
    CHECK(!fdRegenTakeRemembered(md), "ON must not change the remembered mode");

    printf("[%s] 38 regen ON with nothing remembered (or a bad value) -> mode 3; a remembered mode 2 comes back as 2\n", L);
    freshBoot(ble); fdRegenSetRemembered(0xFF); setMode(0x2A15); regenTap(); regenTap(); run(12000);
    CHECK(C.ram[0x1A] == 0x2A17, "1A=%04X", C.ram[0x1A]);
    freshBoot(ble); fdRegenSetRemembered(1); setMode(0x2A15); regenTap(); regenTap(); run(12000);
    CHECK(C.ram[0x1A] == 0x2A17, "remembered 1 (= off) is not an ON mode: 1A=%04X", C.ram[0x1A]);
    freshBoot(ble); fdRegenSetRemembered(2); setMode(0x2A15); regenTap(); regenTap(); run(12000);
    CHECK(C.ram[0x1A] == 0x2A16, "1A=%04X", C.ram[0x1A]);
    freshBoot(ble); fdRegenSetRemembered(0xFF); setMode(0xFFFD); regenTap(); regenTap(); run(12000);
    CHECK(C.ram[0x1A] == 0xFFFF, "other bits all set must survive: 1A=%04X", C.ram[0x1A]);

    printf("[%s] 39 regen: wheel turning / throttle open / no 2nd tap / late 2nd tap / no link -> nothing sent\n", L);
    freshBoot(ble); regenTap(); S_stopped = false; { auto t = regenTap(); CHECK(has(t, "STOP THE WHEEL"), "toast='%s'", t.c_str()); } S_stopped = true; run(8000); noWritesAtAll("39a");
    freshBoot(ble); regenTap(); S_released = false; { auto t = regenTap(); CHECK(has(t, "RELEASE THE THROTTLE"), "toast='%s'", t.c_str()); } S_released = true; run(8000); noWritesAtAll("39b");
    freshBoot(ble); regenTap(); run(10000); noWritesAtAll("39c");
    freshBoot(ble); regenTap(); run(7000); { auto t = regenTap(); CHECK(has(t, "TAP REGEN AGAIN"), "late tap must re-ask: '%s'", t.c_str()); } run(8000); noWritesAtAll("39d");
    freshBoot(ble); g_bleLinked = false; C.dead = true; run(3000); { auto t = regenTap(); CHECK(has(t, "NO CONTROLLER DATA"), "toast='%s'", t.c_str()); } noWritesAtAll("39e");

    printf("[%s] 40 regen: the SAVE button never fires a REGEN plan (and REGEN never fires a SAVE plan)\n", L);
    freshBoot(ble); regenTap(); saveTap(); run(8000); noWritesAtAll("40a");
    freshBoot(ble); READ(); plus(iAcc); saveTap(); { auto t = regenTap(); CHECK(has(t, "TAP REGEN AGAIN"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("40b");
    freshBoot(ble); READ(); plus(iAcc); saveTap(); regenTap(); saveTap(); run(8000);
    CHECK(C.ram[0x1A] == 0x2A17, "one regen tap + SAVE changed regen: 1A=%04X", C.ram[0x1A]);

    printf("[%s] 41 regen OFF: wheel moves right after the write -> old word back, NO save, nothing remembered\n", L);
    freshBoot(ble); fdRegenSetRemembered(0xFF); fdRegenTakeRemembered(md); regenTap(); regenTap();
    for (int k = 0; k < 2000 && writesTo(0x1A) == 0; k++) run(5);
    S_stopped = false; run(8000); S_stopped = true;
    CHECK(C.saves == 0 && C.ram[0x1A] == 0x2A17, "saves %d 1A=%04X", C.saves, C.ram[0x1A]);
    CHECK(!fdRegenTakeRemembered(md), "failed OFF must not remember anything");

    printf("[%s] 42 regen: phone app changes another bit of 0x1A between the taps -> refused\n", L);
    freshBoot(ble); regenTap(); C.ram[0x1A] = 0x2A1B; run(3000); { auto t = regenTap(); CHECK(has(t, "CONTROLLER CHANGED"), "toast='%s'", t.c_str()); } run(8000); noWritesAtAll("42");

    printf("[%s] 43 Brake Current 0 is ignored by the controller -> not confirmed, 5 restored, NO save, value logged\n", L);
    freshBoot(ble); READ(); keypad(iBrk, 0); saveTap(); saveTap(); run(12000);
    CHECK(C.saves == 0 && C.ram[0x30] == 5, "saves %d 30=%u", C.saves, C.ram[0x30]);
    { bool seen = false; for (auto& e : evlog) seen |= has(e, "wanted 0x0000, controller reports 0x0005"); CHECK(seen, "refused value not logged"); }

    printf("[%s] 25 only the reset-proof SAVE system command is ever sent\n", L);
    CHECK(C.badSys == 0 && C.unknownCmd == 0 && C.badFrames == 0, "badSys %d unknown %d badFrames %d", C.badSys, C.unknownCmd, C.badFrames);
}

// ---------------------------------------------------------------- random fuzz with invariants
static void fuzz(int seeds, int steps) {
    const char* writableKeys[] = { "th_start", "th_end", "line_max", "p_cmline", "p_cmph", "t_decel", "t_return", "ph_max", "t_accel", "ebs_amp", "r_maxbrk" };
    std::vector<int> W; for (auto k : writableKeys) W.push_back(P(k));
    long totalWrites = 0, totalSaves = 0, totalCommits = 0;
    for (int seed = 1; seed <= seeds; seed++) {
        std::mt19937 rng(seed);
        auto R = [&](int n) { return (int)(rng() % n); };
        freshBoot(R(2) == 0);
        // authorization model: frames the dash may send = (addr,newW) of the plan listed in the toast the rider confirmed, or (addr,oldW) reverts
        std::map<uint8_t, std::pair<uint16_t, uint16_t>> authorized; std::set<int> listedParams;
        size_t seenWrites = 0; int seenSaves = 0;
        for (int s = 0; s < steps; s++) {
            int a = R(100);
            if (a < 6) READ();
            else if (a < 30) { int i = R(4) ? W[R(W.size())] : R(FD_PARAM_COUNT); if (R(2)) plus(i, 1 + R(3)); else minus(i, 1 + R(3)); }
            else if (a < 34) { int i = R(4) ? W[R(W.size())] : R(FD_PARAM_COUNT); keypad(i, fdParams[i].minVal + (fdParams[i].maxVal - fdParams[i].minVal) * (R(1000) / 1000.0f)); }
            else if (a < 36) { int i = W[R(W.size())]; slider(i, R(1000) / 1000.0f); }
            else if (a < 39) undoCard(R(FD_PARAM_COUNT));
            else if (a < 41) tileUndo(R(CAT_COUNT));
            else if (a < 44) profileDefaults();
            else if (a < 46) profileValues({ { "t_accel", (float)(8 * (1 + R(28))) }, { "ph_max", (float)(50 + 5 * R(100)) } });
            else if (a < 60) {
                bool armedBefore = fdWritePending() > 0;
                std::string t = saveTap();
                if (has(t, "TAP SAVE AGAIN TO WRITE:")) {
                    // rider sees the list: everything planned must be a card changed BY HAND, writable, and listed
                    authorized.clear(); listedParams.clear();
                    for (int k = 0; k < nJobs; k++) authorized[jobs[k].addr] = { jobs[k].oldW, jobs[k].newW };
                    { int nPl = 0; for (int i = 0; i < FD_PARAM_COUNT; i++) nPl += fdWritePlanned(i);
                      int nList = strlen(fdWritePlanText()) ? 1 + (int)std::count(fdWritePlanText(), fdWritePlanText() + strlen(fdWritePlanText()), ',') : 0;
                      CHECK(nPl == nList && nPl > 0 && nPl <= 4, "seed %d: %d planned cards but %d in the list '%s'", seed, nPl, nList, fdWritePlanText()); }
                    for (int i = 0; i < FD_PARAM_COUNT; i++) if (fdWritePlanned(i)) {
                        listedParams.insert(i);
                        CHECK(handTouched.count(i), "seed %d: planned '%s' that was never changed by hand", seed, fdParams[i].key);
                        CHECK(has(t, allowOf(i)->label), "seed %d: '%s' planned but not in the list '%s'", seed, fdParams[i].key, t.c_str());
                        const Allow* A = allowOf(i); float v = fdParams[i].val, c; fdCtrlValue(i, c);
                        CHECK(v >= A->lo - 1e-3 && v <= A->hi + 1e-3, "seed %d: %s=%g outside safe range", seed, fdParams[i].key, v);
                        if (A->maxRel > 0) CHECK(fabsf(v - c) <= c * A->maxRel + 1e-3, "seed %d: %s %g->%g over 25%%", seed, fdParams[i].key, c, v);
                        if (A->maxAbs > 0) CHECK(fabsf(v - c) <= A->maxAbs + 1e-3, "seed %d: %s %g->%g over %g per save", seed, fdParams[i].key, c, v, A->maxAbs);
                    }
                } else if (has(t, "WRITING")) { totalCommits++; CHECK(armedBefore, "seed %d: write started without a listed plan", seed); }
                handTouched.clear(); for (int i = 0; i < FD_PARAM_COUNT; i++) if (fdTouched(i)) handTouched.insert(i);
            }
            else if (a < 64) { S_stopped = false; run(200 + R(800)); S_stopped = true; }
            else if (a < 67) { S_released = false; run(100 + R(500)); S_released = true; }
            else if (a < 69) { C.dead = true; run(500 + R(3000)); C.dead = false; }
            else if (a < 71) { C.ignoreWrites = !C.ignoreWrites; }
            else if (a < 72) { C.ram[W.size() ? 0x2F : 0] = 8 * (1 + R(28)); }                     // phone app changes Acc
            else if (a < 74) { C.powerCycle(); }
            else run(50 + R(4000));
            run(5);
            // ---- the controller never holds Brake above Max Brake (the sim starts at 5/10; only the dash writes them)
            CHECK(C.ram[0x30] <= C.ram[0x31], "seed %d step %d: controller Brake %u above Max Brake %u", seed, s, C.ram[0x30], C.ram[0x31]);
            // ---- invariants on every frame the controller received
            for (; seenWrites < C.writes.size(); seenWrites++) {
                const WriteRec& w = C.writes[seenWrites];
                if (w.addr == 0xA0) { CHECK(w.val == 0x0488, "seed %d: system command 0x%04X", seed, w.val); continue; }
                CHECK(addrAllowed(w.addr), "seed %d: write to non-allowed reg 0x%02X", seed, w.addr);
                auto it = authorized.find(w.addr);
                CHECK(it != authorized.end() && (w.val == it->second.second || w.val == it->second.first),
                      "seed %d step %d: UNAUTHORIZED write reg 0x%02X = 0x%04X", seed, s, w.addr, w.val);
                totalWrites++;
            }
            if (C.saves > seenSaves) {
                totalSaves += C.saves - seenSaves; seenSaves = C.saves;
                // a save may only follow confirmed writes of the listed plan
                for (auto& kv : authorized) {
                    bool sentNew = false; for (auto& w : C.writes) if (w.addr == kv.first && w.val == kv.second.second) sentNew = true;
                    CHECK(sentNew, "seed %d: SAVE sent but reg 0x%02X was never written", seed, kv.first);
                }
            }
        }
        CHECK(C.regenBad == 0, "seed %d: controller held Brake above Max Brake %d time(s)", seed, C.regenBad);
        if (C.badSys || C.unknownCmd || C.badFrames) { fails++; printf("   FAIL seed %d: bad frames %d/%d/%d\n", seed, C.badSys, C.unknownCmd, C.badFrames); }
    }
    printf("fuzz: %d runs x %d actions, %ld commits, %ld register writes, %ld saves checked\n", seeds, steps, totalCommits, totalWrites, totalSaves);
}

static void regenScenario() {
    printf("[REGEN] roll-off coast and braked stop are measured and summarized correctly\n");
    freshBoot(true);
    auto setRpm = [](int r) { C.ram[0xE5] = r; };
    // E8: volts (word 0) and line current (word 2, A*4, signed)
    C.ram[0xE8] = 800; C.ram[0xEA] = 0;
    setRpm(3000); S_released = false; run(2000);
    S_released = true;                                         // throttle released: coast 3000 -> 1500 over 2 s
    for (int k = 0; k <= 40; k++) { setRpm(3000 - k * 37); run(50); }
    S_released = false; run(1500);                             // throttle back on -> event ends
    bool coast = false; for (auto& e : evlog) if (has(e, "ROLL-OFF COAST")) { coast = true; printf("   %s\n", e.c_str()); }
    CHECK(coast, "no coast summary logged");
    // braked: brake flag + negative line current, 3000 -> 500 in 1 s
    evlog.clear(); setRpm(3000); run(2000);
    S_released = true; C.ram[0xE3] |= 0x8000; C.ram[0xEA] = (uint16_t)(int16_t)(-15 * 4); C.ram[0xE8] = 812;
    for (int k = 0; k <= 20; k++) { setRpm(3000 - k * 125); run(50); }
    C.ram[0xE3] &= ~0x8000; C.ram[0xEA] = 0; S_released = false; run(1500);
    bool br = false; for (auto& e : evlog) if (has(e, "WITH BRAKE")) { br = true; printf("   %s\n", e.c_str());
        CHECK(has(e, "-15.0 A"), "peak regen current wrong"); }
    CHECK(br, "no brake summary logged");
    S_released = true;
}
int main(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "regen")) {
        for (int i = 0; i < FD_PARAM_COUNT; i++) tableDefault[i] = fdParams[i].val;
        FDI_PH_MAX = fdIdx("ph_max"); FDI_LINE_MAX = fdIdx("line_max"); FDI_TH_START = fdIdx("th_start"); FDI_TH_END = fdIdx("th_end");
        FDI_POLES = fdIdx("pole_prs"); FDI_CTRL_F = fdIdx("ctrl_maxf"); FDI_MTR_F = fdIdx("mtr_maxf");
        fdMirrorInit(); regenScenario(); printf("%d checks, %d FAILED\n", checks, fails); return fails ? 1 : 0;
    }

    for (int i = 0; i < FD_PARAM_COUNT; i++) tableDefault[i] = fdParams[i].val;
    FDI_PH_MAX = fdIdx("ph_max"); FDI_LINE_MAX = fdIdx("line_max"); FDI_TH_START = fdIdx("th_start"); FDI_TH_END = fdIdx("th_end");
    FDI_POLES = fdIdx("pole_prs"); FDI_CTRL_F = fdIdx("ctrl_maxf"); FDI_MTR_F = fdIdx("mtr_maxf");
    fdMirrorInit();
    scenarios(true);
    scenarios(false);
    fuzz(argc > 1 ? atoi(argv[1]) : 300, argc > 2 ? atoi(argv[2]) : 120);
    printf("\n%d checks, %d FAILED\n", checks, fails);
    return fails ? 1 : 0;
}
