// fd_mirror.cpp — controller memory -> dash parameter values (read-only), and SD backup.
#include <Arduino.h>
#include <SD_MMC.h>
#include <time.h>
#include "fd_mirror.h"
#include "fd_proto.h"
#include "app_state.h"
#include "ridelog.h"

enum { M_SIGNED = 1, M_TEMPF = 2 };
struct FdMap { const char* key; uint8_t addr, shift, bits, flags; float mul; };

// value = field * mul   (field = bits [shift, shift+bits) of the 16-bit word at addr)
static const FdMap MAP[] = {
    // ---- 0x06..0x0B ----
    { "y_tpulse",  0x06, 1, 2, 0, 1 },
    { "k_ski",     0x07, 0, 8, 0, 1 },          { "k_skp",    0x07, 8, 8, 0, 1 },
    { "th_start",  0x08, 0, 8, 0, 0.05f },      { "th_end",   0x08, 8, 8, 0, 0.05f },
    { "p_faif",    0x09, 0, 16, M_SIGNED, 1 },
    { "k_samp",    0x0A, 0, 16, M_SIGNED, 1 },
    { "x_brake",   0x0B, 0, 4, 0, 1 },          { "m_temp",   0x0B, 4, 3, 0, 1 },
    { "ph_swap",   0x0B, 7, 1, 0, 1 },          { "x_pc13",   0x0B, 11, 1, 0, 1 },
    { "y_curthf",  0x0B, 12, 1, 0, 1 },         { "m_dir",    0x0B, 15, 1, 0, 1 },
    // ---- 0x0C..0x11 ----
    { "m_phase",   0x0C, 0, 16, M_SIGNED, 0.1f },
    { "b_zero",    0x0D, 0, 16, M_SIGNED, 1 },  { "b_full",   0x0E, 0, 16, M_SIGNED, 1 },
    { "k_ki0",     0x0F, 0, 8, 0, 1 },          { "k_ki1",    0x0F, 8, 8, 0, 1 },
    { "k_ki2",     0x10, 0, 8, 0, 1 },          { "k_kp0",    0x10, 8, 8, 0, 1 },
    { "k_kp1",     0x11, 0, 8, 0, 1 },          { "k_kp2",    0x11, 8, 8, 0, 1 },
    // ---- 0x12..0x17 ----
    { "y_alarm",   0x13, 0, 16, 0, 1 },
    { "pole_prs",  0x14, 0, 8, 0, 1 },
    { "mtr_max",   0x15, 0, 16, 0, 1 },         { "m_rpow",   0x16, 0, 16, 0, 1 },
    { "m_rvolt",   0x17, 0, 16, 0, 0.1f },
    // ---- 0x18..0x1D ----
    { "mtr_rate",  0x18, 0, 16, 0, 1 },         { "line_max", 0x19, 0, 16, 0, 0.25f },
    { "x_follow",  0x1A, 0, 2, 0, 1 },          { "t_resp",   0x1A, 2, 2, 0, 1 },
    { "d_pulse",   0x1A, 8, 5, 0, 1 },          { "x_gearing",0x1A, 13, 3, 0, 1 },
    { "t_mid",     0x1B, 0, 16, 0, 1 },         { "b_ires",   0x1D, 0, 16, 0, 1 },
    // ---- 0x1E..0x23 ----
    { "y_fwdrev",  0x1E, 0, 8, 0, 1 },          { "low_volt", 0x1F, 0, 16, 0, 0.1f },
    { "x_side",    0x21, 0, 1, 0, 1 },          { "x_seat",   0x21, 1, 1, 0, 1 },
    { "x_pgear",   0x21, 2, 1, 0, 1 },          { "x_autop",  0x21, 3, 1, 0, 1 },
    { "x_cruise",  0x21, 4, 1, 0, 1 },          { "x_eabs",   0x21, 5, 1, 0, 1 },
    { "x_push",    0x21, 6, 1, 0, 1 },          { "x_ftheft", 0x21, 7, 1, 0, 1 },
    { "x_spdalm",  0x21, 8, 1, 0, 1 },          { "x_brkpark",0x21, 9, 1, 0, 1 },
    { "x_gearmem", 0x21, 10, 1, 0, 1 },         { "x_reverse",0x21, 14, 1, 0, 1 },
    { "x_relay",   0x21, 15, 1, 0, 1 },
    // ---- 0x24..0x2F ----
    { "hi_volt",   0x25, 0, 16, 0, 0.1f },      { "p_cmline", 0x26, 0, 16, 0, 0.25f },
    { "p_cmph",    0x27, 0, 16, 0, 0.25f },     { "m_rev",    0x28, 0, 16, 0, 1 },
    { "p_lowspd",  0x29, 0, 16, 0, 1 },         { "p_midspd", 0x2A, 0, 16, 0, 1 },
    { "t_decel",   0x2B, 0, 16, 0, 1 },         { "t_return", 0x2C, 0, 8, 0, 1 },
    { "ph_max",    0x2D, 0, 16, 0, 0.25f },     { "d_analog", 0x2E, 0, 16, 0, 1 },
    { "t_accel",   0x2F, 0, 16, 0, 1 },
    // ---- 0x30..0x35 ----
    { "ebs_amp",   0x30, 0, 16, 0, 1 },         { "r_maxbrk", 0x31, 0, 16, 0, 1 },
    { "p_lowline", 0x32, 0, 8, 0, 100.0f / 128 },{ "p_midline",0x32, 8, 8, 0, 100.0f / 128 },
    { "p_lowph",   0x33, 0, 8, 0, 100.0f / 128 },{ "p_midph",  0x33, 8, 8, 0, 100.0f / 128 },
    { "d_pbase",   0x35, 0, 16, 0, 1 },
    // ---- 0x69..0x6C function pins ----
    { "f_ppos",    0x69, 0, 4, 0, 1 },          { "f_cruise", 0x69, 8, 4, 0, 1 },
    { "f_boost",   0x69, 12, 4, 0, 1 },
    { "f_low",     0x6A, 0, 4, 0, 1 },          { "f_high",   0x6A, 4, 4, 0, 1 },
    { "f_back",    0x6A, 8, 4, 0, 1 },          { "f_fwd",    0x6A, 12, 4, 0, 1 },
    { "f_volt",    0x6B, 0, 4, 0, 1 },          { "f_seat",   0x6B, 4, 4, 0, 1 },
    { "f_theft",   0x6B, 8, 4, 0, 1 },          { "f_charge", 0x6B, 12, 4, 0, 1 },
    { "p_limrpm",  0x6C, 0, 16, 0, 1 },
    // ---- 0x7C config word ----
    { "y_deepfw",  0x7C, 11, 1, 0, 1 },         { "x_0spd",   0x7C, 12, 1, 0, 1 },
    { "k_moe",     0x7C, 14, 1, 0, 1 },
    // ---- 0x84/0x85 temperature protection (controller stores C, dash shows F) ----
    { "mtr_maxf",  0x84, 0, 8, M_TEMPF, 1 },    { "ctrl_maxf",0x85, 0, 8, M_TEMPF, 1 },
    // ---- 0x9C..0x9F ----
    { "k_an",      0x9C, 0, 4, 0, 1 },          { "k_lm",     0x9C, 8, 5, 0, 1 },
    { "b_turtle",  0x9E, 0, 16, M_SIGNED, 1 },  { "y_vsel",   0x9F, 0, 8, 0, 1 },
    // ---- 0xBC..0xC3 ----
    { "pr_backp",  0xBC, 0, 5, 0, 10 },         { "pr_seatd", 0xBC, 5, 3, 0, 1 },
    { "pv_mode",   0xBE, 0, 8, 0, 1 },
    { "p_bstdur",  0xBF, 0, 16, 0, 1.0f / 500 },{ "p_bstcool",0xC0, 0, 16, 0, 1.0f / 500 },
    { "pr_park",   0xC1, 0, 16, 0, 1.0f / 500 },{ "y_revt",   0xC2, 0, 6, 0, 1 },
    { "y_torque",  0xC3, 0, 16, 0, 1 },
    // ---- 0xC4..0xCF ----
    { "y_vql",     0xC4, 8, 8, 0, 256 },        { "y_vqh",    0xC5, 8, 8, 0, 256 },
    { "y_sdrpm",   0xC6, 0, 16, 0, 1 },
    { "f_limit",   0xCA, 8, 4, 0, 1 },          { "f_repair", 0xCA, 12, 4, 0, 1 },
    { "x_gears",   0xCB, 8, 4, 0, 1 },          { "pr_talg",  0xCB, 12, 2, 0, 1 },
    { "x_lprev",   0xCB, 14, 1, 0, 1 },         { "pr_lost",  0xCB, 15, 1, 0, 1 },
    { "y_slthr",   0xCC, 0, 8, 0, 1 },
    { "y_sdcoef",  0xCE, 8, 4, 0, 1 },          { "b_src",    0xCE, 12, 4, 0, 1 },
    // ---- 0xD2/0xD3 wheel ----
    { "d_tflat",   0xD2, 0, 8, 0, 1 },          { "d_rim",    0xD2, 8, 8, 0, 1 },
    { "d_twidth",  0xD3, 8, 8, 0, 1 },
};
static const int MAP_N = sizeof(MAP) / sizeof(MAP[0]);

// Curves: current-limit % (0x88.., one byte per point, byte 0 = RatioMin) and regen % (signed, byte 20 = nratio_0)
static int8_t mapOf[260];            // param index -> MAP index (-1 none); curves handled separately
static int    pcFirst = -1, rcFirst = -1;

void fdMirrorInit() {
    memset(mapOf, -1, sizeof(mapOf));
    for (int m = 0; m < MAP_N; m++) {
        int i = fdIdx(MAP[m].key);
        if (i >= 0 && i < (int)sizeof(mapOf)) mapOf[i] = m;
    }
    pcFirst = fdIdx("pc500");
    rcFirst = fdIdx("rc500");
}

static bool curveSlot(int i, uint8_t& addr, uint8_t& shift, bool& sgn) {
    int byteIdx;
    if (pcFirst >= 0 && i >= pcFirst && i < pcFirst + FD_CURVE_POINTS) { byteIdx = 1 + (i - pcFirst); sgn = false; }
    else if (rcFirst >= 0 && i >= rcFirst && i < rcFirst + FD_CURVE_POINTS) { byteIdx = 21 + (i - rcFirst); sgn = true; }
    else return false;
    addr = 0x88 + byteIdx / 2; shift = (byteIdx & 1) * 8;
    return true;
}

bool fdIsMapped(int i) {
    uint8_t a, s; bool g;
    return (i >= 0 && i < (int)sizeof(mapOf) && mapOf[i] >= 0) || curveSlot(i, a, s, g);
}

bool fdCtrlValue(int i, float& out) {
    uint8_t addr, shift, bits, flags = 0; float mul = 1;
    bool sgn = false;
    if (i >= 0 && i < (int)sizeof(mapOf) && mapOf[i] >= 0) {
        const FdMap& m = MAP[mapOf[i]];
        addr = m.addr; shift = m.shift; bits = m.bits; flags = m.flags; mul = m.mul; sgn = flags & M_SIGNED;
    } else if (curveSlot(i, addr, shift, sgn)) {
        bits = 8;
    } else return false;
    if (!fdMemHas(addr)) return false;
    uint32_t raw = (fdMem[addr] >> shift) & ((1u << bits) - 1);
    int32_t v = (sgn && (raw & (1u << (bits - 1)))) ? (int32_t)raw - (1 << bits) : (int32_t)raw;
    out = (flags & M_TEMPF) ? (float)cToF(v) : v * mul;
    return true;
}

int fdMappedCount() { int n = 0; for (int i = 0; i < FD_PARAM_COUNT; i++) n += fdIsMapped(i); return n; }
bool fdParamField(int i, uint8_t& addr, uint8_t& shift, uint8_t& bits, float& mul, bool& isSigned, bool& isTempF) {
    if (i < 0 || i >= (int)sizeof(mapOf) || mapOf[i] < 0) return false;
    const FdMap& m = MAP[mapOf[i]];
    addr = m.addr; shift = m.shift; bits = m.bits; mul = m.mul; isSigned = m.flags & M_SIGNED; isTempF = m.flags & M_TEMPF;
    return true;
}

int fdMappedSeen()  { int n = 0; float v; for (int i = 0; i < FD_PARAM_COUNT; i++) n += fdCtrlValue(i, v); return n; }

int fdReadAllFromController() {
    int n = 0; float v;
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        if (!fdCtrlValue(i, v)) continue;
        FarDriverParam& P = fdParams[i];
        if (v < P.minVal || v > P.maxVal) continue;         // outside what the card can show: leave it, it's in the backup
        P.val = v; fdBase[i] = v; n++;                         // card now matches the controller (not "edited")
    }
    return n;
}

bool fdBackupToSd(char* nameOut, int nameLen) {
    LogStatus ls; logGetStatus(ls);
    if (!ls.sdOk || fdMemSeenCount() == 0) return false;
    SD_MMC.mkdir("/spotter");
    char name[40];
    if (clockValid()) {
        time_t t = time(nullptr); struct tm tm; localtime_r(&t, &tm);
        strftime(name, sizeof(name), "fd_backup_%Y%m%d_%H%M%S.csv", &tm);
    } else snprintf(name, sizeof(name), "fd_backup_%lu.csv", (unsigned long)(millis() / 1000));
    char path[56]; snprintf(path, sizeof(path), "/spotter/%s", name);
    File f = SD_MMC.open(path, FILE_WRITE);
    if (!f) return false;
    f.printf("# SPOTTER %s controller backup, %u of 256 words received\n", FW_VERSION, fdMemSeenCount());
    f.println("# section 1: raw controller memory (address, hex, decimal)");
    f.println("addr,hex,dec");
    for (int a = 0; a < 256; a++)
        if (fdMemHas(a)) f.printf("0x%02X,0x%04X,%u\n", a, fdMem[a], fdMem[a]);
    f.println();
    f.println("# section 2: parameters (controller value as decoded, value on the dash)");
    f.println("key,name,controller,dash,unit");
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        float v; bool has = fdCtrlValue(i, v);
        const FarDriverParam& P = fdParams[i];
        if (has) f.printf("%s,%s,%.3f,%.3f,%s\n", P.key, P.name, v, P.val, P.unit);
        else     f.printf("%s,%s,%s,%.3f,%s\n", P.key, P.name, fdIsMapped(i) ? "not received" : "dash only", P.val, P.unit);
    }
    f.close();
    if (nameOut) { strncpy(nameOut, name, nameLen - 1); nameOut[nameLen - 1] = 0; }
    Serial.printf("[fd] backup written: %s\n", path);
    return true;
}
