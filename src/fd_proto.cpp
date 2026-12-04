// ============================================================================
// fd_proto.cpp — real FarDriver serial protocol, READ-ONLY.
//
// Controller -> dash: 16-byte frames
//   [0]=0xAA  [1]=flags(2b, =2) | id(6b, <0x37)  [2..13]=12 data bytes  [14..15]=CRC
//   id indexes FD_ADDR[] -> the 16-bit word address those 12 bytes (6 words) start at.
//   Live data (0xE2/0xE8/0xEE) repeats every 7 frames; config rotates through.
// Dash -> controller: only the 8-byte "open"/"keep-alive" command (read request).
//   No flash writes are sent — writing wrong addresses can brick or misconfigure
//   the controller, so parameter changes stay in the FarDriver app for now.
// ============================================================================
#include "fd_proto.h"
#include "app_state.h"
#include "fd_crc_tables.h"
#include "fd_ble.h"
#include "ridelog.h"

FdConfigReadback fdCfg;

uint16_t fdMem[256];
uint32_t fdMemMs[256];          // millis() when each word last arrived (write verification)
static uint8_t fdSeen[32];
bool fdMemHas(uint8_t a) { return fdSeen[a >> 3] & (1 << (a & 7)); }
uint16_t fdMemSeenCount() { uint16_t n = 0; for (int i = 0; i < 32; i++) n += __builtin_popcount(fdSeen[i]); return n; }
void fdMemClear() { memset(fdSeen, 0, sizeof(fdSeen)); }
static void fdMemStore(uint8_t addr, const uint8_t* d) {
    for (int k = 0; k < 6; k++) {
        uint16_t a = addr + k;
        if (a > 0xFF) break;
        fdMem[a] = (uint16_t)(d[2 * k] | (d[2 * k + 1] << 8));
        fdMemMs[a] = millis();
        fdSeen[a >> 3] |= (uint8_t)(1 << (a & 7));
    }
}

static const uint8_t FD_ADDR[55] = {
    0xE2, 0xE8, 0xEE, 0x00, 0x06, 0x0C, 0x12,
    0xE2, 0xE8, 0xEE, 0x18, 0x1E, 0x24, 0x2A,
    0xE2, 0xE8, 0xEE, 0x30, 0x5D, 0x63, 0x69,
    0xE2, 0xE8, 0xEE, 0x7C, 0x82, 0x88, 0x8E,
    0xE2, 0xE8, 0xEE, 0x94, 0x9A, 0xA0, 0xA6,
    0xE2, 0xE8, 0xEE, 0xAC, 0xB2, 0xB8, 0xBE,
    0xE2, 0xE8, 0xEE, 0xC4, 0xCA, 0xD0,
    0xE2, 0xE8, 0xEE, 0xD6, 0xDC, 0xF4, 0xFA
};

static bool fdCrcOk(const uint8_t* m, int len) {
    uint8_t a = 0x3C, b = 0x7F;
    for (int i = 0; i < len - 2; i++) { uint8_t k = a ^ m[i]; a = b ^ FD_CRC_HI[k]; b = FD_CRC_LO[k]; }
    return m[len - 2] == a && m[len - 1] == b;
}

// Register write frame: AA, C0|(2+4), addr, addr, value lo, value hi, CRC (same table CRC as RX frames)
void fdBuildWrite(uint8_t addr, uint16_t value, uint8_t out[8]) {
    out[0] = 0xAA; out[1] = 0xC6; out[2] = addr; out[3] = addr;
    out[4] = (uint8_t)value; out[5] = (uint8_t)(value >> 8);
    uint8_t a = 0x3C, b = 0x7F;
    for (int i = 0; i < 6; i++) { uint8_t k = a ^ out[i]; a = b ^ FD_CRC_HI[k]; b = FD_CRC_LO[k]; }
    out[6] = a; out[7] = b;
}
void fdSendRaw(const uint8_t* m, size_t n) { Serial1.write(m, n); fdBleWrite(m, n); }
// Register writes go ONLY over the link the controller is talking on right now (never twice)
void fdSendActive(const uint8_t* m, size_t n) {
    if (fdCfg.lastSrc == 1 && fdBleLinked()) fdBleWrite(m, n);
    else Serial1.write(m, n);
}

// Legacy 8-byte command: AA cmd ~cmd sub v1 v2 sum ~sum
static void fdSendCmd(uint8_t cmd, uint8_t sub, uint8_t v1, uint8_t v2) {
    uint8_t m[8] = { 0xAA, cmd, (uint8_t)~cmd, sub, v1, v2, 0, 0 };
    m[6] = (uint8_t)(m[0] + m[1] + m[2] + m[3] + m[4] + m[5]);
    m[7] = (uint8_t)~m[6];
    Serial1.write(m, 8);          // wired program port (harmless if nothing is plugged in)
    fdBleWrite(m, 8);             // controller Bluetooth (dropped unless linked)
}
static void fdSendOpen()      { fdSendCmd(0x13, 0x07, 0x01, 0xF1); }   // AA 13 EC 07 01 F1 A2 5D
static void fdSendKeepAlive() { fdSendCmd(0x13, 0x07, 0x5F, 0x5F); }

static inline int16_t  s16(const uint8_t* d) { return (int16_t)(d[0] | (d[1] << 8)); }
static inline uint16_t u16(const uint8_t* d) { return (uint16_t)(d[0] | (d[1] << 8)); }
static inline uint32_t be24(const uint8_t* d) { return ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2]; }

static uint16_t lastRpm = 0;

// The controller resends its settings every ~1.7 s (Bluetooth). A card follows it only while it
// is NOT being edited; while edited, only its "last saved" base moves, so your change survives
// until SAVE and the write check can see what the controller really has.
static void fdSyncCard(int i, float v) {
    if (i < 0) return;
    bool editing = fdEdited(i);
    fdBase[i] = v;
    if (!editing) fdParams[i].val = v;
}

// mph per motor rpm from the controller's wheel settings (0xD2/0xD3 tire, 0xD4 ratio x1000); 0 = not received
float fdMphPerRpm() {
    if (!fdCfg.wheelSeen || !fdCfg.rateRatio) return 0;
    return 0.00376991136f * (fdCfg.wheelRadius * 1270.0f + fdCfg.wheelWidth * fdCfg.wheelRatio) / fdCfg.rateRatio * 0.621371f;
}
static void fdDecode(uint8_t addr, const uint8_t* d) {
    switch (addr) {
    case 0xE2: {                                   // gear / direction / faults / speed
        bool fwd = d[0] & 0x01, rev = d[0] & 0x02;
        uint8_t gear = (d[0] >> 2) & 0x03;
        fd.modeCode = rev ? 4 : gear;              // UI: 1,2,3(S),4(R),0(P)  — verify gear mapping on bike
        (void)fwd;
        fdCfg.errFlags = d[2] | (d[3] << 8);
        fdCfg.brake = d[3] & 0x80;
        lastRpm = u16(&d[6]);                      // MeasureSpeed (motor RPM)
        fd.motorRPM = lastRpm;
        if (fdMphPerRpm() > 0) {                   // controller's own wheel config
            fd.vehicleSpeed = lastRpm * fdMphPerRpm();
        } else {
            fd.vehicleSpeed = lastRpm * 0.0092f;   // fallback (old constant)
        }
        break;
    }
    case 0xE8:                                     // pack volts, line current
        fd.batteryVoltage = s16(&d[0]) / 10.0f;
        fd.lineAmps       = s16(&d[4]) / 4.0f;
        break;
    case 0xEE: {                                   // phase currents (24-bit big-endian, sqrt-scaled)
        uint32_t a = be24(&d[4]), c = be24(&d[7]);
        fd.phaseAmps = 1.953125f * sqrtf((float)(a > c ? a : c));
        break;
    }
    case 0xF4:                                     // motor temp (C), SOC
        fd.motorTemp = (int8_t)constrain(s16(&d[0]), -40, 127);
        fdCfg.socPct = (uint8_t)d[3];
        break;
    case 0xD6:                                     // MOSFET (controller) temp (C)
        fd.controllerTemp = (int8_t)constrain(s16(&d[10]), -40, 127);
        break;
    case 0xD0:                                     // wheel geometry for speed
        fdCfg.wheelRatio = d[4]; fdCfg.wheelRadius = d[5]; fdCfg.wheelWidth = d[7];
        fdCfg.rateRatio = u16(&d[8]);
        fdCfg.wheelSeen = fdCfg.rateRatio != 0 && fdCfg.wheelRadius != 0;
        break;
    case 0x06: {                                   // throttle low/high (V*20)
        // (cards follow the controller only while you are not editing them — see fdSyncCard)
        float lo = d[4] / 20.0f, hi = d[5] / 20.0f;
        if (lo >= 0.3f && lo <= 2.5f && hi >= 2.0f && hi <= 5.0f && hi > lo) {
            fdCfg.thLowV = lo; fdCfg.thHighV = hi; fdCfg.throttleSeen = true;
            fdSyncCard(FDI_TH_START, lo);   // th_start — used by the throttle remap
            fdSyncCard(FDI_TH_END, hi);         // th_end
        }
        break;
    }
    case 0x18: {                                   // word 0x19 = MaxLineCurr / 4
        float a = u16(&d[2]) / 4.0f;
        if (a >= 5 && a <= 1000) { fdCfg.maxLineA = a; fdCfg.lineSeen = true; fdSyncCard(FDI_LINE_MAX, a); }
        break;
    }
    case 0x12:                                     // word 0x14 low byte = pole pairs
        if (d[4] >= 1 && d[4] <= 64) { fdCfg.polePairs = d[4]; fdCfg.polesSeen = true; fdSyncCard(FDI_POLES, d[4]); }
        break;
    case 0x82:                                     // temp protect points (C)
        if (d[4] && d[6]) {
            fdCfg.motorProtC = d[4]; fdCfg.mosProtC = d[6]; fdCfg.tempSeen = true;
            targetMtrTemp  = (uint8_t)constrain(cToF(d[4]), 0, 255);
            targetCtrlTemp = (uint8_t)constrain(cToF(d[6]), 0, 255);
            fdSyncCard(FDI_MTR_F, targetMtrTemp);
            fdSyncCard(FDI_CTRL_F, targetCtrlTemp);
        }
        break;
    default: break;
    }
}

void fdProtoBegin() {
    while (Serial1.available()) Serial1.read();
    fdSendOpen();
}

// One frame assembler per source, so wired and Bluetooth bytes can never get mixed.
struct FdRx { uint8_t m[16]; uint8_t n = 0; };
static FdRx rxSer, rxBle;
static uint32_t minSer = 0, minBle = 0;     // frames this minute, per source

static void fdFrameOk(const uint8_t* m, uint8_t src) {
    fdCfg.goodFrames++;
    if (src) { fdCfg.bleFrames++; minBle++; } else { fdCfg.serFrames++; minSer++; }
    fdCfg.lastSrc = src;
    fdMemStore(FD_ADDR[m[1] & 0x3F], &m[2]);
    fdDecode(FD_ADDR[m[1] & 0x3F], &m[2]);
    fd.commsActive = true;
    fd.lastPacketTime = millis();
}

// cmd 0x7C: the controller announces its serial number (additive checksum, high byte first).
// Newer controllers send this before asking the official app for its unlock frame. Logged only.
static void fdSerialFrame(const uint8_t* m, uint8_t src) {
    uint16_t sum = 0;
    for (int i = 0; i < 14; i++) sum += m[i];
    if (m[14] != (sum >> 8) || m[15] != (sum & 0xFF)) { fdCfg.crcErrors++; return; }
    uint32_t sn = (uint32_t)m[2] | ((uint32_t)m[3] << 8) | ((uint32_t)m[4] << 16) | ((uint32_t)m[5] << 24);
    if (sn != fdCfg.serial) {
        fdCfg.serial = sn;
        eventLog("CTRL: controller serial %lu (via %s)", (unsigned long)sn, src ? "Bluetooth" : "wire");
    }
}

static void fdFeed(FdRx& r, uint8_t b, uint8_t src) {
    uint8_t* m = r.m;
    if (r.n == 0) { if (b == 0xAA) m[r.n++] = b; return; }
    if (r.n == 1) {
        // data frame: flags must be 2 and id < 0x37; 0x7C = serial-number frame; otherwise resync
        if (((b >> 6) == 2 && (b & 0x3F) < 0x37) || b == 0x7C) { m[r.n++] = b; }
        else { r.n = (b == 0xAA) ? 1 : 0; if (r.n) m[0] = b; }
        return;
    }
    m[r.n++] = b;
    if (r.n == 16) {
        r.n = 0;
        if (m[1] == 0x7C) fdSerialFrame(m, src);
        else if (fdCrcOk(m, 16)) fdFrameOk(m, src);
        else fdCfg.crcErrors++;
    }
}

void fdProtoTick() {
    static unsigned long lastTx = 0, lastMin = 0;

    while (Serial1.available()) fdFeed(rxSer, (uint8_t)Serial1.read(), 0);
    uint8_t buf[128]; size_t k;
    while ((k = fdBleRead(buf, sizeof(buf))) > 0)
        for (size_t i = 0; i < k; i++) fdFeed(rxBle, buf[i], 1);

    unsigned long now = millis();
    if (now - fd.lastPacketTime > 1500) fd.commsActive = false;
    // Silent controller: re-send "open" every 1 s. Talking: keep-alive every 2 s.
    if (!fd.commsActive && now - lastTx > 1000) { lastTx = now; fdSendOpen(); }
    else if (fd.commsActive && now - lastTx > 2000) { lastTx = now; fdSendKeepAlive(); }

    // once a minute: how many good frames came in over each link (Bluetooth rate check)
    if (now - lastMin >= 60000) {
        lastMin = now;
        if (minSer || minBle || fdBleLinked())
            eventLog("CTRL LINK: last minute %lu frames by Bluetooth, %lu by wire, %lu CRC errors total",
                     (unsigned long)minBle, (unsigned long)minSer, (unsigned long)fdCfg.crcErrors);
        minSer = minBle = 0;
    }
}
