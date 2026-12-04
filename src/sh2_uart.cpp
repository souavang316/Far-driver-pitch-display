#include "sh2_uart.h"
#include <string.h>

#define SH2_RX_MAX 320                       // the boot advertisement is the biggest packet (~280 bytes)
static uint8_t rx[SH2_RX_MAX];
static uint16_t rxLen = 0;
static uint8_t rxState = 0;                  // 0 wait for 7E, 1 protocol byte next, 2 in packet
static uint8_t rxProto = 0;
static bool rxEsc = false;
static Sh2Handlers hnd;
static Sh2Stats st;
static uint8_t txSeq[6];

void sh2Begin(const Sh2Handlers& h) {
    hnd = h; memset(&st, 0, sizeof(st)); memset(txSeq, 0, sizeof(txSeq));
    rxLen = 0; rxState = 0; rxEsc = false;
}
const Sh2Stats& sh2Stats() { return st; }

static inline int16_t i16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t u32(const uint8_t* p) { return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

// Length of each input report we may see on channel 3/4. 0 = unknown: the rest of the packet is skipped
// (we can't know where the next report starts), and only the reports we enable are ever sent anyway.
static uint8_t reportLen(uint8_t id) {
    switch (id) {
        case 0xFA: case 0xFB: return 5;                          // timestamp rebase / base timestamp
        case 0x01: case 0x02: case 0x03: case 0x04: case 0x06: return 10;   // accel, gyro, mag, linear accel, gravity
        case 0x05: case 0x09: return 14;                         // rotation vector, geomagnetic RV
        case 0x07: case 0x0F: return 16;                         // uncalibrated gyro / mag
        case 0x08: return 12;                                    // game rotation vector
        default: return 0;
    }
}

static void inputReports(const uint8_t* p, uint16_t n) {
    uint16_t i = 0;
    while (i < n) {
        uint8_t id = p[i], len = reportLen(id);
        if (!len || i + len > n) { st.unknownReports++; return; }
        const uint8_t* r = p + i;
        if (hnd.report && (id == SH2_R_ACCEL || id == SH2_R_GYRO || id == SH2_R_GAME_RV)) {
            Sh2Report o; o.id = id; o.seq = r[1]; o.status = r[2]; o.v[3] = 0.0f;
            if (id == SH2_R_ACCEL)      for (int k = 0; k < 3; k++) o.v[k] = i16(r + 4 + 2 * k) * (1.0f / 256.0f);     // Q8 m/s^2
            else if (id == SH2_R_GYRO)  for (int k = 0; k < 3; k++) o.v[k] = i16(r + 4 + 2 * k) * (1.0f / 512.0f);     // Q9 rad/s
            else                        for (int k = 0; k < 4; k++) o.v[k] = i16(r + 4 + 2 * k) * (1.0f / 16384.0f);   // Q14
            hnd.report(o);
        }
        i += len;
    }
}

static void packetDone() {
    if (rxProto != 0x01) return;                                 // not an SHTP packet (e.g. a buffer-status reply)
    if (rxLen < 4) { st.badFrames++; return; }
    uint16_t len = (uint16_t)(rx[0] | (rx[1] << 8));
    bool cont = len & 0x8000; len &= 0x7FFF;
    if (len < 4 || len > rxLen) { st.badFrames++; return; }
    st.frames++;
    uint8_t ch = rx[2];
    const uint8_t* p = rx + 4; uint16_t n = len - 4;
    if (cont || n == 0) return;                                  // continuation pieces: only the advertisement uses them
    if (ch == 1) {
        if (p[0] == 0x01 && hnd.resetDone) hnd.resetDone();
    } else if (ch == 2) {
        if (p[0] == 0xF8) {                                      // product ID response: 16-byte records
            for (uint16_t k = 0; k + 16 <= n; k += 16) {
                const uint8_t* q = p + k;
                if (q[0] != 0xF8) break;
                if (hnd.productId) hnd.productId(u32(q + 4), q[2], q[3], (uint16_t)(q[12] | (q[13] << 8)), u32(q + 8));
            }
        } else if (p[0] == 0xFC && n >= 17) {                    // get feature response
            if (hnd.feature) hnd.feature(p[1], u32(p + 5));
        }
    } else if (ch == 3 || ch == 4) {
        inputReports(p, n);
    }
}

void sh2Feed(uint8_t b) {
    if (b == 0x7E) {                                             // a flag ends one packet and starts the next
        if (rxState == 2 && rxLen) packetDone();
        rxState = 1; rxLen = 0; rxEsc = false;
        return;
    }
    if (rxState == 0) return;
    if (rxState == 1) { rxProto = b; rxState = 2; return; }
    if (b == 0x7D) { rxEsc = true; return; }
    if (rxEsc) { b ^= 0x20; rxEsc = false; }
    if (rxLen < SH2_RX_MAX) rx[rxLen++] = b;
    else { st.overflows++; rxState = 0; }                        // drop it, wait for the next flag
}

size_t sh2Wrap(uint8_t* out, size_t cap, const uint8_t* pkt, size_t n) {
    size_t o = 0;
    if (cap < 3) return 0;
    out[o++] = 0x7E; out[o++] = 0x01;
    for (size_t i = 0; i < n; i++) {
        uint8_t c = pkt[i];
        bool stuff = (c == 0x7E || c == 0x7D);
        if (o + (stuff ? 2 : 1) + 1 > cap) return 0;            // keep room for the closing flag
        if (stuff) { out[o++] = 0x7D; out[o++] = c ^ 0x20; } else out[o++] = c;
    }
    out[o++] = 0x7E;
    return o;
}

static size_t shtp(uint8_t* out, size_t cap, uint8_t ch, const uint8_t* payload, size_t n) {
    uint8_t pkt[32];
    if (n + 4 > sizeof(pkt)) return 0;
    pkt[0] = (uint8_t)(n + 4); pkt[1] = (uint8_t)((n + 4) >> 8); pkt[2] = ch; pkt[3] = txSeq[ch]++;
    memcpy(pkt + 4, payload, n);
    return sh2Wrap(out, cap, pkt, n + 4);
}

size_t sh2MakeSetFeature(uint8_t* out, size_t cap, uint8_t reportId, uint32_t intervalUs) {
    uint8_t p[17] = {0};
    p[0] = 0xFD; p[1] = reportId;                                // flags 0, change sensitivity 0
    p[5] = (uint8_t)intervalUs; p[6] = (uint8_t)(intervalUs >> 8); p[7] = (uint8_t)(intervalUs >> 16); p[8] = (uint8_t)(intervalUs >> 24);
    return shtp(out, cap, 2, p, sizeof(p));                      // batch interval 0, sensor config 0
}
size_t sh2MakeReset(uint8_t* out, size_t cap) { const uint8_t p[1] = {0x01}; return shtp(out, cap, 1, p, 1); }
size_t sh2MakeProductIdRequest(uint8_t* out, size_t cap) { const uint8_t p[2] = {0xF9, 0x00}; return shtp(out, cap, 2, p, 2); }
