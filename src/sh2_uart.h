#pragma once
// BNO08x (BNO080 / BNO085) "SH-2 over UART" link: PS0 = low, PS1 = high, 3 000 000 baud 8N1.
// Sensor TX (its SDA pin) -> dash RX, dash TX -> sensor RX (its SCL pin).
//
// Each transfer on the wire is one SHTP packet:  7E | 01 | packet, byte-stuffed | 7E
//   byte stuffing: 7E -> 7D 5E, 7D -> 7D 5D
//   SHTP packet:   length (u16 LE, includes the 4-byte header; bit 15 = continuation) | channel | seq | payload
//   channels:      0 command, 1 executable (reset), 2 sensor-hub control, 3 input reports, 4 wake reports
//
// Pure C++ with no Arduino calls, so the host bench (test/frame) compiles it as is.
#include <stdint.h>
#include <stddef.h>

#define SH2_BAUD       3000000
#define SH2_FRAME_MAX  48          // biggest host->sensor frame we build (stuffed), bytes

enum { SH2_R_ACCEL = 0x01, SH2_R_GYRO = 0x02, SH2_R_GAME_RV = 0x08 };

struct Sh2Report {                 // one decoded sensor report
    uint8_t id, seq, status;       // status bits 0-1 = accuracy (0 unreliable .. 3 high)
    float v[4];                    // accel: m/s^2 x,y,z | gyro: rad/s x,y,z | game RV: quaternion i,j,k,real
};
struct Sh2Handlers {               // any of them may be null
    void (*report)(const Sh2Report& r);
    void (*resetDone)();                                                      // sensor finished a reset
    void (*productId)(uint32_t part, uint8_t major, uint8_t minor, uint16_t patch, uint32_t build);
    void (*feature)(uint8_t reportId, uint32_t intervalUs);                   // Get Feature Response
};
struct Sh2Stats { uint32_t frames, badFrames, unknownReports, overflows; };

void sh2Begin(const Sh2Handlers& h);     // also clears the parser and the stats
void sh2Feed(uint8_t b);                 // one received byte
const Sh2Stats& sh2Stats();

// Host -> sensor frames, stuffed and ready to send (send them with ~100 us between bytes).
// Each returns the frame length, or 0 if 'cap' is too small.
size_t sh2MakeSetFeature(uint8_t* out, size_t cap, uint8_t reportId, uint32_t intervalUs);
size_t sh2MakeReset(uint8_t* out, size_t cap);
size_t sh2MakeProductIdRequest(uint8_t* out, size_t cap);
// Wraps any SHTP packet (header included) into a stuffed UART frame. Used by the builders above and
// by the host bench to fake sensor traffic.
size_t sh2Wrap(uint8_t* out, size_t cap, const uint8_t* pkt, size_t n);
