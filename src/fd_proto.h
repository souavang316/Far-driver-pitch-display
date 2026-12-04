// fd_proto.h — real FarDriver serial protocol (read-only telemetry + config read-back)
// Protocol reference: github.com/jackhumbert/fardriver-controllers (MIT)
#pragma once
#include <Arduino.h>

void fdProtoBegin();        // call once after Serial1.begin() — sends the "open" command
void fdProtoTick();         // call every loop — parses frames (wire + Bluetooth), decodes, sends keep-alive

// Read-back from controller flash (valid once fdCfgSeen bits are set)
struct FdConfigReadback {
    bool  throttleSeen = false;   // addr 0x06
    float thLowV = 0, thHighV = 0;
    bool  lineSeen = false;       // addr 0x18
    float maxLineA = 0;
    bool  polesSeen = false;      // addr 0x12
    uint8_t polePairs = 0;
    bool  tempSeen = false;       // addr 0x82
    uint8_t motorProtC = 0, mosProtC = 0;
    bool  wheelSeen = false;      // addr 0xD0
    uint8_t wheelRatio = 0, wheelRadius = 0, wheelWidth = 0;
    uint16_t rateRatio = 0;
    uint8_t socPct = 0;           // addr 0xF4
    uint16_t errFlags = 0;        // addr 0xE2 bytes 2-3 (protection / fault bits)
    bool  brake = false;
    uint32_t goodFrames = 0, crcErrors = 0;
    uint32_t serFrames = 0, bleFrames = 0;   // good frames per link
    uint8_t  lastSrc = 0;                    // 0 = wire, 1 = Bluetooth
    uint32_t serial = 0;                     // from the 0x7C frame, 0 = not seen
};
extern FdConfigReadback fdCfg;

// v1.3 stage 1: a mirror of the controller's whole 16-bit memory (addresses 0x00..0xFF), filled from
// the frames it streams. Read-only: nothing is ever written back to the controller.
extern uint16_t fdMem[256];
extern uint32_t fdMemMs[256];          // millis() of each word's last arrival
void fdBuildWrite(uint8_t addr, uint16_t value, uint8_t out[8]);   // register write frame (see fd_write.cpp)
void fdSendRaw(const uint8_t* m, size_t n);                        // wire + Bluetooth
void fdSendActive(const uint8_t* m, size_t n);                     // only the link data is arriving on
bool     fdMemHas(uint8_t addr);       // has this word been received since power-on?
uint16_t fdMemSeenCount();             // how many words have been received
void     fdMemClear();
float    fdMphPerRpm();            // controller's own wheel settings (tire + ratio): mph per motor rpm, 0 = not received yet
