// ============================================================================
// fd_ble.h — FarDriver controller over Bluetooth (BLE central), READ-ONLY.
//
// The controller's built-in Bluetooth carries the SAME 16-byte frames as the
// wired program port (0xAA header, CRC16 init 0x7F3C) on service 0xFFE0,
// characteristic 0xFFEC (notify + write). This module only moves bytes:
//   controller -> notify -> stream buffer -> fdProtoTick() (same decoder as wired)
//   fd_proto "open"/"keep-alive" -> fdBleWrite() -> queued -> written by the BLE task
// No parameter writes, no password/unlock frame is ever sent.
//
// Runs in its own FreeRTOS task on core 0 (like the phone link), so connecting,
// scanning and GATT discovery can never stall the throttle task or the UI.
// The first controller found is remembered; after that the dash only connects
// to that one (FORGET clears it).
// ============================================================================
#pragma once
#include <Arduino.h>

enum FdBleState : uint8_t {
    FDB_OFF = 0,        // controller Bluetooth turned off on the dash
    FDB_SCANNING,       // looking for the controller
    FDB_CONNECTING,     // found it, connecting / discovering
    FDB_CONNECTED,      // subscribed, frames arriving
    FDB_NO_DATA,        // connected but no frames for > 3 s
};

void       fdBleBegin();                    // call once in setup(), after phoneBegin() (reads its own pref)
void       fdBleSetEnabled(bool on);
bool       fdBleEnabled();
void       fdBleForget();
void       fdBleBlock();                    // low-memory shutdown until restart (not saved)                   // forget the remembered controller + drop the link
FdBleState fdBleState();
const char* fdBleStateText();               // short text for the UI
int        fdBleRssi();                     // dBm, 0 = unknown
bool       fdBleHasSaved();
uint8_t    fdBleSeenCount();                // Bluetooth devices heard so far (diagnosis)                 // a controller is remembered
void       fdBleSavedAddr(char* out, size_t n);
void       fdBleSavedName(char* out, size_t n);

// Byte pipe used by fd_proto.cpp
size_t     fdBleRead(uint8_t* buf, size_t max);      // non-blocking
void       fdBleWrite(const uint8_t* d, size_t n);   // dropped unless connected (n <= 20)
bool       fdBleLinked();                            // connected + subscribed

// Used by phone_link: the phone GATT server can only be created with no BLE links up,
// so the controller link is dropped for a moment while it starts.
void       fdBleHold(bool hold);
