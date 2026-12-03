// ============================================================================
// phone_link.h — BLE phone link (notifications + music remote)
//   Android : Chronos companion app  (ChronosESP32 library, NimBLE server)
//   iPhone  : Apple ANCS (notifications) + AMS (music)  — no app needed
// All BLE GATT-client work runs in its own FreeRTOS task on core 0, so it can
// never stall the throttle governor / UI loop on core 1.
// ============================================================================
#pragma once
#include <stdint.h>

#define PHONE_DEVICE_NAME "SPOTTER"
#ifndef PHONE_LINK_ENABLED
#define PHONE_LINK_ENABLED 0      // 0 = phone notifications built out (frees internal RAM for the controller link)
#endif

enum PhoneKind : uint8_t { PH_NONE = 0, PH_ANDROID, PH_IOS };
enum PhoneCmd  : uint8_t { PC_PLAY_PAUSE = 0, PC_NEXT, PC_PREV, PC_VOL_UP, PC_VOL_DOWN };

struct PhoneStatus {
    bool      enabled   = false;   // Bluetooth radio on
    bool      connected = false;   // a phone is connected
    bool      secured   = false;   // link encrypted/bonded (iOS)
    PhoneKind kind      = PH_NONE;
    char      name[32]  = "";
    int8_t    battery   = -1;      // -1 = unknown
    bool      hasMusic  = false;
    bool      playing   = false;
    char      title[64]  = "";
    char      artist[64] = "";
    char      app[32]    = "";
    bool      ringing   = false;   // incoming call
    char      caller[48] = "";
};

struct PhoneNotif {
    char     app[24]   = "";
    char     title[48] = "";
    char     msg[160]  = "";
    uint8_t  category  = 0;        // ANCS category id (4 = social/messages, 6 = email ...)
    uint32_t rxMs      = 0;
};

void phoneBegin(bool enabled);          // call once in setup()
void phoneLoop();                       // call every loop() — non-blocking
void phoneSetEnabled(bool on);
void phoneForget();                     // delete bonds + drop connection
void phoneCommand(PhoneCmd c);          // music remote
void phoneGetStatus(PhoneStatus& out);  // thread-safe snapshot
bool phonePopNotif(PhoneNotif& out);    // next NEW notification (FIFO), false if none
int  phoneGetHistory(PhoneNotif* out, int max);  // newest first
bool phoneTakeTimeSync();               // true once after the phone set the clock
