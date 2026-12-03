// ============================================================================
// ridelog.h — PCF85063 clock + microSD CSV ride logger (10 Hz)
// SD: SD_MMC 1-bit  CLK 11  CMD 10  D0 9       RTC: PCF85063 @ 0x51
// ============================================================================
#pragma once
#include <stdint.h>

struct LogStatus {
    bool     sdOk     = false;
    bool     active   = false;
    bool     autoOn   = false;
    uint32_t startMs  = 0;
    uint32_t rows     = 0;
    float    freeGB   = -1;
    bool     error    = false;
    char     file[32] = "";
};

extern char clockStr[12];           // "3:52 PM" or "" if clock unknown

#ifdef ARDUINO
void clockBegin();                  // RTC -> system time
bool clockValid();
void clockSaveToRtc();              // system time -> RTC (after phone sync)
void clockTick();                   // refresh clockStr (1 Hz)

void logBegin();                    // mount SD, start writer task
void logStart(bool autoStarted = false);
void logStop();
void logSetAuto(bool on);
void logTick(float relPitch, bool govCut, float throttleV, float dacV);   // every loop
// Event log: /spotter/events.txt on the SD card (freezes, DAC noise, relay drops, comm loss).
// Safe to call from any task; lines are queued and written by the SD writer task.
void eventLog(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
// Test table: /spotter/tests.csv. header = column names (written once when the file is new), row = values.
void testLog(const char* header, const char* row);
#endif
void logGetStatus(LogStatus& out);
bool logSdWriteBad();
bool logRunInWriter(void (*job)(void*), void* arg);   // run job() inside the SD writer task (one at a time)               // true while SD writes are failing (shown on screen)

// ---- v1.3 SD card tools (Settings > SD CARD) ----
struct SdInfo {
    bool     ok = false;
    float    totalGB = 0, freeGB = 0;
    uint16_t rideLogs = 0, backups = 0, profiles = 0;
};
#ifdef ARDUINO
void sdGetInfo(SdInfo& out);        // scans /rides and /spotter (call on demand, not every frame)
int  sdDeleteRideLogs();            // removes /rides/*, keeps controller backups; returns files removed
bool sdFormat();                    // erases the card and makes it FAT32 (refuses while logging)
#endif
