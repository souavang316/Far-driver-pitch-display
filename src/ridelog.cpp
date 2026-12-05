#include <esp_heap_caps.h>
// ============================================================================
// ridelog.cpp — RTC + SD logger. All SD file I/O happens in a core-0 task fed
// through a stream buffer, so SD latency spikes never touch the throttle loop.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SD_MMC.h>
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>
#include <stdarg.h>
#include <freertos/queue.h>
#include <freertos/stream_buffer.h>
#include <esp_vfs_fat.h>
#include <driver/sdmmc_host.h>
#include <sdmmc_cmd.h>
#include "ridelog.h"
#include "fd_proto.h"
#include "ride.h"
#include "app_state.h"

#define SD_CLK 11        // ESP32-S3-Touch-LCD-3.5
#define SD_CMD 10
#define SD_D0  9
#define RTC_ADDR 0x51

char clockStr[12] = "";

// ================================================================ CLOCK ====
static uint8_t bcd2bin(uint8_t v) { return (v & 0x0F) + (v >> 4) * 10; }
static uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

void clockBegin() {
    Wire.beginTransmission(RTC_ADDR); Wire.write(0x04);
    if (Wire.endTransmission(false) != 0) return;
    if (Wire.requestFrom((uint8_t)RTC_ADDR, (uint8_t)7) != 7) return;
    uint8_t r[7]; for (int i = 0; i < 7; i++) r[i] = Wire.read();
    if (r[0] & 0x80) return;                               // oscillator stopped -> time invalid
    struct tm t = {};
    t.tm_sec  = bcd2bin(r[0] & 0x7F); t.tm_min = bcd2bin(r[1] & 0x7F);
    t.tm_hour = bcd2bin(r[2] & 0x3F); t.tm_mday = bcd2bin(r[3] & 0x3F);
    t.tm_mon  = bcd2bin(r[5] & 0x1F) - 1; t.tm_year = bcd2bin(r[6]) + 100;
    if (t.tm_year < 125) return;                           // < 2025 -> never set
    struct timeval tv = { mktime(&t), 0 };                 // wall clock stored as-is (no TZ)
    settimeofday(&tv, nullptr);
}

bool clockValid() { time_t n = time(nullptr); struct tm t; localtime_r(&n, &t); return t.tm_year >= 125; }

void clockSaveToRtc() {
    if (!clockValid()) return;
    time_t n = time(nullptr); struct tm t; localtime_r(&n, &t);
    Wire.beginTransmission(RTC_ADDR);
    Wire.write(0x04);
    Wire.write(bin2bcd(t.tm_sec));                         // also clears the OS (stopped) flag
    Wire.write(bin2bcd(t.tm_min)); Wire.write(bin2bcd(t.tm_hour));
    Wire.write(bin2bcd(t.tm_mday)); Wire.write(t.tm_wday);
    Wire.write(bin2bcd(t.tm_mon + 1)); Wire.write(bin2bcd(t.tm_year - 100));
    Wire.endTransmission();
}

void clockTick() {
    static uint32_t last = 0;
    if (millis() - last < 1000) return;
    last = millis();
    if (!clockValid()) { clockStr[0] = 0; return; }
    time_t n = time(nullptr); struct tm t; localtime_r(&n, &t);
    int h = t.tm_hour % 12; if (h == 0) h = 12;
    snprintf(clockStr, sizeof(clockStr), "%d:%02d %s", h, t.tm_min, t.tm_hour < 12 ? "AM" : "PM");
}

// ================================================================ LOGGER ===
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static LogStatus st;
static StreamBufferHandle_t sbuf = nullptr;
static volatile bool wantOpen = false, wantClose = false;
static char pendingName[32];
static bool autoStarted = false;
static bool logAuto = false;

// ---- event log queue ----
#define EVT_LEN 256   // long result lines (stand/ground tests) must not be cut off; queue lands in PSRAM
struct EvtLine { char s[EVT_LEN]; };
static QueueHandle_t evtQ = nullptr;
float pitchCorrNow(); float accelTiltAccG();   // main.cpp / accel_tilt.cpp: corrected angle + wheel accel (logged)
float pitchGyroNow();                          // main.cpp: dash-side gyro angle, SH-2 mode only (NAN otherwise; logged)
extern volatile bool govRateFromGyro;          // main.cpp: the governor's rate_dps came from the gyro
extern volatile bool govAngleGyro;             // main.cpp: the governor's angle came from the dash gyro angle
extern volatile bool relayOn;   // main.cpp: relay state (1 = controller gets the dash DAC, 0 = raw grip)
void eventLog(const char* fmt, ...) {
    EvtLine e;
    char ts[24] = "";
    if (clockValid()) { time_t n = time(nullptr); struct tm t; localtime_r(&n, &t); strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &t); }
    int k = snprintf(e.s, EVT_LEN, "%s [%8lu ms] ", ts[0] ? ts : "--", (unsigned long)millis());
    va_list ap; va_start(ap, fmt); vsnprintf(e.s + k, EVT_LEN - k, fmt, ap); va_end(ap);
    Serial.printf("[event] %s\n", e.s);
    if (evtQ) xQueueSend(evtQ, &e, 0);                    // never blocks the caller
}
// FreeRTOS xQueueCreate() always takes INTERNAL RAM; build the queue's storage in PSRAM instead.
static QueueHandle_t psramQueue(UBaseType_t n, UBaseType_t sz) {
    uint8_t* buf = (uint8_t*)heap_caps_malloc((size_t)n * sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    StaticQueue_t* qs = (StaticQueue_t*)heap_caps_malloc(sizeof(StaticQueue_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (buf && qs) return xQueueCreateStatic(n, sz, buf, qs);
    if (buf) heap_caps_free(buf); if (qs) heap_caps_free(qs);
    return xQueueCreate(n, sz);                 // fallback
}
// ---- test results table: /spotter/tests.csv (one row per stand/ground run) ----
#define TEST_LEN 400
struct TestLine { char s[TEST_LEN]; };
static QueueHandle_t testQ = nullptr;
static const char* testHeader = nullptr;
void testLog(const char* header, const char* row) {
    if (!testQ) testQ = psramQueue(8, sizeof(TestLine));
    testHeader = header;
    TestLine t; char ts[24] = "";
    if (clockValid()) { time_t n = time(nullptr); struct tm tm_; localtime_r(&n, &tm_); strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_); }
    snprintf(t.s, TEST_LEN, "%s,%lu,%s", ts[0] ? ts : "", (unsigned long)millis(), row);
    Serial.printf("[test] %s\n", t.s);
    if (testQ) xQueueSend(testQ, &t, 0);
}
// ---- SD health: every open/write is checked; on failure the card is re-mounted (e.g. it was pulled
// and pushed back in while the dash was on) and the problem is reported on screen + in events.txt.
static uint32_t sdFails = 0, sdLastRemount = 0, sdEvtLines = 0, sdTestRows = 0;
static volatile bool sdWriteBad = false;
static void sdFail(const char* what) {
    sdFails++; sdWriteBad = true;
    Serial.printf("[log] SD write FAILED (%s), failures %lu\n", what, (unsigned long)sdFails);
    if (millis() - sdLastRemount < 10000) return;
    sdLastRemount = millis();
    SD_MMC.end();
    bool ok = SD_MMC.begin("/sdcard", true);
    st.sdOk = ok;
    eventLog("SD: write failed (%s) -> card re-mounted: %s (failures so far %lu)", what, ok ? "OK" : "FAILED - check the card", (unsigned long)sdFails);
}
static TestLine tline;                              // static: keeps the writer task's stack small
static void flushTests() {
    if (!testQ || !uxQueueMessagesWaiting(testQ)) return;
    if (!st.sdOk) { xQueueReset(testQ); return; }
    SD_MMC.mkdir("/spotter");
    bool fresh = !SD_MMC.exists("/spotter/tests_v2.csv");
    File tf = SD_MMC.open("/spotter/tests_v2.csv", FILE_APPEND);
    if (!tf) { sdFail("open tests_v2.csv"); return; }   // rows stay queued for the next try
    if ((fresh || tf.size() == 0) && testHeader) { tf.print("time,ms,"); tf.println(testHeader); }
    bool bad = false;
    while (xQueueReceive(testQ, &tline, 0) == pdTRUE) { if (tf.println(tline.s) == 0) bad = true; else sdTestRows++; }
    tf.close();
    if (bad) sdFail("write tests_v2.csv"); else sdWriteBad = false;
}
static EvtLine eline;
static void flushEvents() {
    flushTests();
    if (!evtQ || !uxQueueMessagesWaiting(evtQ)) return;
    if (!st.sdOk) { xQueueReset(evtQ); return; }
    SD_MMC.mkdir("/spotter");
    File ef = SD_MMC.open("/spotter/events.txt", FILE_APPEND);   // open/append/close: survives power loss
    if (!ef) { sdFail("open events.txt"); return; }      // lines stay queued (48 max) for the next try
    bool bad = false;
    while (xQueueReceive(evtQ, &eline, 0) == pdTRUE) { if (ef.println(eline.s) == 0) bad = true; else sdEvtLines++; }
    ef.close();
    if (bad) sdFail("write events.txt"); else sdWriteBad = false;
}
bool logSdWriteBad() { return sdWriteBad; }

// SD writer: the ONLY task that touches the card for logs. The ride file is no longer held open: every
// ~1 s the buffered rows are appended (open / write / close), so a key-off, a card glitch or another
// task using the card can never leave a 0-byte file (ride_0032 came out empty with the old open-file way).
static void (*volatile sdJob)(void*) = nullptr; static void* volatile sdJobArg = nullptr;
bool logRunInWriter(void (*job)(void*), void* arg) {            // one-slot job queue (e.g. register snapshot)
    if (sdJob) return false;
    sdJobArg = arg; sdJob = job; return true;
}
static void writerTask(void*) {
    static uint8_t chunk[4096];
    static char path[48] = "";
    size_t have = 0; uint32_t lastWrite = millis(), written = 0;
    for (;;) {
        if (wantOpen) {
            wantOpen = false;
            SD_MMC.mkdir("/rides");
            snprintf(path, sizeof(path), "/rides/%s", pendingName);
            File f = SD_MMC.open(path, FILE_WRITE);
            if (!f) { sdFail("open ride file"); f = SD_MMC.open(path, FILE_WRITE); }
            bool ok = f && f.println("ms,time,mph,rpm,volts,phase_a,line_a,watts,ctrl_f,motor_f,pitch_deg,"
                                     "gov_on,gov_cut,throttle_v,dac_v,mode,trip_mi,trip_wh,gov_mode,hold_deg,holding,rate_dps,brake,relay,pitch_corr,acc_g,pitch_gyro,rate_src,ang_src") > 0;
            if (f) f.close();
            portENTER_CRITICAL(&mux); st.error = !ok; st.active = ok; portEXIT_CRITICAL(&mux);
            eventLog("RIDE LOG: %s %s", ok ? "recording" : "COULD NOT OPEN", path);
            have = 0; written = 0; lastWrite = millis();
        }
        flushEvents();
        if (sdJob) { void (*j)(void*) = sdJob; j(sdJobArg); sdJob = nullptr; }
        size_t n = xStreamBufferReceive(sbuf, chunk + have, sizeof(chunk) - have, pdMS_TO_TICKS(200));
        have += n;
        bool closing = wantClose && xStreamBufferIsEmpty(sbuf);
        if (have && path[0] && (have > sizeof(chunk) - 512 || millis() - lastWrite > 1000 || closing)) {
            File f = SD_MMC.open(path, FILE_APPEND);
            size_t w = f ? f.write(chunk, have) : 0;
            if (f) f.close();
            if (w != have) { portENTER_CRITICAL(&mux); st.error = true; portEXIT_CRITICAL(&mux); sdFail("append ride file"); }
            else written += w;
            have = 0; lastWrite = millis();
        }
        if (closing) {
            if (path[0]) {                                  // a second stop request has no file left to close
                eventLog("RIDE LOG: closed %s, %lu bytes of rows", path, (unsigned long)written);
                float freeGB = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1073741824.0f;
                portENTER_CRITICAL(&mux); st.freeGB = freeGB; portEXIT_CRITICAL(&mux);
            }
            portENTER_CRITICAL(&mux); st.active = false; wantClose = false; portEXIT_CRITICAL(&mux);
            path[0] = 0;
        }
    }
}

void logBegin() {
    Preferences p; p.begin("ride", true); logAuto = p.getBool("l_auto", true); p.end();
    st.autoOn = logAuto;
    SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0);
    st.sdOk = SD_MMC.begin("/sdcard", true);               // 1-bit mode
    if (st.sdOk) st.freeGB = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1073741824.0f;
    Serial.printf("[log] SD %s\n", st.sdOk ? "mounted" : "not found");
    sbuf = xStreamBufferCreate(16384, 1);
    evtQ = psramQueue(48, sizeof(EvtLine));     // 12 KB of lines: PSRAM, not the internal RAM Bluetooth needs
    xTaskCreatePinnedToCore(writerTask, "sdlog", 8192, nullptr, 1, nullptr, 0);   // 8 KB: FAT ops + register snapshot job   // 6 KB: FAT + file ops
    if (st.sdOk) {                                       // boot report: is the card really writable, and what's on it?
        uint32_t evKB = 0, rides = 0;
        File ev = SD_MMC.open("/spotter/events.txt"); if (ev) { evKB = ev.size() / 1024; ev.close(); }
        File d = SD_MMC.open("/rides"); if (d) { for (File x = d.openNextFile(); x; x = d.openNextFile()) rides++; d.close(); }
        File probe = SD_MMC.open("/spotter/.probe", FILE_WRITE); bool wr = probe && probe.println("ok") > 0; if (probe) probe.close();
        eventLog("SD: card %.1f GB free, write test %s, events.txt %lu KB, %lu ride file(s) in /rides",
                 st.freeGB, wr ? "OK" : "FAILED", (unsigned long)evKB, (unsigned long)rides);
    } else eventLog("SD: NO CARD / card not readable - nothing will be logged");
}

void logStart(bool isAuto) {
    if (!st.sdOk || st.active || wantOpen) return;
    if (clockValid()) {
        time_t n = time(nullptr); struct tm t; localtime_r(&n, &t);
        strftime(pendingName, sizeof(pendingName), "%Y%m%d_%H%M%S.csv", &t);
    } else {
        Preferences p; p.begin("ride", false);
        uint32_t k = p.getULong("l_cnt", 0) + 1; p.putULong("l_cnt", k); p.end();
        snprintf(pendingName, sizeof(pendingName), "ride_%04lu.csv", (unsigned long)k);
    }
    autoStarted = isAuto;
    portENTER_CRITICAL(&mux);
    strncpy(st.file, pendingName, sizeof(st.file) - 1); st.rows = 0; st.startMs = millis(); st.active = true;
    portEXIT_CRITICAL(&mux);
    wantOpen = true;
}

void logStop() { portENTER_CRITICAL(&mux); if (st.active) wantClose = true; portEXIT_CRITICAL(&mux); }

void logSetAuto(bool on) {
    logAuto = on; st.autoOn = on;
    Preferences p; p.begin("ride", false); p.putBool("l_auto", on); p.end();
}

void logTick(float relPitch, bool govCut, float throttleV, float dacV) {
    uint32_t now = millis();
    // auto: start after 2 s above 3 mph, stop after 2 min parked (real data only)
    static uint32_t movingSince = 0, stoppedSince = 0;
    // No controller data link (comm wires not fitted): auto-log on throttle use instead of speed.
    static uint32_t thrSince = 0, idleSince = 0;
    // Each mode's timers restart whenever the other mode runs. A timer left over from the other mode
    // used to close an auto-started log the moment the controller went quiet (it restarts after every
    // SAVE): the no-link idle timer still held its value from boot, before the link came up.
    if (fd.commsActive) { thrSince = 0; idleSince = 0; } else { movingSince = 0; stoppedSince = 0; }
    if (logAuto && st.sdOk && !fd.commsActive) {
        bool onThr = throttleV > 1.2f;
        if (onThr) { idleSince = 0; if (!thrSince) thrSince = now; } else { thrSince = 0; if (!idleSince) idleSince = now; }
        if (!st.active && thrSince && now - thrSince > 1000) logStart(true);
        if (st.active && autoStarted && idleSince && now - idleSince > 120000) logStop();
    }
    if (logAuto && st.sdOk && fd.commsActive) {
        if (fd.vehicleSpeed > 3.0f) { stoppedSince = 0; if (!movingSince) movingSince = now; }
        else { movingSince = 0; if (!stoppedSince) stoppedSince = now; }
        if (!st.active && movingSince && now - movingSince > 2000) logStart(true);
        if (st.active && autoStarted && stoppedSince && now - stoppedSince > 120000) logStop();
    }
    if (!st.active || wantClose) return;
    static uint32_t last = 0;
    if (now - last < 100) return;                           // 10 Hz
    last = now;
    char line[240], ts[12] = "";
    if (clockValid()) { time_t n = time(nullptr); struct tm t; localtime_r(&n, &t); strftime(ts, sizeof(ts), "%H:%M:%S", &t); }
    // controller columns: real values only while the controller is talking, blank otherwise (no demo numbers)
    char ctl[80];
    if (fd.commsActive)
        snprintf(ctl, sizeof(ctl), "%.1f,%u,%.1f,%.1f,%.1f,%.0f,%d,%d", fd.vehicleSpeed, fd.motorRPM, fd.batteryVoltage,
                 fd.phaseAmps, fd.lineAmps, fd.batteryVoltage * fd.lineAmps, cToF(fd.controllerTemp), cToF(fd.motorTemp));
    else
        strcpy(ctl, ",,,,,,,");
    char gyr[12] = "";                                      // blank unless the frame sensor runs in SH-2 mode
    float pg = pitchGyroNow();
    if (isfinite(pg)) snprintf(gyr, sizeof(gyr), "%.1f", pg);
    int len = snprintf(line, sizeof(line), "%lu,%s,%s,%.1f,%d,%d,%.2f,%.2f,%u,%.3f,%.1f,%s,%.0f,%d,%.0f,%s,%d,%.1f,%.3f,%s,%s,%s\n",
        (unsigned long)now, ts, ctl, relPitch,
        wheelieGovEnabled ? 1 : 0, govCut ? 1 : 0, throttleV, dacV, fd.modeCode, trip.distMi, trip.whUsed,
        govMode == GOV_MODE_HOLD ? "HOLD" : "LIMIT", holdTargetDeg, holdActive ? 1 : 0, govRateDps,
        fd.commsActive ? (fdCfg.brake ? "1" : "0") : "", relayOn ? 1 : 0, pitchCorrNow(), accelTiltAccG(), gyr, govRateFromGyro ? "G" : "A",   // rate_src: G = gyro, A = from the angle
        govAngleGyro ? "G" : "S");         // ang_src: G = dash gyro angle, S = sensor's own angle
    if (len > 0 && xStreamBufferSend(sbuf, line, len, 0) == (size_t)len) {
        portENTER_CRITICAL(&mux); st.rows++; portEXIT_CRITICAL(&mux);
    }
}

void logGetStatus(LogStatus& out) { portENTER_CRITICAL(&mux); out = st; portEXIT_CRITICAL(&mux); }

// ============================================================ SD TOOLS ===
static uint16_t countFiles(const char* dir, const char* prefix = nullptr) {
    File d = SD_MMC.open(dir);
    if (!d || !d.isDirectory()) return 0;
    uint16_t n = 0;
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
        if (!f.isDirectory() && (!prefix || strncmp(f.name(), prefix, strlen(prefix)) == 0)) n++;
        f.close();
    }
    d.close();
    return n;
}

void sdGetInfo(SdInfo& o) {
    o = SdInfo();
    o.ok = st.sdOk;
    if (!o.ok) return;
    o.totalGB  = SD_MMC.totalBytes() / 1073741824.0f;
    o.freeGB   = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1073741824.0f;
    o.rideLogs = countFiles("/rides");
    o.backups  = countFiles("/spotter", "fd_backup");
    o.profiles = countFiles("/spotter/profiles");
}

int sdDeleteRideLogs() {
    if (!st.sdOk || st.active) return -1;
    File d = SD_MMC.open("/rides");
    if (!d || !d.isDirectory()) return 0;
    char paths[64][48]; int n = 0, removed = 0;
    for (;;) {                                   // collect then delete (don't delete while iterating)
        n = 0;
        d.rewindDirectory();
        for (File f = d.openNextFile(); f && n < 64; f = d.openNextFile()) {
            if (!f.isDirectory()) snprintf(paths[n++], sizeof(paths[0]), "/rides/%s", f.name());
            f.close();
        }
        if (!n) break;
        for (int i = 0; i < n; i++) if (SD_MMC.remove(paths[i])) removed++;
        if (n < 64) break;
    }
    d.close();
    st.freeGB = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1073741824.0f;
    Serial.printf("[sd] deleted %d ride logs\n", removed);
    return removed;
}

// Format: Arduino's SD_MMC has no format call, so unmount it, mount the card through ESP-IDF
// (which hands back the card handle), format it FAT32, unmount, and give it back to SD_MMC.
bool sdFormat() {
    if (st.active || wantOpen) return false;
    SD_MMC.end();
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = (gpio_num_t)SD_CLK; slot.cmd = (gpio_num_t)SD_CMD; slot.d0 = (gpio_num_t)SD_D0;
    esp_vfs_fat_sdmmc_mount_config_t mc = {};
    mc.format_if_mount_failed = true;           // an exFAT / unreadable card gets formatted right here
    mc.max_files = 4;
    mc.allocation_unit_size = 32 * 1024;
    sdmmc_card_t* card = nullptr;
    esp_err_t e = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mc, &card);
    bool ok = false;
    if (e == ESP_OK && card) {
        ok = esp_vfs_fat_sdcard_format("/sdcard", card) == ESP_OK;
        esp_vfs_fat_sdcard_unmount("/sdcard", card);
    }
    Serial.printf("[sd] format %s (mount err %d)\n", ok ? "OK" : "FAILED", (int)e);
    SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0);
    st.sdOk = SD_MMC.begin("/sdcard", true);
    if (st.sdOk) {
        SD_MMC.mkdir("/rides"); SD_MMC.mkdir("/spotter");
        st.freeGB = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1073741824.0f;
    }
    return ok && st.sdOk;
}
