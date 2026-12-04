// ============================================================================
// SPOTTER by Redline Labs — digital cockpit + IMU wheelie governor
// Hardware: Waveshare ESP32-S3-Touch-LCD-3.5 (ST7796 SPI 320x480 + FT6336 touch,
//           QMI8658 IMU, PCF85063 RTC, ES8311 codec, TCA9554 IO expander, AXP2101)
// Rendering: LVGL 9.2 (anti-aliased), landscape 480x320, partial SPI flush
// Interface module on the 2x16 header (see PIN MAP below)
// ============================================================================

#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <Wire.h>
#include "lcd_panel.h"            // esp_lcd ST7796, factory configuration
#include <SensorQMI8658.hpp>
#include <Preferences.h>
#include <lvgl.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include "app_state.h"
#include "fd_params_table.h"
#include "ui.h"
#include "phone_link.h"
#include "fd_ble.h"
#include "fd_write.h"
#include <nvs.h>
#include <SD_MMC.h>
#include <NimBLEDevice.h>
#include "audio.h"
#include "ride.h"
#include "ridelog.h"
#include "fd_proto.h"
#include "fd_mirror.h"
#include "profiles.h"

#define BOOT_BUTTON_PIN   0

// ============================================================================
// PIN MAP — 2x16 header J8  (module cable pin -> header pin -> GPIO)
// Pin numbers per the Waveshare pinout: odd pins on one row, even on the other.
//   cable 1  5 V in            -> J8 pin 2  5V     (pin 1 is BAT: never use it)
//   cable 2  GND               -> J8 pin 29 GND    (odd-row 4-pin: 25/27/29/31)
//   cable 3  3.3 V reference   -> J8 pin 31 3V3    (level-shifter LV side + sense clamp)
//   cable 4  DAC SDA           -> J8 pin 7  IO38   (odd-row 3-pin: 7/9/11)
//   cable 5  DAC SCL           -> J8 pin 9  IO39
//   cable 6  throttle sense    -> J8 pin 18 IO18   (ADC2_CH7, after the 10k/22k divider)
//   cable 7  FarDriver TX      -> J8 pin 25 RXD    (IO44)
//   cable 8  FarDriver RX      -> J8 pin 27 TXD    (IO43)
//   cable 9  relay enable      -> J8 pin 11 IO40
//   spare (keyless unlock)     -> J8 pin 5  IO21
// Pins 26/28 (IO7/IO8) are the board's own I2C (touch, IMU, RTC): never use them.
// IO45/IO46 are boot-strapping pins: keep them free. Only IO1-20 can read analog.
// Never plug in the camera: it shares IO17/18/21/38-48 with the header.
// ============================================================================
#define THROTTLE_IN_PIN   18       // ADC2_CH7 (fine with Bluetooth; ADC2 only clashes with Wi-Fi)
#define RELAY_EN_PIN      40       // HIGH = relay on = DAC drives the controller; LOW = stock throttle bypass
#define UNLOCK_PIN        21       // reserved: keyless unlock relay
#define DAC_I2C_SDA       38       // separate I2C bus for the 1 m cable to the module,
#define DAC_I2C_SCL       39       //  so cable noise can never upset touch / IMU / RTC
#define DAC_I2C_HZ        100000

#define THROTTLE_DIV_TOP_OHMS    10000.0f   // throttle signal -> sense node
#define THROTTLE_DIV_BOT_OHMS    10000.0f   // sense node -> GND: 10k (replaced the 22k, whose full-twist reading sat at the ADC ceiling)
static uint8_t dacAddr = 0x60;  // MCP4725: 0x60-0x67 depending on the chip variant (A0/A1/A2) and its A0 pin; found at boot
#define MCP4725_I2C_ADDR  dacAddr

// DAC supply: in the interface module the MCP4725 runs on the 5 V rail behind a
// BSS138 level shifter -> output 0 - 5 V, so the controller keeps its stock throttle settings.
#define DAC_SUPPLY_V      5.0f
#define DAC_MAX_OUT_V     (DAC_SUPPLY_V - 0.10f)
// Hall throttle range as measured at the throttle wire (before the divider)
#define HALL_REST_V       0.85f    // released
#define HALL_FULL_V       4.20f    // wide open
#define HALL_DEADBAND_V   0.10f    // ignore noise just above rest

// ---- on-board hardware ----
#define SCREEN_W 480
#define SCREEN_H 320
#define DISPLAY_ROTATION  1        // 1 or 3: landscape. Use 3 if the picture is upside down.
#define TOUCH_SWAP_XY     0        // leave 0; only if taps land mirrored/rotated (touch ring shows where)
#define TOUCH_INVERT_X    0
#define TOUCH_INVERT_Y    0

#define BOARD_I2C_SDA     8        // touch, IMU, RTC, codec, IO expander, AXP2101
#define BOARD_I2C_SCL     7
#define TOUCH_I2C_ADDR    0x38     // FT6336

#define FARDRIVER_TX_PIN  43
#define FARDRIVER_RX_PIN  44
#define FARDRIVER_BAUD    19200

#define LCD_SCLK          5
#define LCD_MOSI          1
#define LCD_MISO          2
#define LCD_DC            3
#define LCD_BL_GPIO       6
#define LCD_SPI_HZ        40000000

#define IO_EXPANDER_ADDR  0x20     // TCA9554
#define TCA9554_REG_OUT   0x01
#define TCA9554_REG_CONFIG 0x03
#define EXIO_CAM_PWDN     (1 << 0) // HIGH = camera powered down
#define EXIO_LCD_RST      (1 << 1)
#define EXIO_TP_INT       (1 << 2) // input
#define EXIO_PA_CTRL      (1 << 7) // speaker amplifier enable
#define EXIO_NS_MODE      EXIO_PA_CTRL   // name used by audio.cpp


TwoWire DacWire = TwoWire(1);

ActiveWindow currentWindow = WIN_DASHBOARD;

TelemetryState fd;
SensorQMI8658 qmi;
IMUdata acc, gyr;
Preferences prefs;

float pitchAngle        = 0.0f;     // PUBLISHED angle the governor uses (frame sensor if present, else dash IMU)
static float intPitch    = 0.0f;     // dash IMU (handlebar) fused angle: primary only if no frame sensor, else cross-check
// ---- frame sensor state (details in the 'Frame sensor' section) ----
static volatile uint32_t intBeatMs = 0;      // dash IMU freshness (used only when no frame sensor)
volatile bool extSeen = false;               // a frame sensor has talked since boot
bool extCalibrated = false;
static bool bootCalXcal = false; static size_t bootCalG0n = 0, bootCalNaxN = 0;   // what NVS held at boot (log)
static volatile uint32_t extLastMs = 0;
static volatile bool extTrustedPkt = false;
static volatile uint32_t extPkts = 0, extBadSum = 0, extJumps = 0, extSeqBreaks = 0, extBytes = 0;
static volatile float extRawP = 0, extRawR = 0;   // sensor's own pitch/roll, for the link readout
static volatile bool extMovedPending = false;    // boot check found the calibration doesn't match the mount
static float extGrav[3] = {0, 0, 1}, extGravAvg[3] = {0, 0, 1};   // latest gravity direction + ~0.3 s average
static float extG0[3] = {0, 0, 1}, extNAx[3] = {1, 0, 0}, extG0cal[3] = {0, 0, 1};
static portMUX_TYPE extMux = portMUX_INITIALIZER_UNLOCKED;
static void extSnapshot(float cur[3], float avg[3]) {
    portENTER_CRITICAL(&extMux);
    for (int i = 0; i < 3; i++) { if (cur) cur[i] = extGrav[i]; if (avg) avg[i] = extGravAvg[i]; }
    portEXIT_CRITICAL(&extMux);
}
static volatile bool imuPause = false, imuResync = false, gyroLearnedPending = false;
static volatile uint32_t imuBeatMs = 0;          // last good angle update from imuTask
static volatile bool guardLatch = false;         // guard saw a stalled loop -> hold idle until throttle released
static volatile uint16_t dacIdleCodeCache = 0;   // idle DAC code, refreshed by the loop, used by the guard
#define GOV_LOOKAHEAD_S     0.15f   // LIMIT mode look-ahead (v6 feel: free lifting)
// ---- HOLD mode (wheelie hold): PID on the frame angle, rider's throttle is always the ceiling ----
#define HOLD_ENGAGE_BELOW   9.0f    // controller takes over this many degrees below the target
#define HOLD_EXIT_DEG       4.0f    // front back under this = landed: hand control back
#define HOLD_EXIT_REQ       0.12f   // rider throttle under 12% = rolled off: hand control back instantly
#define HOLD_KP             0.020f  // power fraction per degree below target
#define HOLD_KD             0.015f  // power fraction per deg/s (rising fast = less power, falling = more)
#define HOLD_KI             0.200f  // learns the balance power: fraction per degree-second
#define HOLD_BASE           0.65f   // starting guess of the power that balances the bike
#define HOLD_I_MIN          0.05f
#define HOLD_I_MAX          0.85f
#define HOLD_CUT_LEAD_S     0.15f   // hard cut if angle + rate*this reaches the cutoff
#define GOV_CEILING_DEG     35.0f   // absolute ceiling (was 45). ride_0024: this bike+rider starts tipping over on its
                                    // own around 35-45 deg, so the backstop sits at the START of that zone
#define CEIL_LEAD_S         0.25f   // (was 0.40) replay of 177 pops: 0 cut earlier than SET ANGLE 25, all 7 high pops caught   // ride_0009 (100 Hz governor): front coasts only 2.5-5 deg after a cut at 43-56 deg/s;
                                    // 0.4 s allows ~4-8x that. (0.6 s + rate^2 cut every snap at 8-17 deg and slammed the front.)
#define CEIL_COAST_DECEL    1.0e9f  // rate^2 term disabled (it was fitted to logs distorted by the old 150-250 ms loop freezes)
#define CEIL_MIN_DEG        5.0f    // ceiling look-ahead only once the front is actually up
#define GOV_RATE_TAU_S      0.05f                // smoothing of the angle rate used for the prediction
#define GOV_TRIM_ZONE_DEG   5.0f                 // feather zone: full power until 5 deg below the cutoff, fades to 0 at it
                                                 // (was 10: rider lost ~25-45% power from 14-18 deg, ride_0024/0026)
#define GOV_LEAD_FREE_DPS   20.0f                // rises slower than this (feathering) get NO look-ahead
#define GOV_RETURN_S        0.5f
#define GOV_LEAD_MIN_DEG    4.0f    // look-ahead ignored below this angle (ground bumps/landings)
#define GOV_ZONE_FLOOR_DEG  8.0f    // trim never starts below this angle                 // after a trim/cut, full throttle comes back over this long
float govRateDps = 0.0f; static float govPredicted = 0.0f;   // for logging / display
uint8_t govMode = GOV_MODE_LIMIT;      // LIMIT = ceiling + cut (classic) / HOLD = balance the wheelie at holdTargetDeg
float   holdTargetDeg = 15.0f;         // HOLD mode target angle (rider-adjustable on the GOVERNOR page)
bool    holdActive = false;
bool    ceilingCut = false;            // 45 deg ceiling currently cutting (log / display)            // HOLD controller currently balancing (for log / display)
#define THROTTLE_FAULT_HI_V 4.85f                // above a hall throttle's ~4.2-4.4 V max: signal pulled toward 5 V
#define THROTTLE_ADC_CEIL_V 3.00f                // ESP32-S3 ADC at 11 dB tops out ~3.1 V: at/near this the reading
                                                 // is saturated and the real voltage is unknown (a 5 V fault reads
                                                 // ~4.5 V after the 10k/22k divider) -> treat as a fault too
#define IMU_STALE_MS        100
float pitchOffset       = 0.0f;
float g0[3]             = {0, 0, 1};
float nAx[3]            = {1, 0, 0};
bool  pitchCalibrated   = false;
float pitchSign         = 1.0f;     // +1 / -1, FLIP button on the governor setup screen (saved)
uint8_t calStep         = 0;
uint32_t calDoneAt      = 0;        // millis() of the last saved calibration (setup screen shows DONE)

uint8_t keyTarget  = KT_CUT;
int activeFdParamIdx = -1;
ActiveWindow keyReturn = WIN_PITCH_TUNE;

char    keyBuf[8]  = "";
uint8_t keyLen     = 0;
unsigned long lastMicros = 0;
bool imuReady      = false;

uint16_t targetPhaseAmps   = 240;
uint16_t targetLineAmps    = 110;
uint8_t  targetCtrlTemp    = 167;
uint8_t  targetMtrTemp     = 203;
float    targetPitchCut    = 26.0f;
bool     wheelieGovEnabled = false;
bool     throttleBypass    = false;

uint16_t editPhaseAmps     = 240;
uint16_t editLineAmps      = 110;
uint8_t  editCtrlTemp      = 167;
uint8_t  editMtrTemp       = 203;
float    editPitchCut      = 26.0f;
bool     editGovEnabled    = false;

bool showSaveToast         = false;
const char* toastMessage   = "";
unsigned long toastTimer   = 0;

// ---- Phone link (Bluetooth) ----
bool btEnabled            = true;    // persisted: "phone"/"bt_en"
bool notifHoldWhileRiding = true;    // persisted: "phone"/"hold"
bool linkShowPairHelp     = false;
static unsigned long tapSuppressUntil = 0;

static void savePhonePrefs() {
    prefs.begin("phone", false);
    prefs.putBool("bt_en", btEnabled);
    prefs.putBool("hold", notifHoldWhileRiding);
    prefs.end();
}

// ---- Ride features ----
// v1.3: full screens ("pages") fire taps on finger-lift and accept swipes; everything else is a
// pop-up editor (taps auto-repeat while held, X closes).
static bool isPage(ActiveWindow w) {
    switch (w) {
        case WIN_DASHBOARD: case WIN_SIMPLE: case WIN_WHEELIE: case WIN_TRAINER: case WIN_ENERGY:
        case WIN_TRIP: case WIN_MUSIC: case WIN_LINK: case WIN_SOUND: case WIN_FD_SETTINGS: case WIN_SETTINGS:
        case WIN_SDCARD: case WIN_PROFILES:
            return true;
        default: return false;
    }
}
uint8_t       editPackSeries    = 13;
float         editPackAh        = 30.0f;
unsigned long tripResetArmUntil = 0;
float lastThrottleV = 0, lastDacV = 0;     // ride log + wheelie page readout
volatile float gripSteadyV = 0;            // grip, smallest of the last 3 valid readings: "throttle released" for controller writes
float lastReqV = 0;                        // DAC volts the rider asked for, before the governor

int16_t lastTouchX = -1;
int16_t lastTouchY = -1;
unsigned long touchFeedbackTimer = 0;

// ============================================================================
// LVGL DISPLAY DRIVER
// ============================================================================
#define LV_BUF_LINES 20   // was 40: 2 x 19 KB instead of 2 x 38 KB of internal DMA RAM (frees ~38 KB for Bluetooth)
static lv_display_t* lvDisp = nullptr;

static volatile uint32_t lvFlushCount = 0;          // diagnostics: frames pushed to the panel
static lv_area_t lvLastArea;
static volatile bool lvDmaDone = true;   // set by the SPI DMA-done interrupt
static volatile uint32_t lvStuckFrames = 0, lvStuckSince = 0;
static void lvFlushCb(lv_display_t* disp, const lv_area_t* area, uint8_t* px) {
    const int16_t w = (int16_t)lv_area_get_width(area);
    const int16_t h = (int16_t)lv_area_get_height(area);
    lvFlushCount++; lvLastArea = *area;
    lv_draw_sw_rgb565_swap(px, (uint32_t)w * h);                        // panel wants high byte first
    if (!lvDmaDone) {
        // The last transfer never finished (DMA-done lost, e.g. a noise/power glitch). Queueing more
        // would eventually block forever inside esp_lcd and freeze the whole loop, so drop this frame.
        if (++lvStuckFrames == 1) lvStuckSince = millis();
        return;
    }
    if (lvStuckFrames) { lvStuckFrames = 0; }
    lvDmaDone = false;
    lcdDrawAsync(area->x1, area->y1, area->x2, area->y2, (const uint16_t*)px);
    // No flush_ready here: LVGL renders the next band into the 2nd buffer while this one is
    // still going out, then waits in lvFlushWait for the DMA-done flag.
}

// DMA-done interrupt only raises a flag (IRAM-safe even while flash is busy saving settings);
// LVGL waits on that flag in lvFlushWait before reusing the buffer.
static void IRAM_ATTR lvFlushDone(void*) { lvDmaDone = true; }
static void lvFlushWait(lv_display_t*) {
    uint32_t t0 = millis();
    while (!lvDmaDone && millis() - t0 < 100) { }
}

static uint32_t lvTickCb() { return millis(); }

// ============================================================================
// SCREEN AUTO-FLIP (v1.3) — picture + touch turn 180 deg when the dash is mounted upside down.
// The motion sensor's Y axis runs along the screen's up/down direction (the same axis the 1D pitch
// uses), so the sign of gravity on Y says which way up the screen is. flipRefSign is that sign
// when the screen is right way up; it is learned whenever the rider forces NORMAL or FLIPPED.
// AUTO only re-decides with the bike nearly stopped and a steady, clear reading for 1.5 s,
// so a wheelie or a bump never flips the screen mid-ride.
// ============================================================================
uint8_t screenMode    = SCR_AUTO;
bool    screenFlipped = false;
static float flipRefSign = 1.0f;
#define FLIP_MIN_G      0.35f     // |gravity along screen up/down| must exceed this to decide
#define FLIP_HOLD_MS    1500
#define FLIP_MAX_MPH    2.0f

static void applyScreenFlip(bool f) {
    if (f == screenFlipped) return;
    uint32_t t0 = millis();
    while (!lvDmaDone && millis() - t0 < 100) { }          // never change MADCTL mid-transfer
    if (!lcdSetFlip(f)) return;
    screenFlipped = f;
    lv_obj_invalidate(lv_screen_active());                 // redraw everything the new way up
    lv_obj_invalidate(lv_layer_top());
    Serial.printf("[screen] %s\n", f ? "flipped 180" : "normal");
}
static float screenUpG() {                                 // gravity along screen up/down, in g (signed)
    float n = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
    return n > 0.3f ? acc.y / n : 0.0f;
}
static void updateScreenFlip() {
    if (screenMode == SCR_NORMAL)  { applyScreenFlip(false); return; }
    if (screenMode == SCR_FLIPPED) { applyScreenFlip(true);  return; }
    static bool cand = false; static uint32_t since = 0;
    if (!imuReady || fd.vehicleSpeed > FLIP_MAX_MPH) { since = 0; return; }
    float g = screenUpG();
    if (fabsf(g) < FLIP_MIN_G) { since = 0; return; }       // screen lying too flat to tell
    bool want = (g * flipRefSign) < 0.0f;
    if (want == screenFlipped) { since = 0; return; }
    if (since == 0 || cand != want) { cand = want; since = millis(); return; }
    uint32_t hold = millis() < 8000 ? 200 : FLIP_HOLD_MS;   // right after power-on: turn almost at once
    if (millis() - since >= hold) { applyScreenFlip(want); since = 0; }
}
// Settings > SCREEN button: AUTO -> NORMAL -> FLIPPED -> AUTO. Forcing a way up also teaches AUTO.
void cycleScreenMode() {
    screenMode = (screenMode + 1) % SCR_MODE_COUNT;
    if (screenMode != SCR_AUTO && imuReady) {
        float g = screenUpG();
        if (fabsf(g) >= FLIP_MIN_G) flipRefSign = (g > 0 ? 1.0f : -1.0f) * (screenMode == SCR_NORMAL ? 1.0f : -1.0f);
    }
    prefs.begin("gov", false); prefs.putUChar("scr_mode", screenMode); prefs.putFloat("scr_ref", flipRefSign); prefs.end();
    if (screenMode == SCR_NORMAL) applyScreenFlip(false);
    if (screenMode == SCR_FLIPPED) applyScreenFlip(true);
    static const char* const M[3] = { "SCREEN: AUTO", "SCREEN: NORMAL", "SCREEN: FLIPPED" };
    toastMessage = M[screenMode]; showSaveToast = true; toastTimer = millis();
}

// ---- Boot diagnostics: Serial + on-screen log until LVGL draws its first frame ----
static int bootLine = 0;
static void bootStep(const char* what) {
    size_t inFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t psFree = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    Serial.printf("[boot] %-14s internal free %6u  psram free %7u\n", what, (unsigned)inFree, (unsigned)psFree);
    bootLine++;
}

void initLvgl() {
    lv_init();
    lv_tick_set_cb(lvTickCb);
    lvDisp = lv_display_create(SCREEN_W, SCREEN_H);
    lv_display_set_color_format(lvDisp, LV_COLOR_FORMAT_RGB565);
    const size_t bufBytes = SCREEN_W * LV_BUF_LINES * sizeof(uint16_t);
    void* buf1 = heap_caps_malloc(bufBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);  // SPI DMA needs internal RAM
    void* buf2 = heap_caps_malloc(bufBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);  // 2nd band: draw while sending
    lv_display_set_buffers(lvDisp, buf1, buf2, bufBytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(lvDisp, lvFlushCb);
    lv_display_set_flush_wait_cb(lvDisp, lvFlushWait);
    lcdSetDoneCallback(lvFlushDone, lvDisp);
}

// ============================================================================
// HARDWARE / LOGIC
// ============================================================================
int selectedFdCategory = -1;
int scrollOffsetY = 0;
int maxScrollOffset = 0;

// Writes are verified by reading the register back and retried: if the LCD-reset write
// were lost, the panel would stay in reset and the screen would stay black.
static bool exioReadReg(uint8_t reg, uint8_t& val) {
    Wire.beginTransmission(IO_EXPANDER_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)IO_EXPANDER_ADDR, (uint8_t)1) != 1) return false;
    val = Wire.read();
    return true;
}
bool writeIOExpander(uint8_t reg, uint8_t val) {
    for (int attempt = 0; attempt < 5; attempt++) {
        Wire.beginTransmission(IO_EXPANDER_ADDR);
        Wire.write(reg);
        Wire.write(val);
        uint8_t rb = 0;
        if (Wire.endTransmission() == 0 && exioReadReg(reg, rb) && rb == val) return true;
        delay(5);
    }
    Serial.printf("[exio] write reg %u = 0x%02X FAILED\n", reg, val);
    return false;
}

static uint8_t exioOut = 0;

void exioSet(uint8_t mask, bool on) {
    if (on) exioOut |= mask; else exioOut &= ~mask;
    writeIOExpander(TCA9554_REG_OUT, exioOut);
}

bool boardPowerInit();   // board_power.cpp

void initBoardHardware() {
    boardPowerInit();     // AXP2101 rails exactly like the factory firmware - BEFORE the LCD reset
    uint8_t probe = 0;
    Serial.printf("[exio] TCA9554 at 0x20: %s\n", exioReadReg(TCA9554_REG_CONFIG, probe) ? "found" : "NOT FOUND");
    pinMode(LCD_BL_GPIO, OUTPUT);
    digitalWrite(LCD_BL_GPIO, LOW);
    // EXACT factory BSP sequence: only EXIO1 (LCD/touch reset) and EXIO7 (amp) become outputs.
    // EXIO0 (camera PWDN) is left alone as an input - driving it broke the panel on this board.
    exioOut = EXIO_PA_CTRL;                                        // LCD held in reset, amp on
    writeIOExpander(TCA9554_REG_OUT, exioOut | EXIO_CAM_PWDN);     // (EXIO0 bit ignored while input)
    writeIOExpander(TCA9554_REG_CONFIG, 0xFF & ~(EXIO_LCD_RST | EXIO_PA_CTRL));
    delay(100);
    exioSet(EXIO_LCD_RST, true);
    delay(120);
    uint8_t outNow = 0, cfgNow = 0;
    exioReadReg(TCA9554_REG_OUT, outNow); exioReadReg(TCA9554_REG_CONFIG, cfgNow);
    Serial.printf("[exio] out=0x%02X config=0x%02X (LCD reset %s)\n", outNow, cfgNow, (outNow & EXIO_LCD_RST) ? "released" : "STILL LOW");
}

void setBacklight(bool on) { digitalWrite(LCD_BL_GPIO, on ? HIGH : LOW); }

// FT6336: reg 0x02 = touch count, 0x03..0x06 = P1 XH XL YH YL (panel-native portrait 320x480)
static bool readTouchHW(int16_t &screenX, int16_t &screenY) {
    Wire.beginTransmission(TOUCH_I2C_ADDR);
    Wire.write(0x02);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)TOUCH_I2C_ADDR, (uint8_t)5) != 5) return false;
    uint8_t b[5]; for (int i = 0; i < 5; i++) b[i] = Wire.read();
    uint8_t n = b[0] & 0x0F;
    if (n < 1 || n > 2) return false;
    int32_t nx = ((b[1] & 0x0F) << 8) | b[2];      // 0..319
    int32_t ny = ((b[3] & 0x0F) << 8) | b[4];      // 0..479
#if TOUCH_SWAP_XY
    { int32_t t = nx; nx = ny * 319 / 479; ny = t * 479 / 319; }
#endif
#if TOUCH_INVERT_X
    nx = 319 - nx;
#endif
#if TOUCH_INVERT_Y
    ny = 479 - ny;
#endif
#if DISPLAY_ROTATION == 3
    int32_t x = 479 - ny, y = nx;                  // MADCTL MY|MV
#else
    int32_t x = ny,       y = 319 - nx;            // panel MADCTL = MV (lcd_panel.cpp, mirror off)
#endif
    if (screenFlipped) { x = (SCREEN_W - 1) - x; y = (SCREEN_H - 1) - y; }   // picture turned 180 deg
    screenX = (int16_t)constrain(x, 0L, (long)(SCREEN_W - 1));
    screenY = (int16_t)constrain(y, 0L, (long)(SCREEN_H - 1));
    return true;
}

// Touch is sampled by its own 100 Hz task, so a quick tap is never missed while the main loop
// is busy drawing. A finger-down is latched: the loop always sees at least one "touching"
// sample (at the first-contact position) for every press, however short.
static volatile bool tchNow = false, tchLatched = false;
static volatile int16_t tchX = 0, tchY = 0, tchLX = 0, tchLY = 0;
static volatile bool touchTaskRunning = false;
static void touchTask(void*) {
    TickType_t last = xTaskGetTickCount();
    bool prev = false;
    for (;;) {
        int16_t x, y;
        bool t = readTouchHW(x, y);
        if (t) { tchX = x; tchY = y; if (!prev) { tchLX = x; tchLY = y; tchLatched = true; } }
        tchNow = t; prev = t;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
}
bool getTouchPoint(int16_t &screenX, int16_t &screenY) {
    bool t;
    if (!touchTaskRunning) t = readTouchHW(screenX, screenY);
    else if (tchLatched) { tchLatched = false; screenX = tchLX; screenY = tchLY; t = true; }
    else { t = tchNow; screenX = tchX; screenY = tchY; }
    if (t) { lastTouchX = screenX; lastTouchY = screenY; touchFeedbackTimer = millis(); }
    return t;
}

// ---------------- 3D Vector Pitch / Roll Extraction Core ----------------

void normalize(float v[3]) {
    float length = sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
    if (length > 0) { v[0] /= length; v[1] /= length; v[2] /= length; }
}

float dotProd(const float a[3], const float b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

void crossProd(const float a[3], const float b[3], float out[3]) {
    out[0] = a[1]*b[2] - a[2]*b[1];
    out[1] = a[2]*b[0] - a[0]*b[2];
    out[2] = a[0]*b[1] - a[1]*b[0];
}

float calculateInstantPitch();

// 1D fallback pitch (used until CALIBRATE is run). Positive = nose up / screen tilting
// back toward the rider. Flip PITCH_1D_SIGN to -1.0f if a different mounting reads backwards.
// (After CALIBRATE the direction is learned automatically and this sign no longer matters.)
#define PITCH_1D_SIGN  1.0f
static float pitch1D(float ay, float az) { return PITCH_1D_SIGN * atan2f(ay, az) * 180.0f / PI; }

static float g0cal[3] = {0, 0, 1};                        // level captured by the last CALIBRATE (ZERO sanity check)
static float gyroBias[3];
static float calG0[3] = {0, 0, 1};        // pending level vector (CALIBRATE step 1); live g0 untouched until save
// Live readouts for the governor setup screen, so the bike can be held straight while calibrating.
//  lean: sideways tilt in degrees. Measured against the previous calibration's wheelie axis when
//        there is one (re-calibrating), otherwise against the screen's left-right edge
//        (assumes the dash isn't twisted left/right on the bar).
//  tilt: during step 2, total tilt away from the level captured in step 1.
// returns 0 = no lean reference, 1 = lean from last calibration, 2 = lean from screen edge
int calLive(float& tilt, float& lean) {
    if (extSeen) {                                        // frame sensor
        float cur[3]; extSnapshot(cur, nullptr); normalize(cur);
        const float* lvl = (calStep == 2) ? calG0 : extG0;
        float ref[3];
        if (extCalibrated) { ref[0] = extNAx[0]; ref[1] = extNAx[1]; ref[2] = extNAx[2]; }
        else { ref[0] = 0; ref[1] = 1; ref[2] = 0; }      // sensor's own left-right axis until calibrated
        float d = dotProd(ref, lvl);
        for (int i = 0; i < 3; i++) ref[i] -= d * lvl[i];
        normalize(ref);
        lean = asinf(constrain(dotProd(cur, ref), -1.0f, 1.0f)) * 180.0f / PI;
        tilt = acosf(constrain(dotProd(cur, lvl), -1.0f, 1.0f)) * 180.0f / PI;
        if (calStep != 2) {                                // lean vs an old calibration only means something
            float fromCal = acosf(constrain(dotProd(cur, extG0cal), -1.0f, 1.0f)) * 180.0f / PI;
            if (!extCalibrated || fromCal > 15.0f) return 0;   // ... if the mount hasn't changed since
        }
        return 1;
    }
    float cur[3] = {acc.x, acc.y, acc.z};
    normalize(cur);
    float ref[3];
    int mode;
    const float* lvl = (calStep == 2) ? calG0 : g0;
    if (pitchCalibrated) { ref[0] = nAx[0]; ref[1] = nAx[1]; ref[2] = nAx[2]; mode = 1; }
    else { ref[0] = 1; ref[1] = 0; ref[2] = 0; mode = 2; }
    float d = dotProd(ref, lvl);                          // keep the axis perpendicular to "level"
    for (int i = 0; i < 3; i++) ref[i] -= d * lvl[i];
    normalize(ref);
    lean = asinf(constrain(dotProd(cur, ref), -1.0f, 1.0f)) * 180.0f / PI;
    tilt = acosf(constrain(dotProd(cur, lvl), -1.0f, 1.0f)) * 180.0f / PI;
    if (!pitchCalibrated && calStep != 2) mode = 0;       // first-ever calibration, step 1: use a level
    return mode;
}
void resetGyroLearning();
const char* calibrateStepInner();
static void imuPauseWait();
static const char* calibrateStepExt();
const char* calibrateStep() {
    if (extSeen) return calibrateStepExt();             // frame sensor: its own calibration
    imuPauseWait();
    const char* r = calibrateStepInner();
    imuResync = true; imuPause = false;
    return r;
}
const char* calibrateStepInner() {
    float sumX = 0, sumY = 0, sumZ = 0;
    int samples = 0;
    for (int i = 0; i < 50; i++) {
        if (qmi.getAccelerometer(acc.x, acc.y, acc.z)) {
            sumX += acc.x; sumY += acc.y; sumZ += acc.z;
            samples++;
        }
        delay(10);
    }
    if (samples == 0) return "SENSOR ERROR";

    if (calStep == 1) {
        calG0[0] = sumX / samples; calG0[1] = sumY / samples; calG0[2] = sumZ / samples;
        normalize(calG0);
        calStep = 2;
        return "LEVEL SET. LIFT FRONT, TAP";
    } else if (calStep == 2) {
        float g1[3] = { sumX / samples, sumY / samples, sumZ / samples };
        normalize(g1);
        // Reject if the bike wasn't tilted enough (axis would be noise) — stay on step 2
        float tiltDeg = acosf(constrain(dotProd(calG0, g1), -1.0f, 1.0f)) * 180.0f / PI;
        if (tiltDeg < 10.0f) return "TILT MORE (10+ DEG), TAP";
        if (pitchCalibrated) {                            // lean check against the last calibration's axis
            float t, ln; calLive(t, ln);
            if (fabsf(ln) > 4.0f) { static char m[40]; snprintf(m, sizeof(m), "LEANING %.0f DEG: STRAIGHTEN, TAP", fabsf(ln)); return m; }
        }
        float ax[3];
        crossProd(calG0, g1, ax);              // axis chosen so level->wheelie = POSITIVE
        normalize(ax);
        for (int i = 0; i < 3; i++) { nAx[i] = ax[i]; g0[i] = calG0[i]; g0cal[i] = calG0[i]; }

        pitchCalibrated = true;
        calStep = 0;
        pitchOffset = 0.0f;   // 3D mode measures from g0 directly; drop any old 1D offset
        pitchSign   = 1.0f;   // direction is learned from the wheelie step; clear any FLIP
        intPitch    = calculateInstantPitch();

        prefs.begin("gov", false);
        prefs.putBytes("g0", g0, sizeof(g0));
        prefs.putBytes("nax", nAx, sizeof(nAx));
        prefs.putBytes("g0cal", g0cal, sizeof(g0cal));
        prefs.putBool("cal", true);
        prefs.putFloat("off1d", 0.0f);
        prefs.putFloat("psign", 1.0f);
        prefs.end();
        resetGyroLearning();
        calDoneAt = millis();
        return "CALIBRATION SAVED!";
    }
    return "ERROR";
}

void zeroHandlebarAngleInner();
static void gyroMeasureBias(int n);
// ZERO refuses unless the bike is still and (3D) within 10 deg of the calibrated level: a stray
// tap mid-wheelie (or zeroing on a stand) would otherwise shift every angle and make the governor
// cut late by that amount.
static void imuPauseWait();
static const char* zeroExt();
static bool extCalSave();
const char* zeroHandlebarAngle() {
    if (extSeen) return zeroExt();
    imuPauseWait();
    const char* msg = "ZEROED";
    float mx = 0;
    for (int i = 0; i < 20; i++) {                        // moving?
        float x, y, z;
        if (qmi.getGyroscope(x, y, z)) {
            float m = sqrtf((x - gyroBias[0]) * (x - gyroBias[0]) + (y - gyroBias[1]) * (y - gyroBias[1]) + (z - gyroBias[2]) * (z - gyroBias[2]));
            if (m > mx) mx = m;
        }
        delay(3);
    }
    float a[3] = {0, 0, 0}; int k = 0;
    for (int i = 0; i < 10; i++) { if (qmi.getAccelerometer(acc.x, acc.y, acc.z)) { a[0] += acc.x; a[1] += acc.y; a[2] += acc.z; k++; } delay(3); }
    float tiltFromCal = 0;
    if (k) { normalize(a); tiltFromCal = acosf(constrain(dotProd(a, g0cal), -1.0f, 1.0f)) * 180.0f / PI; }
    if (mx > 6.0f) msg = "HOLD STILL - NOT ZEROED";
    else if (!k) msg = "SENSOR ERROR - NOT ZEROED";
    else if (pitchCalibrated && tiltFromCal > 10.0f) {
        static char m[40]; snprintf(m, sizeof(m), "NOT LEVEL (%.0f DEG) - NOT ZEROED", tiltFromCal); msg = m;
    } else {
        zeroHandlebarAngleInner();
        gyroMeasureBias(100);                             // bike is still while zeroing: re-measure gyro offset
    }
    eventLog("ZERO: %s (moving %.1f deg/s, %.1f deg from calibrated level)", msg, mx, tiltFromCal);
    if (msg[0] == 'Z') imuResync = true;                  // only a successful ZERO (bike still) re-trusts the angle
    imuPause = false;
    return msg;
}
void zeroHandlebarAngleInner() {
    float sumX = 0, sumY = 0, sumZ = 0;
    int samples = 0;
    for (int i = 0; i < 30; i++) {
        if (qmi.getAccelerometer(acc.x, acc.y, acc.z)) { 
            sumX += acc.x; sumY += acc.y; sumZ += acc.z;
            samples++; 
        }
        delay(10);
    }
    if (samples > 0) {
        g0[0] = sumX / samples; g0[1] = sumY / samples; g0[2] = sumZ / samples;
        normalize(g0);
        
        // If nAx is zero length (uncalibrated 3D vector), force a default landscape axis
        if (nAx[0] == 0 && nAx[1] == 0 && nAx[2] == 0) {
            nAx[0] = 1; nAx[1] = 0; nAx[2] = 0;
        }

        if (pitchCalibrated) {
            // 3D mode: g0 IS the zero reference, so no extra offset is needed
            pitchOffset = 0.0f;
            intPitch    = 0.0f;                       // snap the low-pass filter to zero
        } else {
            // 1D fallback mode ignores g0 -> zero it with an offset instead
            float rawNow = pitch1D(sumY / samples, sumZ / samples);
            pitchOffset = rawNow;
            intPitch    = rawNow;                     // relativePitch = 0 immediately
        }

        prefs.begin("gov", false);
        prefs.putBytes("g0", g0, sizeof(g0));
        prefs.putFloat("off1d", pitchOffset);        // was never saved before -> stale offset on boot
        prefs.end();
    }
}

float calculateInstantPitch() {
    if (!pitchCalibrated) {
        // Fallback: 1D simple trigonometric pitch (fails at high angles if board is crooked)
        return pitch1D(acc.y, acc.z);
    }

    float cur[3] = {acc.x, acc.y, acc.z};
    normalize(cur);
    
    // Project current gravity vector onto the 3D plane of the wheelie rotation
    float cur_dot_nAx = dotProd(cur, nAx);
    float cur_proj[3] = {
        cur[0] - cur_dot_nAx * nAx[0],
        cur[1] - cur_dot_nAx * nAx[1],
        cur[2] - cur_dot_nAx * nAx[2]
    };
    normalize(cur_proj);

    // Project baseline gravity vector onto rotation plane
    float g0_proj[3]; 
    float g0_dot_nAx = dotProd(g0, nAx);
    g0_proj[0] = g0[0] - g0_dot_nAx * nAx[0];
    g0_proj[1] = g0[1] - g0_dot_nAx * nAx[1];
    g0_proj[2] = g0[2] - g0_dot_nAx * nAx[2];
    normalize(g0_proj);

    float dp = dotProd(g0_proj, cur_proj);
    dp = constrain(dp, -1.0f, 1.0f);
    float angle = acos(dp) * 180.0f / PI;

    // Determine direction (up/down) using cross product vs normal axis
    float crossP[3];
    crossProd(g0_proj, cur_proj, crossP);
    if (dotProd(crossP, nAx) < 0) {
        angle = -angle;
    }
    
    return angle;
}

// ---------------- Gyro + accelerometer fusion (v1.7) ----------------
// The accelerometer alone can't tell "nose up" from "speeding up" (0.3 g of launch reads as
// ~17 deg). The gyro measures rotation only, so it carries the angle; the accelerometer only
// nudges it back slowly while riding (max 0.4 deg/s), and settles it quickly only when the
// bike is truly parked (no rotation, no vibration, motor stopped).
// Runs in its own 333 Hz task. Gyro offset is measured at boot and at every ZERO, and tracked
// while parked.
// Gyro direction comes from physics, not learning: a world-fixed vector seen from a rotating
// body turns the opposite way (dv/dt = -w x v). With the 3D angle measured about nAx from g0,
// d(angle)/dt = -(w . nAx); with the 1D fallback atan2(ay, az), d(angle)/dt = +w.x.
// A running cross-check against the accelerometer flips it (and logs) only on strong evidence.
#define FUSE_TAU_S        3.0f
#define IMU_PERIOD_MS      3
#define GYRO_FLIP_VOTES   25
// gyroBias[3] (deg/s per axis) is declared above, next to ZERO
static volatile float gyroSignFix = 1.0f; // multiplies the physics sign; -1 only if the check proves it
static volatile bool gyroFlippedPending = false;
static inline float gyroSignNow() { return gyroSignFix * (pitchCalibrated ? -1.0f : PITCH_1D_SIGN); }
static void gyroMeasureBias(int n) {      // bike must be still
    float sx = 0, sy = 0, sz = 0; int k = 0;
    for (int i = 0; i < n; i++) {
        float x, y, z;
        if (qmi.getGyroscope(x, y, z)) { sx += x; sy += y; sz += z; k++; }
        delay(3);
    }
    if (k > n / 2) { gyroBias[0] = sx / k; gyroBias[1] = sy / k; gyroBias[2] = sz / k; }
    Serial.printf("[imu] gyro offset %.2f %.2f %.2f deg/s\n", gyroBias[0], gyroBias[1], gyroBias[2]);
}
static volatile bool angleTrusted = false;    // false after a gyro failure or timing gap, until parked/re-zeroed
static bool fusePitch(float accPitch, float dt) {
    static float prevAcc = 0.0f, chkAcc = 0.0f, chkGyro = 0.0f, gRest = 0.0f;
    static float aSlow[3] = {0, 0, 0};
    static int votes = 0;
    static uint32_t stillSince = 0, win = 0;
    if (dt <= 0.0f || dt > 0.1f) {
        // Timing gap: rotation during the gap is unknown and the accelerometer may be lying (acceleration),
        // so the angle is NOT trusted again until the bike is parked or re-zeroed.
        if (dt > 0.1f) angleTrusted = false;
        intPitch = accPitch; prevAcc = accPitch; aSlow[0] = acc.x; aSlow[1] = acc.y; aSlow[2] = acc.z; return false;
    }

    float gx = 0, gy = 0, gz = 0;
    bool gyroOk = qmi.getGyroscope(gx, gy, gz);
    if (gyroOk) { gyr.x = gx; gyr.y = gy; gyr.z = gz; }
    float bx = gx - gyroBias[0], by = gy - gyroBias[1], bz = gz - gyroBias[2];
    float r = 0.0f;                                        // deg/s about the wheelie axis, sensor sign
    if (gyroOk) r = pitchCalibrated ? (bx * nAx[0] + by * nAx[1] + bz * nAx[2]) : bx;
    float rate = gyroSignNow() * r;                        // deg/s of the angle itself

    // --- is the bike truly parked? (not just "steady": steady acceleration fools the accelerometer)
    float gNorm = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
    if (gRest == 0.0f) gRest = gNorm;
    gRest += (dt / 20.0f) * (gNorm - gRest);
    bool accClean = fabsf(gNorm - gRest) < 0.06f * gRest;
    float ka = dt / (0.2f + dt);                           // vibration = accel minus its 0.2 s average
    aSlow[0] += ka * (acc.x - aSlow[0]); aSlow[1] += ka * (acc.y - aSlow[1]); aSlow[2] += ka * (acc.z - aSlow[2]);
    float vib = sqrtf((acc.x - aSlow[0]) * (acc.x - aSlow[0]) + (acc.y - aSlow[1]) * (acc.y - aSlow[1]) + (acc.z - aSlow[2]) * (acc.z - aSlow[2]));
    float gyrMag = sqrtf(bx * bx + by * by + bz * bz);
    bool motorStopped = !fd.commsActive || fd.motorRPM < 30;
    bool still = gyroOk && accClean && gyrMag < 2.5f && vib < 0.02f && motorStopped;
    if (!still) stillSince = 0; else if (!stillSince) stillSince = millis();
    bool settled = stillSince && millis() - stillSince > 500;
    if (settled) {                                         // track gyro offset while parked
        gyroBias[0] += 0.002f * bx; gyroBias[1] += 0.002f * by; gyroBias[2] += 0.002f * bz;
    }

    // --- cross-check gyro direction against the accelerometer (slow, clean tilts only)
    if (gyroOk) {
        chkAcc += accPitch - prevAcc; chkGyro += rate * dt;
        if (millis() - win > 100) {
            win = millis();
            if (accClean && vib < 0.03f && motorStopped && fabsf(chkAcc) > 1.0f && fabsf(chkGyro) > 1.0f) {
                votes += ((chkAcc > 0) == (chkGyro > 0)) ? 1 : -1;
                votes = constrain(votes, -GYRO_FLIP_VOTES, GYRO_FLIP_VOTES);
                if (votes <= -GYRO_FLIP_VOTES) { gyroSignFix = -gyroSignFix; votes = 0; gyroFlippedPending = true; }
            }
            chkAcc = 0.0f; chkGyro = 0.0f;
        }
    }
    prevAcc = accPitch;

    if (!gyroOk) { angleTrusted = false; return false; }   // no accelerometer-only fallback: it can't tell tilt from acceleration

    intPitch += rate * dt;
    float err = accPitch - intPitch;
    if (settled) {                                         // parked: settle fast, angle trustworthy again
        intPitch += err * (dt / (0.4f + dt));
        if (millis() - stillSince > 1500) angleTrusted = true;
    }
    else {
        float maxStep = 0.4f * dt;                         // riding: accelerometer may only nudge
        intPitch += constrain(err * (dt / (FUSE_TAU_S + dt)), -maxStep, maxStep);
    }
    return true;
}
// ---------------- Frame sensor (v1.8): Nano 33 IoT bridge now, BNO085 later ----------------
// A sensor bolted to the FRAME sends BNO08x "UART-RVC" packets (115200 baud, 100/s) into GPIO41
// (module DASH-B pin 4). Steering and the handlebar mount can't affect it. Once a frame sensor has
// been heard since boot it is THE angle source: if it goes quiet the governor faults (idle) instead
// of silently falling back to the handlebar IMU. The dash IMU keeps running as a logged cross-check.
//   packet: AA AA | idx | yaw pitch roll (i16 LE, 0.01 deg) | ax ay az (i16 LE, mg) | MI | MR | rsv | sum(2..17)
//   MI = health from the Nano (0 trusted, 1 starting, 2 untrusted); a real BNO085 always sends 0.
#define FRAME_RX_PIN     41
#define FRAME_BAUD       115200
#define FRAME_STALE_MS   50                   // 5 missed packets -> angle not fresh
// Signed angle of 'cur' from 'lvl' about axis 'n' (same 3D method as the dash IMU calibration)
static float vecPitch(const float curIn[3], const float lvlIn[3], const float n[3]) {
    float cur[3] = {curIn[0], curIn[1], curIn[2]}, lvl[3] = {lvlIn[0], lvlIn[1], lvlIn[2]};
    normalize(cur);
    float dc = dotProd(cur, n), dl = dotProd(lvl, n);
    for (int i = 0; i < 3; i++) { cur[i] -= dc * n[i]; lvl[i] -= dl * n[i]; }
    normalize(cur); normalize(lvl);
    float ang = acosf(constrain(dotProd(lvl, cur), -1.0f, 1.0f)) * 180.0f / PI;
    float cx[3]; crossProd(lvl, cur, cx);
    return dotProd(cx, n) < 0 ? -ang : ang;
}
static uint8_t frBuf[19], frLen = 0;
static void frameHandle() {
    static uint8_t lastIdx = 0, seqOk = 0; static bool haveIdx = false, haveAng = false;
    static float prevP = 0, prevR = 0;
    uint8_t idx = frBuf[2];
    bool inSeq = haveIdx && (uint8_t)(lastIdx + 1) == idx;
    lastIdx = idx; haveIdx = true;
    if (!inSeq) { seqOk = 0; extSeqBreaks++; return; }          // after any break: need 2 in a row
    if (seqOk < 255) seqOk++;
    float p = (int16_t)(frBuf[5] | (frBuf[6] << 8)) * 0.01f;
    float r = (int16_t)(frBuf[7] | (frBuf[8] << 8)) * 0.01f;
    if (haveAng && (fabsf(p - prevP) > 20.0f || fabsf(r - prevR) > 20.0f)) {   // >2000 deg/s: corrupt, not real
        extJumps++; prevP = p; prevR = r; return;
    }
    prevP = p; prevR = r; haveAng = true;
    extRawP = p; extRawR = r;
    const float D2R = PI / 180.0f;
    float g[3] = { -sinf(p * D2R), sinf(r * D2R) * cosf(p * D2R), cosf(r * D2R) * cosf(p * D2R) };
    portENTER_CRITICAL(&extMux);
    for (int i = 0; i < 3; i++) { extGrav[i] = g[i]; extGravAvg[i] += 0.03f * (g[i] - extGravAvg[i]); }
    portEXIT_CRITICAL(&extMux);
    extTrustedPkt = (frBuf[15] == 0);
    extLastMs = millis();
    if (!extSeen) {
        for (int i = 0; i < 3; i++) extGravAvg[i] = g[i];
        extSeen = true;
        eventLog("FRAME SENSOR: detected on GPIO41 -> it is now the governor's angle source");
    }
    extPkts++;
}
static void frameRxPoll() {
    while (Serial2.available()) {
        uint8_t b = Serial2.read();
        extBytes++;
        if (frLen == 0) { if (b == 0xAA) frBuf[frLen++] = b; continue; }
        if (frLen == 1) { if (b == 0xAA) frBuf[frLen++] = b; else frLen = 0; continue; }
        frBuf[frLen++] = b;
        if (frLen == 19) {
            uint8_t sum = 0; for (int i = 2; i <= 17; i++) sum += frBuf[i];
            if (sum == frBuf[18]) frameHandle(); else extBadSum++;
            frLen = 0;
        }
    }
}
// Called by imuTask every 3 ms: pick the angle the governor sees, and its freshness
static void publishAngle() {
    uint32_t now = millis();
    if (extSeen) {
        float g[3]; extSnapshot(g, nullptr);
        float a = extCalibrated ? vecPitch(g, extG0, extNAx) : NAN;
        // Sanity check after power-up: the bike is parked, so a calibrated angle beyond 30 deg means
        // the sensor was moved/remounted since it was calibrated -> calibration invalid until redone.
        static uint32_t firstMs = 0, badSince = 0;
        if (!firstMs) firstMs = now;
        if (extCalibrated && isfinite(a) && extTrustedPkt && now - firstMs < 15000) {
            if (fabsf(a) > 30.0f) { if (!badSince) badSince = now; } else badSince = 0;
            if (badSince && now - badSince > 1000) {
                extCalibrated = false; badSince = 0;
                extMovedPending = true;
                a = NAN;
            }
        }
        if (isfinite(a)) pitchAngle = a;
        if (extCalibrated && isfinite(a) && extTrustedPkt && now - extLastMs < FRAME_STALE_MS) imuBeatMs = now;
    } else {
        pitchAngle = intPitch;
        imuBeatMs = intBeatMs;
    }
}
float relPitchNow() { return extSeen ? pitchAngle : pitchSign * (pitchAngle - pitchOffset); }
// ---- frame link readout (setup screen + USB serial): what is actually arriving on GPIO41 ----
static uint32_t fBytesPS = 0, fPktsPS = 0, fBadPS = 0;
static void frameLinkTick() {                             // called from loop(): per-second rates
    static uint32_t t0 = 0, b0 = 0, p0 = 0, e0 = 0;
    uint32_t now = millis();
    if (extMovedPending) {
        extMovedPending = false;
        eventLog("FRAME SENSOR: angle >30 deg while parked at power-up -> sensor moved since calibration; calibration INVALID");
        toastMessage = "SENSOR MOVED? RECALIBRATE"; showSaveToast = true; toastTimer = now;
    }
    if (now - t0 < 1000) return;
    uint32_t b = extBytes, pk = extPkts, e = extBadSum + extJumps;
    fBytesPS = b - b0; fPktsPS = pk - p0; fBadPS = e - e0;
    b0 = b; p0 = pk; e0 = e; t0 = now;
    Serial.printf("[frame] pin41: %u bytes/s, %u good packets/s, %u bad/s, sensor pitch %+.1f roll %+.1f, %s\n",
                  (unsigned)fBytesPS, (unsigned)fPktsPS, (unsigned)fBadPS, (float)extRawP, (float)extRawR,
                  extSeen ? (extTrustedPkt ? "trusted" : "NOT trusted") : "no frame sensor yet");
}
// Text + colour for the setup screen strip: state of the angle source and of the pin-41 link
int frameLinkText(char* buf, int n) {                    // returns 0 ok (green), 1 warn (yellow), 2 bad (red)
    if (!extSeen) {
        if (fBytesPS == 0) { snprintf(buf, n, "ANGLE: DASH SENSOR  |  PIN 41: NO DATA"); return pitchCalibrated ? 1 : 1; }
        snprintf(buf, n, "PIN 41: %u BYTES/S BUT UNREADABLE (CHECK PS0)", (unsigned)fBytesPS); return 2;
    }
    if (millis() - extLastMs > 1000) { snprintf(buf, n, "FRAME SENSOR: NO SIGNAL  |  %u BYTES/S", (unsigned)fBytesPS); return 2; }
    char bad[16] = "";
    if (fBadPS) snprintf(bad, sizeof(bad), " BAD %u", (unsigned)fBadPS);
    if (!extCalibrated) { snprintf(buf, n, "FRAME: NOT CALIBRATED | %u/S%s | P%+.0f R%+.0f", (unsigned)fPktsPS, bad, (float)extRawP, (float)extRawR); return 1; }
    snprintf(buf, n, "FRAME: READY | %u/S%s | P%+.0f R%+.0f", (unsigned)fPktsPS, bad, (float)extRawP, (float)extRawR);
    return (fPktsPS >= 80 && !fBadPS) ? 0 : 1;
}
// For the setup screen: 0 dash basic, 1 dash 3D, 2 frame not calibrated, 3 frame ready, 4 frame no signal
int angleSourceState() {
    if (!extSeen) return pitchCalibrated ? 1 : 0;
    if (millis() - extLastMs > 1000) return 4;
    return extCalibrated ? 3 : 2;
}
// Frame-sensor versions of CALIBRATE and ZERO (no IMU pause needed: packets keep flowing)
static const char* calibrateStepExt() {
    if (millis() - extLastMs > FRAME_STALE_MS) return "FRAME SENSOR NOT SENDING";
    float cur[3], v[3]; extSnapshot(cur, v); normalize(cur); normalize(v);
    if (acosf(constrain(dotProd(cur, v), -1.0f, 1.0f)) * 180.0f / PI > 1.5f) return "HOLD STILL, TAP AGAIN";
    if (calStep == 1) {
        for (int i = 0; i < 3; i++) calG0[i] = v[i];
        calStep = 2;
        return "LEVEL SET. LIFT FRONT, TAP";
    }
    if (calStep == 2) {
        float tilt = acosf(constrain(dotProd(calG0, v), -1.0f, 1.0f)) * 180.0f / PI;
        if (tilt < 10.0f) return "TILT MORE (10+ DEG), TAP";
        if (extCalibrated) {
            float t, ln; calLive(t, ln);
            if (fabsf(ln) > 4.0f) { static char m[40]; snprintf(m, sizeof(m), "LEANING %.0f DEG: STRAIGHTEN, TAP", fabsf(ln)); return m; }
        }
        float ax[3]; crossProd(calG0, v, ax); normalize(ax);
        for (int i = 0; i < 3; i++) { extNAx[i] = ax[i]; extG0[i] = calG0[i]; extG0cal[i] = calG0[i]; }
        extCalibrated = true; calStep = 0;
        eventLog("FRAME SENSOR: calibrated (lift %.1f deg)", tilt);
        calDoneAt = millis();
        if (!extCalSave()) return "CALIBRATION NOT SAVED! SEE LOG";
        return "FRAME CALIBRATION SAVED!";
    }
    return "ERROR";
}
// ---- frame-sensor calibration persistence: settings memory (NVS) + SD-card backup ----
// The save used to be unchecked: if NVS was full or refused, the calibration silently vanished at power-off.
struct ExtCalFile { uint32_t magic; float g0[3], nax[3], g0c[3]; uint32_t sum; };
#define EXTCAL_MAGIC 0x4C414346u      // "FCAL"
#define EXTCAL_PATH  "/frame_cal.bin"
static uint32_t extCalSum(const ExtCalFile& f) { const uint8_t* b = (const uint8_t*)&f; uint32_t s = 0; for (size_t i = 0; i < offsetof(ExtCalFile, sum); i++) s = s * 31 + b[i]; return s; }
static void logNvsStats(const char* tag) {
    nvs_stats_t st;
    if (nvs_get_stats(NULL, &st) == ESP_OK)
        eventLog("%s: settings memory %u of %u entries used, %u free", tag, (unsigned)st.used_entries, (unsigned)st.total_entries, (unsigned)st.free_entries);
}
static bool extCalSave() {
    prefs.begin("gov", false);
    size_t a = prefs.putBytes("xg0", extG0, sizeof(extG0));
    size_t b = prefs.putBytes("xnax", extNAx, sizeof(extNAx));
    size_t c = prefs.putBytes("xg0c", extG0cal, sizeof(extG0cal));
    size_t d = prefs.putBool("xcal", true);
    prefs.end();
    bool nvsOk = a == sizeof(extG0) && b == sizeof(extNAx) && c == sizeof(extG0cal) && d == 1;
    // read it straight back: trust nothing that wasn't verified
    if (nvsOk) {
        float t0[3], t1[3];
        prefs.begin("gov", true);
        nvsOk = prefs.getBool("xcal", false) && prefs.getBytes("xg0", t0, sizeof(t0)) == sizeof(t0) && prefs.getBytes("xnax", t1, sizeof(t1)) == sizeof(t1)
                && !memcmp(t0, extG0, sizeof(t0)) && !memcmp(t1, extNAx, sizeof(t1));
        prefs.end();
    }
    bool sdOk = false;
    LogStatus ls; logGetStatus(ls);
    if (ls.sdOk) {
        ExtCalFile f; f.magic = EXTCAL_MAGIC;
        memcpy(f.g0, extG0, sizeof(f.g0)); memcpy(f.nax, extNAx, sizeof(f.nax)); memcpy(f.g0c, extG0cal, sizeof(f.g0c));
        f.sum = extCalSum(f);
        File fl = SD_MMC.open(EXTCAL_PATH, FILE_WRITE);
        if (fl) { sdOk = fl.write((const uint8_t*)&f, sizeof(f)) == sizeof(f); fl.close(); }
    }
    eventLog("FRAME SENSOR: calibration saved -> settings memory %s, SD backup %s", nvsOk ? "OK" : "FAILED", sdOk ? "OK" : "FAILED");
    if (!nvsOk) logNvsStats("FRAME SENSOR");
    return nvsOk || sdOk;
}
static bool extCalLoadSd() {
    LogStatus ls; logGetStatus(ls);
    if (!ls.sdOk) return false;
    File fl = SD_MMC.open(EXTCAL_PATH, FILE_READ);
    if (!fl) return false;
    ExtCalFile f; bool ok = fl.read((uint8_t*)&f, sizeof(f)) == sizeof(f); fl.close();
    if (!ok || f.magic != EXTCAL_MAGIC || f.sum != extCalSum(f)) return false;
    memcpy(extG0, f.g0, sizeof(extG0)); memcpy(extNAx, f.nax, sizeof(extNAx)); memcpy(extG0cal, f.g0c, sizeof(extG0cal));
    return true;
}
static const char* zeroExt() {
    const char* msg = "ZEROED";
    float cur[3], v[3]; extSnapshot(cur, v); normalize(cur); normalize(v);
    float tiltFromCal = acosf(constrain(dotProd(v, extG0cal), -1.0f, 1.0f)) * 180.0f / PI;
    if (millis() - extLastMs > FRAME_STALE_MS) msg = "FRAME SENSOR NOT SENDING";
    else if (!extCalibrated) msg = "CALIBRATE FRAME SENSOR FIRST";
    else if (acosf(constrain(dotProd(cur, v), -1.0f, 1.0f)) * 180.0f / PI > 1.0f) msg = "HOLD STILL - NOT ZEROED";
    else if (tiltFromCal > 10.0f) { static char m[40]; snprintf(m, sizeof(m), "NOT LEVEL (%.0f DEG) - NOT ZEROED", tiltFromCal); msg = m; }
    else {
        for (int i = 0; i < 3; i++) extG0[i] = v[i];
        extCalSave();
    }
    eventLog("ZERO (frame sensor): %s (%.1f deg from calibrated level)", msg, tiltFromCal);
    return msg;
}

static volatile bool imuPausedAck = false;
static void imuTask(void*) {
    TickType_t last = xTaskGetTickCount();
    uint32_t lastUs = 0;
    for (;;) {
        if (imuPause) { imuPausedAck = true; lastUs = 0; frameRxPoll(); publishAngle(); vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS)); continue; }
        imuPausedAck = false;
        if (imuReady && qmi.getAccelerometer(acc.x, acc.y, acc.z)) {
            uint32_t now = micros();
            float dt = lastUs ? (now - lastUs) * 1e-6f : 0.0f;
            lastUs = now;
            float ap = calculateInstantPitch();
            if (isfinite(ap)) {
                bool resync = imuResync || !isfinite(intPitch);
                if (resync) { imuResync = false; intPitch = ap; }
                bool ok = fusePitch(ap, dt);
                if (resync && ok) angleTrusted = true;    // boot / ZERO / CALIBRATE: bike is known still
                if (!isfinite(intPitch)) { intPitch = ap; angleTrusted = false; }
                // The governor only sees a "fresh" angle while BOTH sensors work and the angle is trusted
                if (ok && angleTrusted) intBeatMs = millis();
            }
        }
        frameRxPoll();                                    // frame sensor packets (GPIO41)
        publishAngle();                                   // choose the governor's angle source
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}
static void imuPauseWait() {                              // explicit handshake instead of a blind delay
    angleTrusted = false;                                 // rotation during the pause is unknown: only a still resync restores trust
    imuPause = true;
    uint32_t t0 = millis();
    while (!imuPausedAck && millis() - t0 < 100) delay(1);
}
void resetGyroLearning() { gyroSignFix = 1.0f; }       // new calibration: back to the physics sign
static void imuServiceLoop() {                            // called from loop(): UI + log work
    if (gyroFlippedPending) {
        gyroFlippedPending = false;
        toastMessage = "GYRO DIRECTION CORRECTED"; showSaveToast = true; toastTimer = millis();
        eventLog("IMU: gyro disagreed with accelerometer 25 times -> direction flipped (fix %+d)", (int)gyroSignFix);
    }
}

bool          cutDirty   = false;
unsigned long cutDirtyAt = 0;

void savePitchCut() {
    prefs.begin("gov", false);
    prefs.putFloat("cut_ang", targetPitchCut);
    prefs.putBool("enabled", wheelieGovEnabled);
    prefs.putUChar("mode", govMode);
    prefs.putFloat("hold_deg", holdTargetDeg);
    prefs.end();
}

// ---------------- DAC safety ----------------
// MCP4725 powers up at the value stored in its EEPROM. Factory default is MID-SCALE
// (2.5 V at 5 V supply) = roughly half throttle. Drive it to idle immediately, and
// store idle in its EEPROM (once) so even the moment before the ESP32 boots is safe.
// Controller's throttle start voltage ("th_start"): read from the controller when the comm cable
// is connected, else the value set on the dash, else a LOW safe guess (0.90 V). The guess is low on
// purpose: idle sits 0.3 V under it, so a controller with a low start never sees idle as throttle.
static float thStartVolts() {
    float v;
    if (FDI_TH_START >= 0 && fdCtrlValue(FDI_TH_START, v) && v > 0.3f) return v;   // live from controller
    float dash = fdVal(FDI_TH_START, 1.15f);
    if (fabsf(dash - 1.15f) > 0.01f) return dash;                                  // rider set it on the dash
    return 0.90f;                                                                   // unknown: safe low guess
}
// Controller's throttle END voltage ("th_end" = FarDriver "Throttle High"): live from the controller,
// else the dash setting, else 3.85 V. The FarDriver flags "2 Throttle Error" (and ignores the throttle
// until it returns to zero) when the signal goes well past Throttle High, so the DAC never exceeds it.
static float thEndVolts() {
    float v; uint8_t src;
    if (fdCfg.throttleSeen && fdCfg.thHighV > 1.5f) { v = fdCfg.thHighV; src = 1; }               // controller's throttle packet (0x06)
    else if (FDI_TH_END >= 0 && fdCtrlValue(FDI_TH_END, v) && v > 1.5f) src = 2;                   // controller parameter memory
    else { v = fdVal(FDI_TH_END, 3.85f); src = 3; }                                               // dash setting / default
    static uint8_t lastSrc = 0; static float lastV = 0;
    if (src != lastSrc || fabsf(v - lastV) > 0.04f) {                                               // log once per change
        static const char* const name[] = { "", "controller (live)", "controller memory", "dash default (controller value not received)" };
        eventLog("THROTTLE: Throttle High %.2f V from %s -> dash full twist %.2f V", v, name[src], v - 0.05f);
        lastSrc = src; lastV = v;
    }
    return v;
}
static float dacIdleVolts() {
    return constrain(thStartVolts() - 0.2f, 0.55f, 0.9f);  // 0.8 V start -> 0.60 V idle (known-good)
}
bool dacOk = false;                         // also shown on the wheelie page
static uint8_t  dacSdaPin = DAC_I2C_SDA, dacSclPin = DAC_I2C_SCL;   // as found by dacSafeInit
static uint32_t dacBusHz  = DAC_I2C_HZ;
#define DAC_FRESH_MS 80
static volatile uint16_t dacTargetCode = 0;
static volatile uint32_t dacLastOkMs = 0;
static volatile uint32_t dacRecoveries = 0;
static bool dacWrite(uint16_t code, bool alsoEeprom) {
    DacWire.beginTransmission(MCP4725_I2C_ADDR);
    DacWire.write(alsoEeprom ? 0x60 : 0x40);              // write DAC (+EEPROM)
    DacWire.write(code >> 4);
    DacWire.write((code & 15) << 4);
    return DacWire.endTransmission() == 0;
}
static void dacSafeInit() {
    uint16_t idle = (uint16_t)constrain((int)(dacIdleVolts() / DAC_SUPPLY_V * 4095.0f), 0, 4095);
    // Find the DAC: many MCP4725 boards answer at 0x62 (A1 parts, Adafruit) instead of 0x60.
    bool found = false;
    for (uint8_t a = 0x60; a <= 0x67 && !found; a++) {
        DacWire.beginTransmission(a);
        if (DacWire.endTransmission() == 0) { dacAddr = a; found = true; }
    }
    if (!found) {
        // Slow-bus retry: a long cable through a level shifter can round the edges too much for 100 kHz.
        DacWire.end();
        DacWire.begin(DAC_I2C_SDA, DAC_I2C_SCL, 10000);
        DacWire.setTimeOut(50);
        for (uint8_t a = 0x60; a <= 0x67 && !found; a++) {
            DacWire.beginTransmission(a);
            if (DacWire.endTransmission() == 0) { dacAddr = a; found = true; }
        }
        if (found) dacBusHz = 10000;
        if (found) Serial.printf("[dac] FOUND at 0x%02X ONLY AT 10 kHz: the bus is too slow-edged for 100 kHz (cable/pull-ups). Running at 10 kHz.\n", dacAddr);
    }
    if (!found) {
        // Wiring check: try again with SDA and SCL swapped (a crossed pair is the most common slip).
        DacWire.end();
        DacWire.begin(DAC_I2C_SCL, DAC_I2C_SDA, DAC_I2C_HZ);
        DacWire.setTimeOut(20);
        for (uint8_t a = 0x60; a <= 0x67 && !found; a++) {
            DacWire.beginTransmission(a);
            if (DacWire.endTransmission() == 0) { dacAddr = a; found = true; }
        }
        if (found) {
            dacSdaPin = DAC_I2C_SCL; dacSclPin = DAC_I2C_SDA;
            Serial.printf("[dac] FOUND at 0x%02X ONLY WITH SDA/SCL SWAPPED: the SDA and SCL wires are crossed somewhere."
                          " Running swapped for now; fix the wiring.\n", dacAddr);
        } else {
            DacWire.end();
            DacWire.begin(DAC_I2C_SDA, DAC_I2C_SCL, DAC_I2C_HZ);
            DacWire.setTimeOut(20);
        }
    }
    if (!found) {
        Serial.printf("[dac] lines idle: SDA(IO%d)=%d SCL(IO%d)=%d (1 = high, 0 = held low)\n",
                      DAC_I2C_SDA, digitalRead(DAC_I2C_SDA), DAC_I2C_SCL, digitalRead(DAC_I2C_SCL));
        Serial.print("[dac] no MCP4725 at 0x60-0x67. Devices on the module bus:");
        int n = 0;
        for (uint8_t a = 0x08; a < 0x78; a++) {
            DacWire.beginTransmission(a);
            if (DacWire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
        }
        Serial.println(n ? "" : " none (check SDA/SCL wiring, 5 V at the DAC, shifter 3.3 V)");
        // WIRE TEST (12 s, only when no DAC answers): pull SDA, then SCL, low in turn so the
        // path through the cable and level shifter can be checked with a meter at the DAC pins.
        Serial.println("[wire test] 12 s: measure the DAC's SDA and SCL pins to GND (should flip ~5 V <-> ~0 V in turn)");
        DacWire.end();
        pinMode(DAC_I2C_SDA, OUTPUT_OPEN_DRAIN); pinMode(DAC_I2C_SCL, OUTPUT_OPEN_DRAIN);
        for (int c = 0; c < 4; c++) {
            digitalWrite(DAC_I2C_SCL, HIGH); digitalWrite(DAC_I2C_SDA, LOW);
            Serial.println("[wire test] SDA LOW  / SCL high"); delay(1500);
            digitalWrite(DAC_I2C_SDA, HIGH); digitalWrite(DAC_I2C_SCL, LOW);
            Serial.println("[wire test] SDA high / SCL LOW"); delay(1500);
        }
        digitalWrite(DAC_I2C_SDA, HIGH); digitalWrite(DAC_I2C_SCL, HIGH);
        Serial.println("[wire test] done");
        DacWire.begin(DAC_I2C_SDA, DAC_I2C_SCL, DAC_I2C_HZ);
        DacWire.setTimeOut(20);
        Serial.println("[dac] relay stays off (stock throttle)");
        dacOk = false; return;
    }
    Serial.printf("[dac] MCP4725 found at 0x%02X -> relay on\n", dacAddr);
    dacTargetCode = idle;
    dacOk = dacWrite(idle, false);
    if (!dacOk) { Serial.println("[dac] MCP4725 answered but the write failed -> relay stays off"); return; }
    // Read back status + DAC reg + EEPROM (5 bytes)
    if (DacWire.requestFrom((uint8_t)MCP4725_I2C_ADDR, (uint8_t)5) == 5) {
        uint8_t b[5]; for (int i = 0; i < 5; i++) b[i] = DacWire.read();
        uint16_t ee = ((uint16_t)(b[3] & 0x0F) << 8) | b[4];
        if (abs((int)ee - (int)idle) > 8) {               // only write EEPROM when it differs
            dacWrite(idle, true);
            uint32_t t0 = millis();
            while (millis() - t0 < 60) {                  // EEPROM write takes up to ~50 ms
                if (DacWire.requestFrom((uint8_t)MCP4725_I2C_ADDR, (uint8_t)1) == 1 && (DacWire.read() & 0x80)) break;
                delay(5);
            }
            Serial.printf("[dac] power-on value stored: %.2f V (was code %u)\n", dacIdleVolts(), ee);
        }
    }
}

// ---------------- Throttle safety guard ----------------
// Independent task on the other core. If the main loop stops refreshing the throttle for
// THROTTLE_GUARD_MS (freeze, hang, long stall), it drops the relay at once -> NC -> the stock
// throttle goes straight to the controller, so a frozen DAC can never hold a throttle value.
// The task watchdog then reboots the dash (relay stays off through the reboot).
#include <esp_task_wdt.h>
#define THROTTLE_GUARD_MS   100      // throttle task runs every 10 ms: 100 ms silent = something is wrong -> idle
#define LOOP_WDT_TIMEOUT_MS 4000
static void dacTask(void*);
static void bbInit();
#define STAND_FRONT_UP_DEG  5.0f     // test ends if the front comes up more than this
#define GND_FRONT_UP_DEG    8.0f     // GROUND test: bike + rider squat 2-3 deg under power, and a slight slope adds more
                                     // (ride 44: three 19 mph runs ended at 5 deg with the front still down)
#define STAND_MAX_MS        600000UL // test ends after 10 minutes (8 runs incl. 4 dip runs fit)
#define STAND_HANDS_OFF     0.10f    // test power only while the grip is RELEASED (below 10%); twisting it ends the test
#define GRIP_MIN_VALID_V    0.30f    // grip readings below this are ADC glitches (hall rests ~0.76 V): ignored by the stand-test grip check
#define STAND_HARD_MS       30000UL  // throttle-task backstop: absolute max continuous test power
#define STAND_BEAT_MS       800UL    // ...and power only while the test sequencer is alive (beats every loop)
extern volatile uint8_t standTestPct; extern volatile uint32_t standTestStartMs; extern volatile bool standTestOffMsg;
extern volatile bool standCut; extern volatile bool standGroundRun; extern volatile float standGripPos; extern volatile float standDrivePct; extern volatile uint32_t standBeatMs;
volatile bool relayOn = false;                // last state written to the relay (true = controller gets the DAC)
static inline void relaySet(bool on) { digitalWrite(RELAY_EN_PIN, on ? HIGH : LOW); relayOn = on; }
static volatile uint32_t throttleBeatMs = 0;
void logHeap(const char* tag);
static volatile bool memoryGuardRequest = false;
void memoryGuardCheck();
static void toast(const char* m);
// Breadcrumb: which part of loop() was running when the watchdog fired. Lives in RTC memory,
// which survives a watchdog reset, so the next boot can say where the freeze happened.
RTC_NOINIT_ATTR static uint32_t crumbMagic, crumbStage, crumbCount, crumbGuard;
#define CRUMB(n) (crumbStage = (n))
static const char* const CRUMB_NAMES[] = { "?", "TOUCH", "IMU", "THROTTLE/DAC", "CONTROLLER COMM", "PHONE/BT",
                                           "CLOCK", "SD LOG", "SCREEN UPDATE", "LVGL DRAW", "PROFILE SAVE", "RIDE CALC" };
static const char* crumbName() { return CRUMB_NAMES[crumbStage < sizeof(CRUMB_NAMES) / sizeof(CRUMB_NAMES[0]) ? crumbStage : 0]; }
static volatile bool guardTripped = false;
static uint32_t guardSince = 0;
static const char* crumbName();
static void throttleGuardTask(void*) {
    uint32_t guardStart = millis();
    bool neverLogged = false;
    for (;;) {
        uint32_t beat = throttleBeatMs;
        if (!beat && millis() - guardStart > 3000) {        // throttle task never ran even once (old blind spot)
            // No governor = the bike must NOT go (same idea as ANGLE FAULT). Hold the controller at idle
            // through the DAC; only if the DAC itself is dead is the relay left on the stock throttle.
            govOffline = true;
            dacIdleCodeCache = (uint16_t)constrain((int)(dacIdleVolts() / DAC_SUPPLY_V * 4095.0f), 0, 4095);
            dacTargetCode = dacIdleCodeCache;
            guardLatch = true;
            uint32_t dk = dacLastOkMs;
            bool dacAlive = dacOk && dk && millis() - dk < DAC_FRESH_MS;
            relaySet(dacAlive);
            if (!neverLogged) {
                neverLogged = true;
                eventLog("SAFETY: THROTTLE TASK NEVER RAN -> GOVERNOR OFFLINE, %s", dacAlive ? "throttle HELD AT IDLE (restart the dash)" : "DAC dead too: stock throttle, NO wheelie protection");
            }
        }
        if (beat && govOffline && neverLogged) { govOffline = false; neverLogged = false; eventLog("SAFETY: throttle task running again -> governor back online"); }
        uint32_t dok = dacLastOkMs;
        if (dok && millis() - dok > DAC_FRESH_MS) {                                   // DAC writes stale
            if (relayOn) { static uint32_t lastLog = 0; static uint16_t drops = 0; drops++;
                if (millis() - lastLog > 2000) { lastLog = millis(); eventLog("SAFETY: DAC writes stale %lu ms -> relay OFF (controller gets the raw grip), %u drop(s)", (unsigned long)(millis() - dok), drops); } }
            relaySet(false);
        }
        if (beat && millis() - beat > THROTTLE_GUARD_MS) {
            // Loop stalled: cut the throttle to idle through the DAC (still running in its own task).
            // NOT relay-off: the stock path would hand the rider's raw throttle straight to the
            // controller, e.g. full power in the middle of a governed wheelie.
            dacTargetCode = dacIdleCodeCache;
            guardLatch = true;
            if (!guardTripped) { guardTripped = true; guardSince = beat; crumbGuard = 1; eventLog("GUARD: main loop stalled (in %s) -> throttle cut to idle", crumbName()); }
        } else if (guardTripped && beat && millis() - beat < 50) {
            guardTripped = false; crumbGuard = 0; eventLog("GUARD: main loop running again after %u ms", (unsigned)(beat - guardSince));
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
// Throttle + governor task: fixed 10 ms period on core 1 at a priority above loop(), so LVGL drawing
// (which runs inside loop) is pre-empted instead of delaying the governor.
float relPitchNow();
void readThrottleAndDriveDAC(float relativePitch);
static void throttleTask(void*) {
    TickType_t last = xTaskGetTickCount();
    uint32_t prev = 0, worst = 0, lastRep = millis(), lateLogged = 0, runs = 0;
    for (;;) {
        uint32_t now = millis();
        if (prev) {                                   // proof it keeps time: log any late run + worst gap per minute
            uint32_t gap = now - prev;
            if (gap > worst) worst = gap;
            if (gap > 30 && now - lateLogged > 2000) { lateLogged = now; eventLog("THROTTLE TASK: late by %u ms (should run every 10 ms)", (unsigned)gap); }
        }
        prev = now; runs++;
        readThrottleAndDriveDAC(relPitchNow());
        if (now - lastRep >= 60000) {
            eventLog("THROTTLE TASK: %u runs in last 60 s, worst gap %u ms (target 10 ms)", (unsigned)runs, (unsigned)worst);
            logHeap("MEMORY");
            memoryGuardRequest = true;                    // loop() runs the check (it may shut Bluetooth down)
            lastRep = now; worst = 0; runs = 0;
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
}
extern bool loopTaskWDTEnabled;                           // Arduino core: feeds the TWDT every loop()
bool govOffline = false;
volatile uint8_t standTestPct = 0;          // non-zero ONLY while a timed STAND/GROUND run is active (never a free-running mode)
// Test presets: power % (controller throttle = TORQUE request) and the rpm at which the spin is cut.
// A wheel in the air has no load, so ANY torque spins it up to top speed: the rpm cut keeps every
// run the same and stops it from running away (25% reached ~6800 rpm / 96 mph indicated on the stand).
// Test presets are now SPEEDS: the dash raises the throttle until the wheel reaches the target rpm,
// HOLDS it there until it is steady, then cuts. pct is only the ceiling the loop may use.
struct StandPreset { uint8_t pct; uint16_t standRpm; uint8_t gndMph; };
static const StandPreset STAND_PRESETS[] = { { 20, 2000, 7 }, { 20, 3000, 9 }, { 25, 4000, 11 } };
// GROUND: targets are REAL mph, turned into motor rpm with the controller's own wheel settings (fdMphPerRpm).
// (The old fixed 700/1000/1400 rpm used 0.0139 mph/rpm from a wrong tire/ratio in the controller: real
// 2.50-10 tire + 65/9 sprockets is ~0.0062, so "10/14/19 mph" were really ~4/6/9 mph.)
#define GND_MIN_TARGET_RPM  300
#define GND_MAX_TARGET_RPM  3000  // a target outside 300..3000 rpm means the wheel settings are implausible: no ground test
#define GND_MAX_PCT      35
#define GND_RAMP_SLOW    2.5f     // %/s once rolling (the air-test 0.5 %/s would take far too long with weight)   // higher speeds: more readings, stronger regen, smaller % overshoot
static uint8_t standPresetIdx = 1;          // picked with the PWR button (no power by itself); default 3000 rpm
#define standSelPct (STAND_PRESETS[standPresetIdx].pct)
volatile uint32_t standTestStartMs = 0;
volatile bool standGroundRun = false;      // the armed run is a GROUND test (rider on): front-lift limit GND_FRONT_UP_DEG
volatile bool standCut = true;             // true = output idle. ONLY the sequencer clears it, and only for the 3 s SPIN
volatile uint32_t standBeatMs = 0;         // sequencer heartbeat: test power stops if loop() stalls
volatile float standDrivePct = 0;          // test throttle %, set by the rpm-hold loop (0..standTestPct cap)
volatile float standGripPos = 0;           // grip position 0..1, published for the AUTO TEST sequencer
volatile bool standTestOffMsg = false;      // the test switched itself off -> toast          // the dash cannot run its throttle control: rider has stock throttle, NO governor
// ---- low-memory cutoff: the governor matters more than Bluetooth ----
#define MEM_MIN_FREE   16384      // internal RAM that must stay free while Bluetooth runs
#define MEM_MIN_BLOCK  6144       // biggest single free block
bool bleLockedOut = false;        // Bluetooth shut off for this power-up because memory ran low
void memoryGuardCheck() {
    if (bleLockedOut) return;
    size_t fr = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t bl = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (fr >= MEM_MIN_FREE && bl >= MEM_MIN_BLOCK) return;
    if (!NimBLEDevice::isInitialized()) return;           // nothing to free
    bleLockedOut = true;
    eventLog("MEMORY LOW (free %u, block %u) -> Bluetooth SHUT OFF until restart to protect the governor", (unsigned)fr, (unsigned)bl);
    fdBleBlock();
    for (uint32_t t0 = millis(); fdBleState() != FDB_OFF && millis() - t0 < 2500; ) delay(10);
    phoneSetEnabled(false);
    if (NimBLEDevice::isInitialized()) NimBLEDevice::deinit(true);
    logHeap("MEMORY: after Bluetooth off");
    toast("LOW MEMORY - BLUETOOTH OFF TO PROTECT THE GOVERNOR");
}
void logHeap(const char* tag) {
    eventLog("%s: free memory %u (lowest %u, biggest block %u)", tag,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}
// A safety task that fails to start (out of memory) used to fail SILENTLY. Now: retry, then refuse to
// pretend — the dash is marked offline (red banner, relay to stock throttle) and it is logged.
static bool startTask(TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio, BaseType_t core) {
    for (int t = 0; t < 5; t++) {
        if (xTaskCreatePinnedToCore(fn, name, stack, nullptr, prio, nullptr, core) == pdPASS) return true;
        delay(50);
    }
    govOffline = true;
    eventLog("SAFETY: task '%s' COULD NOT START (out of memory?) -> GOVERNOR OFFLINE, stock throttle, no wheelie protection", name);
    logHeap("SAFETY: memory");
    return false;
}
static void startSafetyWatchdogs() {
    startTask(throttleGuardTask, "thr_guard", 4096, 10, 0);   // 4 KB: eventLog lines are now 256 bytes on the caller stack
    esp_task_wdt_config_t cfg = { .timeout_ms = LOOP_WDT_TIMEOUT_MS, .idle_core_mask = 0, .trigger_panic = true };
    if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
    esp_task_wdt_add(nullptr);                            // this task (loopTask)
    loopTaskWDTEnabled = true;
    bbInit();                                             // runtime DAC link: bit-banged, can't hang
    startTask(dacTask, "dac", 4096, 9, 0);
    startTask(throttleTask, "throttle", 6144, 6, 1);       // pre-empts loop()/LVGL
    Serial.printf("[boot] safety: throttle guard %d ms, loop watchdog %d ms\n", THROTTLE_GUARD_MS, LOOP_WDT_TIMEOUT_MS);
}

// ---------------- DAC task (noise-proof) ----------------
// Writes the latest throttle code to the MCP4725 every 5 ms. On repeated failures it
// un-sticks the bus (9 clock pulses + STOP frees a DAC caught mid-byte by a noise spike)
// and restarts I2C. The guard task drops the relay if this task stops getting writes through.
// Runtime DAC link = bit-banged I2C on the same two pins. The ESP-IDF I2C driver can hang for
// good when motor noise corrupts a transfer (that was the "FREEZE" watchdog resets); every wait
// here is bounded, so a noise burst can only ever cost a failed write, never a hang.
// Every write is read back from the DAC and compared, so a noise-flipped bit can't sit in the
// DAC as a wrong throttle value: mismatch -> rewrite, repeated -> relay to stock throttle.
#include <driver/gpio.h>
static uint32_t bbHalf = 5;                               // half clock period, us (~80 kHz)
static inline void bbSda(int v) { gpio_set_level((gpio_num_t)dacSdaPin, v); }
static inline void bbScl(int v) { gpio_set_level((gpio_num_t)dacSclPin, v); }
static inline int  bbSdaIn()    { return gpio_get_level((gpio_num_t)dacSdaPin); }
static inline int  bbSclIn()    { return gpio_get_level((gpio_num_t)dacSclPin); }
static void bbInit() {
    DacWire.end();
    gpio_config_t c = {};
    c.pin_bit_mask = (1ULL << dacSdaPin) | (1ULL << dacSclPin);
    c.mode = GPIO_MODE_INPUT_OUTPUT_OD;                   // open drain, readable (pull-ups on the module)
    c.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&c);
    bbSda(1); bbScl(1);
    bbHalf = dacBusHz >= 100000 ? 5 : (500000 / dacBusHz);
}
static bool bbSclHigh() {                                 // release SCL, allow clock stretch up to 1 ms
    bbScl(1);
    uint32_t t = micros();
    while (!bbSclIn()) if (micros() - t > 1000) return false;
    return true;
}
static bool bbStart() {
    bbSda(1);
    if (!bbSclHigh()) return false;
    delayMicroseconds(bbHalf);
    if (!bbSdaIn()) return false;                         // something holds SDA low: bus stuck
    bbSda(0); delayMicroseconds(bbHalf);
    bbScl(0); delayMicroseconds(bbHalf);
    return true;
}
static void bbStop() {
    bbSda(0); delayMicroseconds(bbHalf);
    bbSclHigh(); delayMicroseconds(bbHalf);
    bbSda(1); delayMicroseconds(bbHalf);
}
static bool bbWrite(uint8_t b) {                          // true = ACK
    for (int i = 7; i >= 0; i--) {
        bbSda((b >> i) & 1); delayMicroseconds(bbHalf);
        if (!bbSclHigh()) return false;
        delayMicroseconds(bbHalf);
        bbScl(0);
    }
    bbSda(1); delayMicroseconds(bbHalf);
    if (!bbSclHigh()) return false;
    delayMicroseconds(bbHalf / 2 + 1);
    bool ack = !bbSdaIn();
    delayMicroseconds(bbHalf / 2 + 1);
    bbScl(0);
    return ack;
}
static bool bbRead(uint8_t& b, bool ack) {
    b = 0; bbSda(1);
    for (int i = 0; i < 8; i++) {
        delayMicroseconds(bbHalf);
        if (!bbSclHigh()) return false;
        delayMicroseconds(bbHalf / 2 + 1);
        b = (b << 1) | (bbSdaIn() ? 1 : 0);
        delayMicroseconds(bbHalf / 2 + 1);
        bbScl(0);
    }
    bbSda(ack ? 0 : 1); delayMicroseconds(bbHalf);
    bool ok = bbSclHigh(); delayMicroseconds(bbHalf);
    bbScl(0); bbSda(1);
    return ok;
}
static void dacBusRecover() {                             // 9 clocks free a DAC stuck mid-byte, then STOP
    bbSda(1);
    for (int i = 0; i < 9; i++) { bbScl(0); delayMicroseconds(bbHalf); bbScl(1); delayMicroseconds(bbHalf); }
    bbStop();
    dacRecoveries++;
}
// 0 = written and verified, 1 = bus error / no ACK, 2 = read-back did not match
static int dacWriteVerified(uint16_t code) {
    code &= 0x0FFF;
    bool ok = bbStart() && bbWrite(dacAddr << 1) && bbWrite(0x40) && bbWrite(code >> 4) && bbWrite((code & 15) << 4);
    bbStop();
    if (!ok) return 1;
    uint8_t st, hi, lo;
    ok = bbStart() && bbWrite((dacAddr << 1) | 1) && bbRead(st, true) && bbRead(hi, true) && bbRead(lo, false);
    bbStop();
    if (!ok) return 1;
    uint16_t back = ((uint16_t)hi << 4) | (lo >> 4);
    return back == code ? 0 : 2;
}
static void dacTask(void*) {
    esp_task_wdt_add(nullptr);
    uint8_t fails = 0;
    uint32_t lastProbe = 0, lastLog = 0, logged = 0, staleAt = 0, lostAt = 0, mismatches = 0, loggedMis = 0;
    for (;;) {
        esp_task_wdt_reset();
        if (dacOk || millis() - lastProbe > 1000) {       // module unplugged: probe once a second
            lastProbe = millis();
            int r = dacWriteVerified(dacTargetCode);
            if (r == 0) {
                if (lostAt) { eventLog("DAC: back after %u ms -> relay allowed on", (unsigned)(millis() - lostAt)); lostAt = 0; }
                if (staleAt && millis() - staleAt > DAC_FRESH_MS) eventLog("DAC: writes failed for %u ms (relay dropped to stock meanwhile)", (unsigned)(millis() - staleAt));
                staleAt = 0;
                fails = 0; dacOk = true; dacLastOkMs = millis();
            } else {
                if (r == 2) mismatches++;
                if (dacOk) {
                    if (!staleAt) staleAt = dacLastOkMs ? dacLastOkMs : millis();
                    if (++fails >= 2) dacBusRecover();
                    if (fails >= 30) { dacOk = false; lostAt = millis(); eventLog("DAC: LOST (30 failed writes in a row) -> stock throttle"); }
                }
            }
        }
        if (millis() - lastLog > 1000 && (dacRecoveries != logged || mismatches != loggedMis)) {
            lastLog = millis();
            eventLog("DAC: noise hits since boot: %u bus resets, %u bad read-backs (all corrected)", (unsigned)dacRecoveries, (unsigned)mismatches);
            logged = dacRecoveries; loggedMis = mismatches;
        }
        vTaskDelay(pdMS_TO_TICKS(dacOk ? 8 : 20));
    }
}

// ---------------- Throttle Core Logic ----------------
// ============================================================================
// POP RECORDER: every wheelie pop at 100 Hz (angle, rise rate, rider request, dash output, rpm, amps),
// 1 s before the pop to the landing. Feeds the bike model (how far the front keeps rising after power
// comes off, how fast it falls, the balance point) that sizes the feather zone, look-ahead and regen.
// Throttle task -> PSRAM ring (cheap, never blocks). loop() detects pop start/end and hands a copy to
// the SD writer task: /spotter/pops/pop_NNNN.csv + one summary line in events.txt.
// ============================================================================
struct PopS { uint32_t ms; int16_t pitch10, rate10; uint16_t reqMv, outMv, rpm; int16_t phase10, line10; uint8_t brake, cut; };
#define POP_RING     1536                   // 15.4 s at 100 Hz
#define POP_PRE      100                    // 1 s before the pop
#define POP_START_DEG 5.0f
#define POP_END_DEG   2.0f
#define POP_MAX_MS    12000UL
static PopS* popRing = nullptr; static volatile uint32_t popW = 0;   // write count (index = popW % POP_RING)
static void popSample(float pitch, float rate, float req, float out) {
    if (!popRing) return;
    PopS& p = popRing[popW % POP_RING];
    p.ms = millis();
    p.pitch10 = isfinite(pitch) ? (int16_t)constrain(pitch * 10.0f, -32000.0f, 32000.0f) : -32768;
    p.rate10 = (int16_t)constrain(rate * 10.0f, -32000.0f, 32000.0f);
    p.reqMv = (uint16_t)(req * 1000.0f); p.outMv = (uint16_t)(out * 1000.0f);
    p.rpm = fd.motorRPM; p.phase10 = (int16_t)(fd.phaseAmps * 10.0f); p.line10 = (int16_t)(fd.lineAmps * 10.0f);
    p.brake = fdCfg.brake ? 1 : 0; p.cut = (out < req - 0.05f) ? 1 : 0;   // dash output below the rider's request = governor acting
    popW = popW + 1;
}
void readThrottleAndDriveDAC(float relativePitch) {
    // Factory-calibrated reading (raw/4095*3.3 is off by up to ~0.2 V on the S3)
    float readVoltage = analogReadMilliVolts(THROTTLE_IN_PIN) / 1000.0f;

    // Undo the divider: 10k/22k -> x1.4545
    float throttleVoltage = readVoltage * ((THROTTLE_DIV_TOP_OHMS + THROTTLE_DIV_BOT_OHMS) / THROTTLE_DIV_BOT_OHMS);

    // Re-map the hall range onto the controller's own throttle window (th_start..th_end),
    // capped at what the DAC can output (5 V DAC: stock controller throttle settings work).
    float thStart = thStartVolts();
    float thEnd   = fminf(thEndVolts() - 0.05f, DAC_MAX_OUT_V);   // stay just under Throttle High (no FarDriver throttle error)
    float pos = (throttleVoltage - (HALL_REST_V + HALL_DEADBAND_V)) / (HALL_FULL_V - HALL_REST_V - HALL_DEADBAND_V);
    pos = constrain(pos, 0.0f, 1.0f);
    float finalOutputVoltage = (pos <= 0.0f) ? dacIdleVolts() : thStart + pos * (thEnd - thStart);

    // ---- STAND / GROUND TEST power (timed runs only, see the AUTO TEST sequencer) ----
    // The dash drives the throttle by itself while the rider's grip stays RELEASED. Twisting the grip
    // ends the test (idle until released). Released grip means that even if the relay ever drops, the
    // controller gets the raw grip = idle. Brake lever (controller cut), STOP button, front lift,
    // BYPASS, leaving the screen, 3.2 s hard cap and the 4 min limit all end it too.
    if (standTestPct) {
        const char* why = nullptr;
        if (!isfinite(relativePitch) || relativePitch > (standGroundRun ? GND_FRONT_UP_DEG : STAND_FRONT_UP_DEG)) why = "front lifted";
        else if (millis() - standTestStartMs > STAND_MAX_MS) why = "10 min limit";
        else if (throttleBypass) why = "bypass";
        // Grip check = the SMALLEST of the last 3 valid readings (30 ms). Rides 36-38: single noisy ADC
        // samples while the motor ran ended the test as "rider twisted" with the grip at rest (and readings
        // of 0.00 V showed up too). One spike can no longer end it; a real twist still does within ~30 ms.
        static float gripPosH[3] = { 0, 0, 0 }, gripVH[3] = { 0, 0, 0 }; static uint8_t gripI = 0;
        if (throttleVoltage >= GRIP_MIN_VALID_V) { gripPosH[gripI] = pos; gripVH[gripI] = throttleVoltage; gripI = (gripI + 1) % 3; }
        float gripPos = fminf(gripPosH[0], fminf(gripPosH[1], gripPosH[2]));
        standGripPos = gripPos;                                  // the AUTO TEST sequencer checks the same filtered value
        if (why) { eventLog("STAND TEST: OFF (%s) - idle until the grip is released", why); standCut = true; standTestPct = 0; guardLatch = true; standTestOffMsg = true; finalOutputVoltage = dacIdleVolts(); }
        else {
            static uint32_t onSince = 0;
            if (!standCut && gripPos >= STAND_HANDS_OFF) {      // rider twisted the throttle during a run: test over, idle until released
                standCut = true; standTestPct = 0; guardLatch = true; standTestOffMsg = true;
                eventLog("STAND TEST: OFF (rider twisted the throttle: grip %.2f / %.2f / %.2f V) - idle until the grip is released",
                         gripVH[gripI], gripVH[(gripI + 1) % 3], gripVH[(gripI + 2) % 3]);
            }
            bool on = (!standCut && standTestPct && gripPos < STAND_HANDS_OFF);
            uint32_t tNow = millis();
            if (!on) onSince = 0;
            else if (!onSince) onSince = tNow;
            else if (tNow - onSince > STAND_HARD_MS || tNow - standBeatMs > STAND_BEAT_MS) {   // backstop: loop() stalled or far too long
                standCut = true; on = false; onSince = 0;
                eventLog("STAND TEST: BACKSTOP IN THROTTLE TASK (sequencer stalled or 30 s) -> power cut");
            }
            float drv = fminf(fmaxf(standDrivePct, 0.0f), (float)standTestPct);   // sequencer's rpm-hold output, never above the cap
            finalOutputVoltage = on ? thStart + (drv / 100.0f) * (thEnd - thStart) : dacIdleVolts();
        }
    }

    lastReqV = fminf(finalOutputVoltage, DAC_MAX_OUT_V);
    // ---- governor (v1.9): look-ahead trim + gradual return ----
    // Look-ahead: the front keeps rotating after power is cut, so the governor acts on where the angle
    // WILL be in GOV_LOOKAHEAD_S, using how fast it is rising. Rising fast -> trims earlier. A falling
    // front never relaxes the limit early (only positive rates count), so predicted >= actual always.
    // Gradual return: cutting is always instant; only giving throttle BACK after the governor limited it
    // is rate-limited (full range in GOV_RETURN_S) once the front has dropped below the trim zone, so a
    // dropping front never hands back full power at once. Inside the zone it can feather freely.
    {
        static float prevRel = NAN, rateF = 0.0f;
        static uint32_t prevMs = 0;
        static float govPrevOut = 0.0f;
        static bool govRecovering = false;
        uint32_t tnow = millis();
        float dtg = prevMs ? (tnow - prevMs) / 1000.0f : 0.0f;
        prevMs = tnow;
        if (isfinite(relativePitch) && isfinite(prevRel) && dtg > 0.0f && dtg < 0.1f) {
            float r = constrain((relativePitch - prevRel) / dtg, -400.0f, 400.0f);
            rateF += (dtg / (GOV_RATE_TAU_S + dtg)) * (r - rateF);
        } else if (dtg >= 0.1f || !isfinite(relativePitch)) rateF = 0.0f;
        prevRel = relativePitch;
        govRateDps = rateF;

        float request = finalOutputVoltage;
        static float holdI = HOLD_BASE;
        static bool holdLandRamp = false;
        if (wheelieGovEnabled && govMode == GOV_MODE_HOLD) {
            // ---------------- WHEELIE HOLD ----------------
            // Below (target - 9): rider has full, instant throttle to pop it up (only a hard cut at the cutoff).
            // Above it: a PID balances the front at holdTargetDeg - rising = ease off, sinking = power back NOW.
            // Rider's throttle is the ceiling; rolling off always hands control straight back.
            float rel = relativePitch, span = fmaxf(thEnd - thStart, 0.1f);
            float reqFrac = (request <= thStart) ? 0.0f : constrain((request - thStart) / span, 0.0f, 1.0f);
            float tgt = fminf(holdTargetDeg, targetPitchCut - 3.0f);
            float engage = fmaxf(tgt - HOLD_ENGAGE_BELOW, 3.0f);
            govPredicted = rel + fmaxf(0.0f, rateF) * HOLD_CUT_LEAD_S;
            if (!holdActive && rel >= engage && reqFrac >= HOLD_EXIT_REQ) { holdActive = true; holdI = HOLD_BASE; }
            if (holdActive && reqFrac < HOLD_EXIT_REQ) { holdActive = false; holdLandRamp = false; }   // rolled off: instant re-pop
            if (holdActive && rel < HOLD_EXIT_DEG) { holdActive = false; holdLandRamp = true; }       // landed with it held: soft return
            if (govPredicted >= targetPitchCut) {
                finalOutputVoltage = dacIdleVolts();                                   // hard cut, always
                holdI = fmaxf(HOLD_I_MIN, holdI - 0.5f * dtg);
            } else if (holdActive) {
                float err = tgt - rel;
                if (dtg > 0.0f && dtg < 0.1f) holdI = constrain(holdI + HOLD_KI * err * dtg, HOLD_I_MIN, HOLD_I_MAX);
                float u = constrain(holdI + HOLD_KP * err - HOLD_KD * rateF, 0.0f, 1.0f);
                float out = (u < 0.02f) ? dacIdleVolts() : thStart + u * span;
                finalOutputVoltage = fminf(out, request);                              // never more than the hand asks
            } else if (holdLandRamp) {                                                // just landed, throttle still open
                if (dtg > 0.0f && dtg < 0.1f) {
                    float maxUp = fmaxf(govPrevOut, thStart) + (span / GOV_RETURN_S) * dtg;
                    if (finalOutputVoltage > maxUp) finalOutputVoltage = maxUp;
                }
                if (finalOutputVoltage >= request - 0.02f || reqFrac < HOLD_EXIT_REQ) holdLandRamp = false;
            }
            govRecovering = false;
        } else if (wheelieGovEnabled) {
            holdActive = false; holdLandRamp = false;
            // Look-ahead only once the front is really up: on the ground, bumps/landings make short rate
            // spikes that must not trim power. Trim zone never starts below GOV_ZONE_FLOOR_DEG, so a low
            // cutoff can't eat into normal riding (cut 10 used to trim from 0 deg = always).
            // Lead = controller lag (power keeps coming for a moment after the cut) + coast-up distance,
            // which grows with the SQUARE of the rate: a hard snap carries far further than a slow lift.
            // look-ahead only for the part of the rise speed above feathering speed: a slow climb near the
            // top is judged on its real angle; a snap (fast rise) is still trimmed earlier
            float lead = (relativePitch > GOV_LEAD_MIN_DEG) ? fmaxf(0.0f, rateF - GOV_LEAD_FREE_DPS) * GOV_LOOKAHEAD_S : 0.0f;
            float predicted = relativePitch + lead;
            govPredicted = predicted;
            float zoneStart = fmaxf(targetPitchCut - GOV_TRIM_ZONE_DEG, fminf(GOV_ZONE_FLOOR_DEG, targetPitchCut - 1.0f));
            float zoneW = fmaxf(targetPitchCut - zoneStart, 1.0f);
            if (predicted >= targetPitchCut) {
                finalOutputVoltage = dacIdleVolts();   // full cut: below th_start = zero throttle
            } else if (predicted >= zoneStart) {
                float overRatio = (predicted - zoneStart) / zoneW;
                float maxAllowedVoltage = thEnd - (overRatio * (thEnd - thStart));
                if (finalOutputVoltage > maxAllowedVoltage) finalOutputVoltage = maxAllowedVoltage;
            }
            if (finalOutputVoltage < request - 0.02f) govRecovering = true;          // governor is holding it back
            // Inside the trim zone the governor must be free to add power back quickly (to catch a sinking
            // front and hold a steady wheelie). The gradual return applies only once the front has dropped
            // BELOW the zone with the throttle still held open, which is what caused the surge.
            // Soft return only once the front is back DOWN (landed, < 4 deg) with the throttle still open:
            // that's where the original surge happened. In the air (4 deg up to the zone) power comes back
            // instantly so a sinking front can be caught.
            bool belowZone = predicted < zoneStart && relativePitch < HOLD_EXIT_DEG;
            if (govRecovering && belowZone && dtg > 0.0f && dtg < 0.1f) {
                // start the ramp at th_start (where the motor begins to pull), not idle: no dead time
                float maxUp = fmaxf(govPrevOut, thStart) + ((thEnd - thStart) / GOV_RETURN_S) * dtg;
                if (finalOutputVoltage > maxUp) finalOutputVoltage = maxUp;          // give it back gradually
            }
            if (finalOutputVoltage >= request - 0.02f) govRecovering = false;       // caught up with the rider
        } else {
            govRecovering = false; holdActive = false; holdLandRamp = false;
            govPredicted = relativePitch;
        }
        // ---- 35 DEG CEILING (always on while the dash drives the throttle: GOV ON or OFF, not BYPASS) ----
        // A hard snap keeps rotating long after power is cut (ride_0005: 82 deg, ride_0007: 63 deg with the
        // throttle already closed), so the ceiling acts on angle + rate*0.6 s + rate^2/600. Replayed on every
        // logged pop: the five that went past 45 get cut at 9-19 deg; easy lifts are left alone. Fast pops
        // the rider happened to save also get cut early - the dash can't know you'll roll off in time.
        {
            static bool ceilCut = false;
            bool fresh = isfinite(relativePitch) && (millis() - imuBeatMs < IMU_STALE_MS);
            float crp = fmaxf(0.0f, rateF);
            float ceilPred = relativePitch + crp * CEIL_LEAD_S + crp * crp / (2.0f * CEIL_COAST_DECEL);
            float ceilAt = GOV_CEILING_DEG;
            if (fresh && relativePitch > CEIL_MIN_DEG && ceilPred >= ceilAt) {
                if (!ceilCut) eventLog("CEILING: %.0f deg rising %.0f deg/s -> headed past %.0f deg, throttle cut", relativePitch, rateF, ceilAt);
                ceilCut = true;
            } else if (ceilCut && (!fresh || rateF < 5.0f || relativePitch < CEIL_MIN_DEG)) ceilCut = false;   // held until the front stops rising (peak), then HOLD/LIMIT take over
            if (ceilCut) finalOutputVoltage = dacIdleVolts();
            ceilingCut = ceilCut;
        }
        govPrevOut = finalOutputVoltage;
    }

    // ---------------- safety lockout ----------------
    // Any fault -> throttle held at IDLE through the DAC (relay stays on, so the rider's raw
    // throttle can't reach the controller unguarded). Throttle comes back only after the fault
    // clears AND the rider has released the throttle for 0.3 s. This also covers power-up:
    // a throttle held open while the dash boots stays at idle until released (no surge).
    uint32_t nowMs = millis();
    static uint8_t hiCount = 0;                                           // 3 samples in a row (30 ms): not a noise spike
    bool hiNow = (readVoltage >= THROTTLE_ADC_CEIL_V) || (throttleVoltage > THROTTLE_FAULT_HI_V);
    hiCount = hiNow ? (hiCount < 255 ? hiCount + 1 : 255) : 0;
    bool inFault  = hiCount >= 3;                                         // broken throttle ground, ADC saturated, etc.
    bool imuFault = wheelieGovEnabled && (!imuReady || nowMs - imuBeatMs > IMU_STALE_MS || !isfinite(relativePitch));
    bool fresh    = dacOk && dacLastOkMs && (nowMs - dacLastOkMs < DAC_FRESH_MS);
    static bool lockout = true;
    static uint32_t restSince = 0;
    static uint8_t lastReason = 0xFF;
    bool atRest = (pos <= 0.0f) && !inFault;
    if (atRest) { if (!restSince) restSince = nowMs; } else restSince = 0;
    bool gl = guardLatch;
    if (gl) guardLatch = false;
    uint8_t reason = inFault ? 1 : imuFault ? 2 : !fresh ? 3 : gl ? 4 : 0;
    if (reason) lockout = true;
    else if (lockout && restSince && nowMs - restSince > 300) lockout = false;
    uint8_t shown = lockout ? (reason ? reason : 5) : 0;
    if (shown != lastReason) {
        static const char* const why[] = { "OK: throttle live", "THROTTLE SIGNAL TOO HIGH / ADC SATURATED (wiring fault)", "ANGLE NOT TRUSTED (sensor fault/gap; park 1.5 s to re-settle)",
                                           "DAC NOT ANSWERING", "MAIN LOOP STALLED or STAND TEST ENDED", "waiting for throttle release" };
        if (shown == 1) eventLog("SAFETY: %s -> throttle held at idle (throttle %.2f V, ADC pin %.2f V)", why[1], throttleVoltage, readVoltage);
        else eventLog("SAFETY: %s%s", why[shown], (shown && shown != 5) ? " -> throttle held at idle" : "");
        if (shown == 1 || shown == 2) {
            toastMessage = shown == 1 ? "THROTTLE FAULT: CHECK WIRING" : "ANGLE FAULT: GOV OFF TO RIDE";
            showSaveToast = true; toastTimer = millis();
        }
        lastReason = shown;
    }
    if (lockout) finalOutputVoltage = dacIdleVolts();

    finalOutputVoltage = fminf(finalOutputVoltage, DAC_MAX_OUT_V);
    lastThrottleV = throttleVoltage; lastDacV = finalOutputVoltage;   // ride log + wheelie page
    {   // controller writes stop if the throttle opens. One noisy ADC sample above 1 V used to abort them
        // (events: "ABORTED (THROTTLE OPENED)" with the grip at rest); a real twist still shows within ~30 ms.
        static float h[3] = { 0, 0, 0 }; static uint8_t hi = 0;
        if (throttleVoltage >= GRIP_MIN_VALID_V) { h[hi] = throttleVoltage; hi = (hi + 1) % 3; }
        gripSteadyV = fminf(h[0], fminf(h[1], h[2]));
    }
    popSample(relativePitch, govRateDps, lastReqV, finalOutputVoltage);  // 100 Hz pop recorder ring (PSRAM)
    uint16_t dacValue = (uint16_t)((finalOutputVoltage / DAC_SUPPLY_V) * 4095.0f);
    dacValue = constrain(dacValue, 0, 4095);
    dacIdleCodeCache = (uint16_t)constrain((int)(dacIdleVolts() / DAC_SUPPLY_V * 4095.0f), 0, 4095);

    // DAC written by dacTask (own task, noise-proof). Relay on only while those writes get through;
    // if the DAC itself stops answering, there is no way to hold idle, so the relay falls back to
    // the stock throttle path (and lockout makes re-engaging wait for a released throttle).
    dacTargetCode = dacValue;
    relaySet(fresh && !throttleBypass);                  // BYPASS: relay off = stock throttle
    throttleBeatMs = millis();                            // safety guard: loop is alive and driving
}

static void fdApplyBattery();
void fdSyncBattery();
// ---- dash parameter values: ONE blob ("fd_app2"/"blob") instead of ~170 separate keys ----
// The old one-key-per-value layout filled the settings memory (504 of 630 entries), so later
// saves (calibration, controller Bluetooth on/off, remembered controller) silently failed.
struct FdBlobRec { uint32_t h; float v; };
static uint32_t fdKeyHash(const char* k) { uint32_t h = 2166136261u; while (*k) { h ^= (uint8_t)*k++; h *= 16777619u; } return h; }
#define FD_BLOB_SD "/spotter/fd_params.bin"
#define FD_REC_MAX 260
static FdBlobRec* fdRec = nullptr;                        // PSRAM (2 KB kept out of the internal RAM Bluetooth needs)
static bool fdRecAlloc() {
    if (!fdRec) fdRec = (FdBlobRec*)heap_caps_malloc(FD_REC_MAX * sizeof(FdBlobRec), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!fdRec) fdRec = (FdBlobRec*)malloc(FD_REC_MAX * sizeof(FdBlobRec));
    return fdRec != nullptr;
}
static int fdBlobFill() { if (!fdRecAlloc()) return 0; int n = 0; for (int i = 0; i < FD_PARAM_COUNT && n < FD_REC_MAX; i++) fdRec[n++] = { fdKeyHash(fdParams[i].key), fdParams[i].val }; return n; }
static bool fdBlobWrite() {
    int n = fdBlobFill();
    if (!n) return false;
    prefs.begin("fd_app2", false);
    size_t w = prefs.putBytes("blob", fdRec, n * sizeof(FdBlobRec));
    prefs.end();
    LogStatus ls; logGetStatus(ls);                       // SD copy as well (survives a full / wiped settings memory)
    if (ls.sdOk) { File f = SD_MMC.open(FD_BLOB_SD, FILE_WRITE); if (f) { f.write((const uint8_t*)fdRec, n * sizeof(FdBlobRec)); f.close(); } }
    return w == n * sizeof(FdBlobRec);
}
static int fdBlobApply(int n) {
    int got = 0;
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        uint32_t h = fdKeyHash(fdParams[i].key);
        for (int j = 0; j < n; j++) if (fdRec[j].h == h) { fdSetVal(i, fdRec[j].v); got++; break; }
    }
    return got;
}
void saveAllFdParams() {
    bool ok = fdBlobWrite();
    if (!ok) eventLog("SETTINGS: dash parameters NOT saved to settings memory (SD copy written if card present)");
    Serial.printf("[fd] saved parameters (%s)\n", ok ? "ok" : "FAILED");
    for (int i = 0; i < FD_PARAM_COUNT; i++) fdBase[i] = fdParams[i].val;    // UNDO now goes back to this

    fdApplyBattery();
    targetPhaseAmps = (uint16_t)fdVal(FDI_PH_MAX, targetPhaseAmps);
    targetLineAmps  = (uint16_t)fdVal(FDI_LINE_MAX, targetLineAmps);
    targetCtrlTemp  = (uint8_t)fdVal(FDI_CTRL_F, targetCtrlTemp);
    targetMtrTemp   = (uint8_t)fdVal(FDI_MTR_F, targetMtrTemp);

    prefs.begin("fd_cfg", false);
    prefs.putUShort("phase", targetPhaseAmps);
    prefs.putUShort("line", targetLineAmps);
    prefs.putUChar("ctrl_f", targetCtrlTemp);
    prefs.putUChar("mtr_f", targetMtrTemp);
    prefs.end();

    // Controller flash writes are disabled (old frames were not the real protocol).
    toastMessage = "SAVED ON DASH - SET CONTROLLER IN FARDRIVER APP";
    showSaveToast = true;
    toastTimer = millis();
}

// v1.3 BATT tab <-> the dash's pack set-up
int FDI_PH_MAX = -1, FDI_LINE_MAX = -1, FDI_TH_START = -1, FDI_TH_END = -1, FDI_POLES = -1, FDI_CTRL_F = -1, FDI_MTR_F = -1;
int fdIdx(const char* key) {
    for (int i = 0; i < FD_PARAM_COUNT; i++) if (strcmp(fdParams[i].key, key) == 0) return i;
    return -1;
}
float fdDefault[260];          // compiled-in defaults (profiles.h)
float fdBase[260];             // value at the last SAVE (app_state.h)
int fdCatEdits(int c) {
    int n = 0, f = fdCatFirst(c), k = fdCatCount(c);
    for (int i = f; f >= 0 && i < f + k; i++) n += fdEdited(i);
    return n;
}
void fdSetVal(int i, float v) {
    if (i < 0 || i >= FD_PARAM_COUNT) return;
    FarDriverParam& P = fdParams[i];
    if (P.step > 0) v = P.minVal + roundf((v - P.minVal) / P.step) * P.step;
    if (v < P.minVal) v = P.minVal;
    if (v > P.maxVal) v = P.maxVal;
    P.val = v;
}
void fdIndexInit() {
    for (int i = 0; i < FD_PARAM_COUNT && i < 260; i++) fdDefault[i] = fdBase[i] = fdParams[i].val;
    FDI_PH_MAX = fdIdx("ph_max");   FDI_LINE_MAX = fdIdx("line_max");
    FDI_TH_START = fdIdx("th_start"); FDI_TH_END = fdIdx("th_end");
    FDI_POLES = fdIdx("pole_prs");  FDI_CTRL_F = fdIdx("ctrl_maxf"); FDI_MTR_F = fdIdx("mtr_maxf");
}
void fdSyncBattery() {
    int i;
    if ((i = fdIdx("bat_s"))     >= 0) fdParams[i].val = pack.series;
    if ((i = fdIdx("bat_ah"))    >= 0) fdParams[i].val = roundf(pack.ah);
    if ((i = fdIdx("bat_full"))  >= 0) fdParams[i].val = roundf(packFullV() * 10) / 10;
    if ((i = fdIdx("bat_empty")) >= 0) fdParams[i].val = roundf(packEmptyV() * 10) / 10;
}
static void fdApplyBattery() {
    int s = fdIdx("bat_s"), a = fdIdx("bat_ah"), f = fdIdx("bat_full"), e = fdIdx("bat_empty");
    if (s < 0 || a < 0 || f < 0 || e < 0) return;
    float fullV = fdParams[f].val, emptyV = fdParams[e].val;
    packSet((uint8_t)fdParams[s].val, fdParams[a].val);
    packSetVolts(fullV, emptyV);
}

static bool fdLegacyKeysPresent = false;
void loadAllFdParams() {
    prefs.begin("fd_app2", true);
    size_t len = prefs.getBytesLength("blob");
    size_t rd = (len && len <= FD_REC_MAX * sizeof(FdBlobRec) && fdRecAlloc()) ? prefs.getBytes("blob", fdRec, len) : 0;
    prefs.end();
    if (rd) fdBlobApply(rd / sizeof(FdBlobRec));
    prefs.begin("fd_app", true);                          // old layout: still there until fdParamsMigrate() runs
    fdLegacyKeysPresent = FD_PARAM_COUNT > 0 && prefs.isKey(fdParams[0].key);
    if (!rd && fdLegacyKeysPresent)
        for (int i = 0; i < FD_PARAM_COUNT; i++) fdSetVal(i, prefs.getFloat(fdParams[i].key, fdParams[i].val));   // clamp old / out-of-range values
    prefs.end();
    for (int i = 0; i < FD_PARAM_COUNT; i++) fdBase[i] = fdParams[i].val;
}
// After the SD card is up: safety copy on SD, delete the ~170 old keys, write the single blob.
static void fdParamsMigrate() {
    LogStatus ls; logGetStatus(ls);
    prefs.begin("fd_app2", true); bool haveBlob = prefs.getBytesLength("blob") > 0; prefs.end();
    if (!haveBlob && !fdLegacyKeysPresent && ls.sdOk && SD_MMC.exists(FD_BLOB_SD)) {   // settings memory lost: restore from SD
        File f = SD_MMC.open(FD_BLOB_SD, FILE_READ);
        int n = (f && fdRecAlloc()) ? f.read((uint8_t*)fdRec, FD_REC_MAX * sizeof(FdBlobRec)) / sizeof(FdBlobRec) : 0; if (f) f.close();
        int got = n ? fdBlobApply(n) : 0;
        for (int i = 0; i < FD_PARAM_COUNT; i++) fdBase[i] = fdParams[i].val;
        eventLog("SETTINGS: dash parameters restored from SD (%d values)", got);
        fdBlobWrite(); return;
    }
    if (!fdLegacyKeysPresent) return;
    if (!ls.sdOk) { eventLog("SETTINGS: old parameter keys kept (no SD card for a safety copy first)"); return; }
    {   int n = fdBlobFill();                              // 1) safety copy on SD BEFORE anything is erased
        if (!n) { eventLog("SETTINGS: no memory for the safety copy - old parameter keys kept"); return; }
        File f = SD_MMC.open(FD_BLOB_SD, FILE_WRITE); size_t w = f ? f.write((const uint8_t*)fdRec, n * sizeof(FdBlobRec)) : 0; if (f) f.close();
        if (w != n * sizeof(FdBlobRec)) { eventLog("SETTINGS: SD safety copy failed - old parameter keys kept"); return; } }
    prefs.begin("fd_app", false); prefs.clear(); prefs.end();   // 2) free ~170 entries
    fdLegacyKeysPresent = false;
    bool ok = fdBlobWrite();                              // 3) one blob
    eventLog("SETTINGS: dash parameters moved to one record (%s); old keys removed", ok ? "saved" : "settings memory write FAILED, SD copy kept");
    logNvsStats("SETTINGS");
}


void updateDemoSweep() {
    static float sweep = 0.0f; sweep += 0.035f;
    fd.batteryVoltage = 52.8f - sin(sweep * 0.25f) * 2.2f;
    fd.motorRPM       = (uint16_t)(3400 + sin(sweep) * 3000);
    fd.phaseAmps      = 120.0f + sin(sweep) * 110.0f;
    fd.lineAmps       = fd.phaseAmps * 0.58f;
    fd.vehicleSpeed   = fd.motorRPM * 0.0092f;
    fd.controllerTemp = 39; fd.motorTemp = 48;
}

// ============================================================================
// TOUCH INPUT (unchanged — hit boxes match the LVGL layout 1:1)
// ============================================================================
static ActiveWindow pitchTuneReturn = WIN_DASHBOARD;   // where X on the pitch-tune modal goes
static ActiveWindow packReturn = WIN_ENERGY;           // where X / SAVE on the pack editor goes
// SD card screen state (read by ui.cpp)
SdInfo  sdInfo;
uint8_t sdConfirm = 0;        // 0 none, 1 delete ride logs, 2 format
uint8_t sdHoldPct = 0;
char    sdMsg[48] = "";
// profiles + keyboard state (read by ui.cpp)
uint8_t profConfirm = 0;      // 0 none, 1 load, 2 delete
int     profSel = -1;
char    kbBuf[PROF_NAME_LEN] = "";
uint8_t kbMode = 1;           // 1 save as, 2 rename
static int kbRenameIdx = -1;
static void toast(const char* m) { toastMessage = m; showSaveToast = true; toastTimer = millis(); }
static ActiveWindow backTo[WIN_COUNT];                 // BACK target per page (0 = WIN_FD_SETTINGS is never a
static bool backInit = false;                          //  valid default, so the table is filled on first use)


// Wheelie|Trainer and Energy|Trip are tab pairs: switching tabs keeps the BACK target
static ActiveWindow tabSibling(ActiveWindow w) {
    switch (w) {
        case WIN_WHEELIE: return WIN_TRAINER;  case WIN_TRAINER: return WIN_WHEELIE;
        case WIN_ENERGY:  return WIN_TRIP;     case WIN_TRIP:    return WIN_ENERGY;
        default: return WIN_COUNT;
    }
}
static void navigateTo(ActiveWindow t) {
    if (!backInit) { for (int i = 0; i < WIN_COUNT; i++) backTo[i] = WIN_DASHBOARD; backInit = true; }
    if (t == currentWindow || t >= WIN_COUNT) return;
    if (t == WIN_PITCH_TUNE) {
        editPitchCut = targetPitchCut; editGovEnabled = wheelieGovEnabled; calStep = 0; pitchTuneReturn = currentWindow;
    } else if (t == WIN_PACK) {
        editPackSeries = pack.series; editPackAh = pack.ah; packReturn = currentWindow;
    } else if (t == WIN_PROFILES) {
        profScan(); profConfirm = 0; scrollOffsetY = 0;
        backTo[t] = currentWindow;
    } else if (t == WIN_SDCARD) {
        sdGetInfo(sdInfo); sdConfirm = 0; sdMsg[0] = 0;
        backTo[t] = currentWindow;
    } else if (t == WIN_FD_SETTINGS) {
        fdSyncBattery();                                   // BATT tab shows the live pack set-up
        selectedFdCategory = -1; scrollOffsetY = 0;        // open on the category tiles
        backTo[t] = currentWindow;
    } else if (isPage(t)) {
        backTo[t] = (tabSibling(t) == currentWindow) ? backTo[currentWindow] : currentWindow;
    }
    currentWindow = t;
}
static void navBack() {
    if (!backInit) { for (int i = 0; i < WIN_COUNT; i++) backTo[i] = WIN_DASHBOARD; backInit = true; }
    if (currentWindow == WIN_FD_SETTINGS && selectedFdCategory >= 0) {   // category page -> back to the tiles
        selectedFdCategory = -1; scrollOffsetY = 0; return;
    }
    ActiveWindow b = backTo[currentWindow];
    currentWindow = (b == currentWindow || !isPage(b)) ? WIN_DASHBOARD : b;
}

// ============================================================================
// AUTO TEST (stand test sequencer). Rear wheel OFF THE GROUND.
// 3 COAST runs then 3 BRAKE runs at the selected TEST % (25/50/75, default 50).
// Each run: hands OFF the throttle + wheel stopped for 2 s -> SPIN at the preset power until the
// preset rpm (predicted 0.25 s ahead) or 3.0 s -> CUT to idle -> wait until the controller reports the
// wheel stopped (rpm < 60 for 1 s, 20 s max) -> 2 s pause. Brake runs: at the cut the dash shows
// SQUEEZE BRAKE (or drives BRAKE_OUT_PIN if the optocoupler is fitted). Results: events.txt + tests.csv.
// Twisting the throttle, brake lever, front lifting, bypass, relay drop, link loss, STOP or leaving
// the screen aborts and drops to idle.
// ============================================================================
#ifndef BRAKE_OUT_PIN
#define BRAKE_OUT_PIN -1          // set to the spare GPIO driving the PC817 once it is wired
#endif
#define AUTO_SPIN_MS     3000UL
#define AUTO_STOP_RPM    60
#define AUTO_STOP_HOLD   1000UL
#define AUTO_STOP_MAX    20000UL
#define GND_STOP_MAX     40000UL
#define GND_DEFAULT_PCT  25
#define AUTO_PAUSE_MS    2000UL
#define AUTO_GRIP_WAIT   15000UL
#define STAND_STALE_MS   700UL    // no new controller frame for this long while driving -> abort (rpm is 4-5 Hz)
#define AUTO_ARM_MS      2000UL   // hands off + wheel stopped for 2 s, then the spin starts by itself
#define TST_MAX_MS      14000UL  // give up holding after 10 s and cut anyway (logged "not steady")
#define TST_RAMP_PPS    2.0f     // start: throttle creeps up 2 %/s until the wheel starts turning
#define TST_MOVE_RPM    150      // "wheel is turning" = this rpm; that throttle level is the controller's start point
#define TST_RAMP_SLOW   0.5f     // once turning: throttle keeps rising only 0.5 %/s until the target reading
#define AUTO_LEAD_S      0.15f    // rpm arrives ~4-5x a second: cut on the rpm predicted 0.15 s ahead (target is approximate; actual cut rpm is logged)
#define AUTO_RUNS        8        // 1-3 COAST, 4 RAMP (eased off), 5-8 DIP (quick partial drops)
// Comparison speed: the controller only reports rpm 4-5x a second and an unloaded wheel gains
// thousands of rpm per second, so the cut rpm varies run to run (835..2953 rpm at 10%). Every run
// is therefore ALSO timed from the moment it falls through this common speed down to a stop, which
// makes coast/brake runs comparable no matter where the cut landed.
#define AUTO_REF_RPM_STAND 1000
#define AUTO_REF_RPM_GND   400
enum { AU_IDLE, AU_GRIP, AU_SPIN, AU_STOP, AU_PAUSE, AU_SOFT };
static uint8_t  auState = AU_IDLE, auRun = 0;
static uint32_t auT0 = 0, auCutMs = 0, auBelowMs = 0, auBrakeMs = 0, auLinkMs = 0;
static uint16_t auPeakRpm = 0, auCutRpm = 0;
static float    auIMin = 0, auIMax = 0, auV0 = 0, auVMax = 0;
static char     auSum[AUTO_RUNS][48];   // one summary per run (8)
uint8_t standSelGet() { return standSelPct; }
uint16_t standSelRpmGet() { return STAND_PRESETS[standPresetIdx].standRpm; }
uint8_t  standSelGndMphGet() { return STAND_PRESETS[standPresetIdx].gndMph; }
uint16_t standSelGndRpmGet() {                     // real mph -> motor rpm; 0 = wheel settings missing or implausible
    float k = fdMphPerRpm();
    if (!(k > 0.0f)) return 0;
    float rpm = STAND_PRESETS[standPresetIdx].gndMph / k;
    return (rpm >= GND_MIN_TARGET_RPM && rpm <= GND_MAX_TARGET_RPM) ? (uint16_t)lroundf(rpm) : 0;
}
static uint32_t auRefMs = 0; static uint16_t auRefRpm = 0;
static float auDrive = 0, auHoldI = 0; static bool auHolding = false; static uint32_t auSteadySince = 0, auLastCtl = 0;
static uint16_t auTargetRpm = 0, auRpmPrev = 0; static uint32_t auRpmPrevMs = 0, auArmSince = 0; static float auRpmRate = 0; static char auCutWhy[40] = "";
static uint8_t  auGround = 0, auPctRun = 0;          // 0 = stand x6, 1 = ground coast, 2 = ground brake
static float    auMphPeak = 0, auMiles = 0, auMilesCut = 0;
static uint32_t auLastMs = 0;
enum { RK_COAST = 0, RK_BRAKE = 1, RK_RAMP = 2, RK_DIP = 3 };
// Stand: 1-3 COAST, 4 RAMP, 5-8 PULSE (regen pulses of 0.25/0.5/1.0/1.5 s). No brake runs: regen is set to come on with THROTTLE RELEASE only;
// squeezing the brake is for stopping, not part of what the governor will use.
static uint8_t auKind() { return auGround ? (auGround == 2 ? RK_RAMP : RK_COAST)        // ground: 1 REGEN (snap to idle), 2 EASE (3 s ease-off = no regen)
                                          : (auRun <= 3 ? RK_COAST : auRun == 4 ? RK_RAMP : RK_DIP); }
static const char* auKindName() { static const char* const N[] = { "COAST", "BRAKE", "RAMP", "PULSE" }; static const char* const G[] = { "REGEN", "BRAKE", "EASE", "PULSE" };
    return auGround ? G[auKind()] : N[auKind()]; }
// DIP run: at the target speed the throttle is lifted PART way (75/50/25/0 % of the level that got it
// there) for 0.6 s each, with full recovery in between, recording the battery current at each level.
// Shows whether regen is proportional to how far the throttle comes down, and where it starts.
#define DIP_N         4
#define DIP_MS        1500UL   // long enough for the wheel to actually slow (several rpm + current readings)
#define DIP_RECOVER_MS 4000UL   // max time to get back to the target speed before the next dip
static const float DIP_LEVELS[DIP_N] = { 0.90f, 0.75f, 0.50f, 0.0f };   // (old partial-drop test, kept for reference)
static const uint32_t PULSE_MS[DIP_N] = { 250, 500, 1000, 1500 };      // regen pulse lengths
static uint8_t dipIdx = 0, dipPhase = 0; static uint32_t dipT0 = 0;
static float dipMinA[DIP_N], dipBackA[DIP_N], dipSumA[DIP_N], dipAvgA[DIP_N], dipDecel[DIP_N]; static uint16_t dipLastRpm = 0; static uint32_t dipRiseMs = 0; static float dipBase = 0, dipFrom = 0; static uint32_t dipUpMs = 0; static uint32_t dipN[DIP_N]; static uint16_t dipRpm0[DIP_N], dipRpm1[DIP_N];
static bool auBrakeRun() { return auKind() == RK_BRAKE; }
// RAMP run: after reaching the target the throttle is EASED down to zero over TST_RAMPDOWN_MS instead of
// cut, to see at what throttle level / speed the controller starts regen (battery current goes negative).
#define TST_RAMPDOWN_MS  3000UL
#define TST_REGEN_SEEN_A (-1.0f)  // battery current at or below this = regen is happening
static float auStartPct = 0;   // throttle at which the wheel started turning (controller start point)
static float auRampFrom = 0, auRegenPct = -1; static uint16_t auRegenRpm = 0; static uint32_t auRegenMs = 0;
// ---- results: tests.csv row per run + on-screen averages for the current settings ----
static const char* const TEST_HDR =
    "mode,kind,run,power_pct,acc,dec,brake_cur,max_brake_cur,brake_cfg,regen_curve,"
    "peak_rpm,peak_mph,cut_rpm,stopped,stop_s,rpm_per_s,brake_react_s,stop_ft,total_ft,spin_A,regen_peak_A,v_start,v_max,"
    "target_rpm,ref_rpm,from_ref_s,cut_reason";
static uint16_t auReg(uint8_t a) { return fdMemHas(a) ? fdMem[a] : 0xFFFF; }
static char auResult[224];
struct AuAvg { uint8_t n; float s, ft, a; };
static AuAvg auAvg[2][4];                       // [stand/ground][coast/brake/ramp/dip]
static uint32_t auSig = 0;
static float auFromRef() { return auRefMs && auBelowMs > auRefMs ? (auBelowMs - auRefMs) / 1000.0f : -1.0f; }
static void auRecord(bool stopped, float dt, float dec, float ft, float ftAll) {
    char curve[100] = ""; size_t L = 0;
    for (uint8_t a = 0x92; a <= 0x9B && L < sizeof(curve) - 10; a++)
        L += fdMemHas(a) ? snprintf(curve + L, sizeof(curve) - L, "%s%d/%d", a > 0x92 ? " " : "", (int)(int8_t)(fdMem[a] & 0xFF), (int)(int8_t)(fdMem[a] >> 8)) : 0;
    char react[12] = "";
    if (auBrakeRun() && auBrakeMs) snprintf(react, sizeof(react), "%.2f", (auBrakeMs - auCutMs) / 1000.0f);
    char row[460];
    char fr[12] = ""; float fref = stopped ? auFromRef() : -1.0f; if (fref >= 0) snprintf(fr, sizeof(fr), "%.2f", fref);
    int L0 = snprintf(row, sizeof(row), "%s,%s,%u,%u,%u,%u,%u,%u,%u,%s,%u,%.1f,%u,%d,%.2f,%.0f,%s,%s,%s,%.1f,%.1f,%.1f,%.1f",
             auGround ? "GROUND" : "STAND", auKindName(), auGround ? 1 : auRun, standTestPct,
             auReg(0x2F), auReg(0x2B), auReg(0x30), auReg(0x31), fdMemHas(0x0B) ? (fdMem[0x0B] & 0x0F) : 0xFF, curve,
             auPeakRpm, auMphPeak, auCutRpm, stopped ? 1 : 0, dt, dec, react,
             auGround ? String(ft, 0).c_str() : "", auGround ? String(ftAll, 0).c_str() : "", auIMax, auIMin, auV0, auVMax);
    char rg[48] = "";
    if (auKind() == RK_RAMP) { if (auRegenMs) snprintf(rg, sizeof(rg), " / regen from %.1f%% at %u rpm", auRegenPct, auRegenRpm); else strcpy(rg, " / no regen seen"); }
    if (auKind() == RK_DIP) snprintf(rg, sizeof(rg), " / pulse rpm/s %.0f %.0f %.0f %.0f", dipDecel[0], dipDecel[1], dipDecel[2], dipDecel[3]);
    if (L0 > 0 && L0 < (int)sizeof(row)) snprintf(row + L0, sizeof(row) - L0, ",%u,%u,%s,%s%s", auTargetRpm, auRefRpm, fr, auCutWhy, rg);
    testLog(TEST_HDR, row);
    // running averages, reset whenever the controller settings or power change
    uint32_t sig = (uint32_t)auReg(0x30) * 31u + auReg(0x31) * 7u + auReg(0x2F) * 3u + auReg(0x2B) + ((uint32_t)standTestPct << 24) + ((fdMem[0x0B] & 0x0F) << 20);
    if (sig != auSig) { auSig = sig; memset(auAvg, 0, sizeof(auAvg)); }
    float fr2 = auFromRef();
    if (stopped && fr2 >= 0 && !(auBrakeRun() && !auBrakeMs)) { AuAvg& g = auAvg[auGround ? 1 : 0][auKind()]; g.n++; g.s += fr2; g.ft += ft; g.a += auIMin; }
}
static const char* auSummary(uint8_t pct) {                 // "COAST 5.3s (3)  BRAKE 1.1s -3.5A (3)" (+ ft on ground)
    int g = auGround ? 1 : 0; const AuAvg& c = auAvg[g][0]; const AuAvg& b = auAvg[g][1]; const AuAvg& rr = auAvg[g][2];
    char cs[64] = "COAST -", bs[80] = "BRAKE -";
    if (c.n) { if (g) snprintf(cs, sizeof(cs), "COAST %.1fs %.0fft (x%u)", c.s / c.n, c.ft / c.n, c.n); else snprintf(cs, sizeof(cs), "COAST %.1fs (x%u)", c.s / c.n, c.n); }
    if (b.n) { if (g) snprintf(bs, sizeof(bs), "BRAKE %.1fs %.0fft %.1fA (x%u)", b.s / b.n, b.ft / b.n, b.a / b.n, b.n); else snprintf(bs, sizeof(bs), "BRAKE %.1fs %.1fA (x%u)", b.s / b.n, b.a / b.n, b.n); }
    char rs[72] = "";
    if (rr.n) snprintf(rs, sizeof(rs), " | RAMP %.1fs %.1fA (x%u)", rr.s / rr.n, rr.a / rr.n, rr.n);
    const AuAvg& dd = auAvg[g][3]; size_t rl = strlen(rs);
    if (dd.n) snprintf(rs + rl, sizeof(rs) - rl, " | DIP %.1fs", dd.s / dd.n);
    if (!g && !b.n) snprintf(auResult, sizeof(auResult), "STAND AVG FROM %u RPM: %s%s", auRefRpm, cs, rs);   // stand: no brake runs
    else snprintf(auResult, sizeof(auResult), "%s AVG FROM %u RPM: %s | %s%s", g ? "GROUND" : "STAND", auRefRpm, cs, bs, rs); (void)pct;
    return auResult;
}
bool standAutoRunning() { return auState != AU_IDLE; }
uint8_t standAutoGround() { return auState == AU_IDLE ? 0 : auGround; }
uint8_t standAutoRun() { return auState == AU_IDLE ? 0 : auRun; }
const char* standAutoPhase() {
    switch (auState) { case AU_GRIP: return auArmSince ? "STARTING..." : "HANDS OFF THROTTLE"; case AU_SPIN: return "SPIN";
        case AU_STOP: return auBrakeRun() ? (BRAKE_OUT_PIN >= 0 ? "BRAKING" : "SQUEEZE BRAKE!") : (auKind() == RK_RAMP && !standCut) ? "EASING OFF"
                           : (auKind() == RK_DIP && dipIdx < DIP_N) ? "REGEN PULSES" : "COASTING";
        case AU_PAUSE: return "PAUSE"; case AU_SOFT: return "LINK LOST - EASING OFF"; default: return ""; }
}
static void auBrakeOut(bool on) { if (BRAKE_OUT_PIN >= 0) digitalWrite(BRAKE_OUT_PIN, on ? HIGH : LOW); }
void standAutoStop(const char* why) {
    if (auState == AU_IDLE) return;
    standCut = true; standDrivePct = 0; standTestPct = 0; auBrakeOut(false); guardLatch = true; auState = AU_IDLE;
    eventLog("%s: ABORTED%s (%s) - output idle", auGround ? "GROUND TEST" : "AUTO TEST", auGround ? "" : " at a run", why);
    toast(auGround ? "GROUND TEST STOPPED" : "AUTO TEST STOPPED");
}
// Data link problem while the dash is driving: the RIDER is fine, only the dash's eyes are gone. Instead of
// snapping to idle (that would trigger release regen = a braking jolt on the ground), drop to just under
// the controller's start point (no push, no regen) and ease to zero over 1.5 s, then end the test.
static uint32_t auSoftMs = 0; static float auSoftFrom = 0; static char auSoftWhy[64] = "";
void standAutoSoftStop(const char* why) {
    if (auState == AU_IDLE) return;
    if (standCut) { standAutoStop(why); return; }                 // not driving: plain stop
    strncpy(auSoftWhy, why, sizeof(auSoftWhy) - 1);
    auSoftFrom = fminf(standDrivePct, fmaxf(auStartPct - 0.3f, 0.0f)); standDrivePct = auSoftFrom;
    auSoftMs = millis(); auState = AU_SOFT;
    eventLog("%s: %s - easing off (no regen jolt)", auGround ? "GROUND TEST" : "AUTO TEST", why);
}
void standAutoStart(uint8_t ground) {
    if (BRAKE_OUT_PIN >= 0) { pinMode(BRAKE_OUT_PIN, OUTPUT); auBrakeOut(false); }
    auGround = ground;
    standGroundRun = ground != 0;                             // set before standTestPct arms the run
    standCut = true;                                          // idle FIRST, then arm the power level
    standBeatMs = millis();
    standTestPct = ground ? GND_MAX_PCT : standSelPct;
    auTargetRpm = ground ? standSelGndRpmGet() : STAND_PRESETS[standPresetIdx].standRpm;
    auRefRpm = ground ? AUTO_REF_RPM_GND : AUTO_REF_RPM_STAND;
    auArmSince = 0;
    standTestStartMs = millis();
    auPctRun = standTestPct;
    auRun = 1; auState = AU_GRIP; auT0 = millis(); memset(auSum, 0, sizeof(auSum));
    logStart(true);                                           // always capture a ride file for a test (no-op if already recording)
    if (ground) {
        eventLog("GROUND TEST: START %s, target %u rpm (~%.0f mph), max %u%% throttle (rider on, hands off the throttle)",
                 ground == 2 ? "EASE (no regen)" : "REGEN (snap to idle)", auTargetRpm, auTargetRpm * fdMphPerRpm(), standTestPct);
        toast(ground == 2 ? "GROUND EASE: HANDS OFF THROTTLE, HOLD BARS. DASH EASES OFF (NO REGEN). BRAKE = KILL"
                          : "GROUND REGEN: HANDS OFF THROTTLE, HOLD BARS. DASH SNAPS OFF (REGEN). BRAKE = KILL");
    } else {
        eventLog("AUTO TEST: START max %u%% throttle, %u runs (3 coast, 1 ramp, 4 dip), target %u rpm, Acc/Dec per controller",
                 standTestPct, AUTO_RUNS, auTargetRpm, AUTO_SPIN_MS);
        toast("AUTO TEST: WHEEL OFF GROUND. HANDS OFF THE THROTTLE. BRAKE OR STOP = KILL");
    }
}
void standAutoTick() {
    if (auState == AU_IDLE) return;
    uint32_t now = millis();
    standBeatMs = now;
    if (!standTestPct) { auState = AU_IDLE; auBrakeOut(false); standCut = true; guardLatch = true;           // throttle task killed it (lift/bypass/limit)
        eventLog("AUTO TEST: ABORTED at run %u (stand test switched off)", auRun); return; }
    bool driving = !standCut;                                         // the dash is commanding test throttle right now
    if (auState == AU_SOFT) {                                         // soft stop: ease to zero WITHOUT a snap (no regen jolt)
        if (standGripPos >= STAND_HANDS_OFF || fdCfg.brake) { standAutoStop(standGripPos >= STAND_HANDS_OFF ? "rider twisted the throttle" : "brake lever squeezed"); return; }
        uint32_t te = now - auSoftMs;
        if (te >= 1500) { standAutoStop(auSoftWhy); return; }
        standDrivePct = auSoftFrom * (1.0f - te / 1500.0f);
        return;
    }
    if (fd.commsActive) auLinkMs = now;
    else if (driving || now - auLinkMs > 1500) { standAutoSoftStop("controller link lost - cannot see rpm"); return; }
    uint32_t rpmAt = fdMemMs[0xE2];                                    // E2 frame = rpm + brake flag (4-5 per second)
    if (driving && rpmAt && now - rpmAt > STAND_STALE_MS) { standAutoSoftStop("rpm data stale (no rpm frame for 0.7 s)"); return; }
    uint16_t rpm = fd.motorRPM; bool brk = fdCfg.brake; bool handsOff = standGripPos < STAND_HANDS_OFF;
    if (driving && brk) { standAutoStop("brake lever squeezed"); return; }   // brake = kill: never resume when it is released
    if (auState == AU_SPIN && !relayOn) { standAutoStop("relay dropped (DAC writes stale)"); return; }
    switch (auState) {
    case AU_GRIP:                                                    // WAIT: hands off + wheel stopped for 2 s -> spin
        standCut = true;
        if (handsOff && !brk && rpm < AUTO_STOP_RPM && relayOn) { if (!auArmSince) auArmSince = now; }
        else auArmSince = 0;
        if (auArmSince && now - auArmSince >= AUTO_ARM_MS) {
            auArmSince = 0; auRpmPrev = rpm; auRpmPrevMs = now; auRpmRate = 0; auCutWhy[0] = 0;
            auDrive = 0; auHoldI = 0; auHolding = false; auSteadySince = 0; auLastCtl = now; standDrivePct = 0;
            standCut = false; auState = AU_SPIN; auT0 = now; auPeakRpm = 0;
            auV0 = auVMax = fd.batteryVoltage; auIMin = auIMax = fd.lineAmps;
            auMphPeak = 0; auMiles = 0; auLastMs = now;
            if (auGround) eventLog("GROUND TEST: %s - SPIN (max %u%%)", auGround == 2 ? "EASE (no regen)" : "REGEN (snap to idle)", standTestPct);
            else eventLog("AUTO TEST: run %u/%u %s - SPIN (max %u%%)", auRun, AUTO_RUNS, auKindName(), standTestPct);
        } else if (now - auT0 > AUTO_GRIP_WAIT) standAutoStop(!handsOff ? "throttle not released" : brk ? "brake held" : rpm >= AUTO_STOP_RPM ? "wheel never stopped before the next spin" : "relay not on");
        break;
    case AU_SPIN: {
        if (!handsOff) { standAutoStop("rider twisted the throttle"); return; }
        if (rpm != auRpmPrev) {                                       // new rpm sample: update the rise rate
            float dts = (now - auRpmPrevMs) / 1000.0f;
            if (dts > 0.05f) auRpmRate = (rpm - (float)auRpmPrev) / dts;
            auRpmPrev = rpm; auRpmPrevMs = now;
        }
        if (rpm > auPeakRpm) auPeakRpm = rpm;
        if (fd.vehicleSpeed > auMphPeak) auMphPeak = fd.vehicleSpeed;
        auMiles += fd.vehicleSpeed * (now - auLastMs) / 3600000.0f; auLastMs = now;
        if (fd.lineAmps > auIMax) auIMax = fd.lineAmps;
        // ---- gentle ramp: throttle creeps up from zero until the wheel READS the target rpm, then cut ----
        // We measure how fast the wheel STOPS, not how fast it spins up, so the spin-up only has to be
        // gentle and repeatable. Comparison times are taken from the common speed (auRefRpm) anyway.
        {   float dtc = (now - auLastCtl) / 1000.0f; auLastCtl = now;
            if (rpm < TST_MOVE_RPM) auDrive += TST_RAMP_PPS * dtc;             // until it starts turning: 2 %/s
            else auDrive += (auGround ? GND_RAMP_SLOW : TST_RAMP_SLOW) * dtc;   // turning: 0.5 %/s in the air, 2.5 %/s on the ground
            auDrive = fminf(fmaxf(auDrive, 0.0f), (float)standTestPct);
            standDrivePct = auDrive;
            if (rpm >= TST_MOVE_RPM && !auHolding) { auHolding = true; auStartPct = auDrive; eventLog("AUTO TEST: wheel started turning at %.1f%% throttle", auDrive); }
            // ground: rpm arrives a little late -> cut on the speed predicted 0.1 s ahead. (0.3 s cut 10-15% short:
            // ride 44 runs cut at 854-900 rpm for a 1000 target, and the speed never rose after the cut.)
            float lead = auGround ? fmaxf(auRpmRate, 0.0f) * 0.1f : 0.0f;
            if (rpm + lead >= auTargetRpm) { if (!auSteadySince) auSteadySince = now; }
        }
        bool steady = auSteadySince != 0;                                                // reading reached the target
        bool overspeed = rpm > auTargetRpm * 1.6f;                                        // runaway guard
        if (steady || overspeed || now - auT0 >= TST_MAX_MS) {
            snprintf(auCutWhy, sizeof(auCutWhy), steady ? "reached %u rpm after %.1f s" : overspeed ? "overspeed (target %u) at %.1f s" : "target %u not reached in %.1f s",
                     steady ? (unsigned)rpm : auTargetRpm, (now - auT0) / 1000.0f);
            auRampFrom = auDrive; auRegenPct = -1; auRegenRpm = 0; auRegenMs = 0;
            if (auKind() == RK_RAMP) auRampFrom = fminf(auDrive, fmaxf(auStartPct - 0.3f, 0.0f));   // EASE: drop to just under the start
            // point first (no push, but still above throttle-low, so no regen), then ease from there to zero
            standDrivePct = auKind() == RK_RAMP ? auRampFrom : auKind() == RK_DIP ? auDrive : 0;
            dipIdx = 0; dipPhase = 0; dipT0 = now; auLastCtl = now; dipBase = auDrive; dipFrom = auDrive; dipUpMs = 0; for (int k = 0; k < DIP_N; k++) { dipMinA[k] = 0; dipBackA[k] = 0; dipSumA[k] = 0; dipAvgA[k] = 0; dipDecel[k] = 0; dipN[k] = 0; dipRpm0[k] = dipRpm1[k] = 0; }
            standCut = auKind() != RK_RAMP; auState = AU_STOP;             // DIP/PULSE: the first pulse starts now (idle)
            auCutMs = now; auCutRpm = rpm; auBelowMs = 0; auBrakeMs = 0; auRefMs = 0;
            auIMin = fd.lineAmps; auMilesCut = auMiles;
            if (auBrakeRun()) { auBrakeOut(true); if (BRAKE_OUT_PIN < 0) toast("SQUEEZE BRAKE NOW!"); }
        }
        break; }
    case AU_STOP: {
        if (auKind() == RK_RAMP && !standCut) {                       // easing the throttle down
            if (!handsOff) { standAutoStop("rider twisted the throttle"); return; }
            if (!relayOn)  { standAutoStop("relay dropped (DAC writes stale)"); return; }
            uint32_t te = now - auCutMs;
            if (rpm > auTargetRpm * 1.35f) {                           // still speeding up while easing: stop it (this snap gives regen - logged)
                standDrivePct = 0; standCut = true; eventLog("%s: EASE snapped to idle - speed %u rpm passed 1.35x target while easing (run gets regen)", auGround ? "GROUND TEST" : "AUTO TEST", rpm);
            } else if (te >= TST_RAMPDOWN_MS) { standDrivePct = 0; standCut = true; eventLog("AUTO TEST: RAMP throttle reached 0 at %u rpm", rpm); }
            else standDrivePct = auRampFrom * (1.0f - te / (float)TST_RAMPDOWN_MS);
        } else if (auKind() == RK_DIP && dipIdx < DIP_N) {            // REGEN PULSES (what the governor would do)
            // Findings so far: release regen comes ONLY from a quick drop BELOW the controller's throttle-low
            // (to the dash idle 0.60 V). Partial drops (90/75/50%) gave none - they are just less throttle -
            // and a drop that stops at 0.80 V gave none either. So each pulse here: drop to idle for a set
            // time (0.25 / 0.5 / 1.0 / 1.5 s), then ramp gently back up to the target speed, then the next.
            if (!handsOff) { standAutoStop("rider twisted the throttle"); return; }
            if (!relayOn)  { standAutoStop("relay dropped (DAC writes stale)"); return; }
            bool over = rpm > auTargetRpm + 2000;
            if (dipPhase == 0) {                                          // PULSE: throttle at idle (regen)
                standCut = true; standDrivePct = 0;
                if (!dipRpm0[dipIdx]) dipRpm0[dipIdx] = rpm ? rpm : 1;
                if (fd.lineAmps < dipMinA[dipIdx]) dipMinA[dipIdx] = fd.lineAmps;
                if (now - dipT0 >= PULSE_MS[dipIdx]) {
                    dipRpm1[dipIdx] = rpm;
                    float secs = (now - dipT0) / 1000.0f;
                    dipDecel[dipIdx] = secs > 0.1f ? ((float)dipRpm0[dipIdx] - rpm) / secs : 0.0f;
                    eventLog("AUTO TEST: PULSE %u: idle for %.2f s: wheel %u -> %u rpm (%.0f rpm/s slowing), battery current min %.1f A",
                             dipIdx + 1, secs, dipRpm0[dipIdx], rpm, dipDecel[dipIdx], dipMinA[dipIdx]);
                    dipPhase = 1; dipT0 = now; dipLastRpm = rpm; dipRiseMs = 0; auDrive = fmaxf(auStartPct - 0.3f, 0.0f); auLastCtl = now;   // straight back to just under the start point
                    if (dipIdx + 1 >= DIP_N) dipIdx = DIP_N;                    // last pulse: stay at idle and coast to a stop
                    else standCut = false;
                }
            } else {                                                      // RE-RAMP from the start point back to the target speed
                float dtc = (now - auLastCtl) / 1000.0f; auLastCtl = now;
                auDrive += (auDrive < auStartPct ? TST_RAMP_PPS : TST_RAMP_SLOW) * dtc;
                auDrive = fminf(fmaxf(auDrive, 0.0f), (float)standTestPct);
                standDrivePct = auDrive;
                if (rpm > dipLastRpm + 20 && !dipRiseMs) {                    // regen let go AND drive picked up
                    dipRiseMs = now;
                    eventLog("AUTO TEST: PULSE %u: wheel speeding up again %.2f s after the pulse (throttle %.1f%%)", dipIdx + 1, (now - dipT0) / 1000.0f, auDrive);
                }
                if (rpm != dipLastRpm) dipLastRpm = rpm;
                // Back at target only once the wheel has been SEEN speeding up again: right after a short
                // pulse the rpm sample can still be at/above target (regen starts ~0.25 s late, rpm frames
                // ~5 Hz), which started the next pulse with no recovery (tests_v2 3000 rpm runs 5 and 7).
                if ((dipRiseMs && rpm >= auTargetRpm) || now - dipT0 >= 12000) {
                    if (rpm < auTargetRpm) eventLog("AUTO TEST: PULSE %u: target not reached again in 12 s (%u rpm)", dipIdx + 1, rpm);
                    dipIdx++; dipPhase = 0; dipT0 = now;
                }
            }
            if (dipIdx >= DIP_N || over) {                                // done: idle, coast to a stop (timed from here)
                if (over) eventLog("AUTO TEST: PULSE stopped early (runaway %u rpm)", rpm);
                standDrivePct = 0; standCut = true; dipIdx = DIP_N;
                auCutMs = now; auCutRpm = rpm; auRefMs = 0; auBelowMs = 0; auMilesCut = auMiles;
            }
        } else standCut = true;
        if (auKind() == RK_RAMP && !auRegenMs && fd.lineAmps <= TST_REGEN_SEEN_A) {
            auRegenMs = now; auRegenPct = standCut ? 0.0f : standDrivePct; auRegenRpm = rpm;
            eventLog("AUTO TEST: RAMP regen started: %.1f A at %.1f%% throttle, %u rpm, %.2f s into the ease-off", fd.lineAmps, auRegenPct, rpm, (now - auCutMs) / 1000.0f);
        }
        if (brk && !auBrakeMs) auBrakeMs = now;
        if (!auRefMs && rpm < auRefRpm && auCutRpm > auRefRpm + 50) auRefMs = now;   // fell through the comparison speed
        if (fd.lineAmps < auIMin) auIMin = fd.lineAmps;
        if (fd.batteryVoltage > auVMax) auVMax = fd.batteryVoltage;
        auMiles += fd.vehicleSpeed * (now - auLastMs) / 3600000.0f; auLastMs = now;
        if ((auKind() == RK_RAMP && !standCut) || (auKind() == RK_DIP && dipIdx < DIP_N)) break;   // still easing / pulsing: no stop timing yet
        bool stopped = false;
        if (rpm < AUTO_STOP_RPM) { if (!auBelowMs) auBelowMs = now; else if (now - auBelowMs >= AUTO_STOP_HOLD) stopped = true; }
        else auBelowMs = 0;
        bool timeout = now - auCutMs > (auGround ? GND_STOP_MAX : AUTO_STOP_MAX);
        if (!stopped && !timeout) break;
        auBrakeOut(false);
        uint32_t tStop = (stopped ? auBelowMs : now) - auCutMs;
        float dt = tStop / 1000.0f, dec = dt > 0.05f ? auCutRpm / dt : 0;
        const char* kind = auKindName();
        char br[170] = "";
        { float fr = stopped ? auFromRef() : -1.0f;
          if (fr >= 0) snprintf(br, sizeof(br), ", %u rpm -> stop %.2f s", auRefRpm, fr); else snprintf(br, sizeof(br), ", from %u rpm: n/a", auRefRpm); }
        if (auKind() == RK_DIP) { size_t bl = strlen(br);
            snprintf(br + bl, sizeof(br) - bl, ", pulses 0.25/0.5/1.0/1.5 s slowing %.0f/%.0f/%.0f/%.0f rpm/s (rpm %u>%u %u>%u %u>%u %u>%u)", dipDecel[0], dipDecel[1], dipDecel[2], dipDecel[3],
                     dipRpm0[0], dipRpm1[0], dipRpm0[1], dipRpm1[1], dipRpm0[2], dipRpm1[2], dipRpm0[3], dipRpm1[3]); }
        if (auKind() == RK_RAMP) { size_t bl = strlen(br);
            if (auRegenMs) snprintf(br + bl, sizeof(br) - bl, ", regen from %.1f%% thr / %u rpm", auRegenPct, auRegenRpm);
            else snprintf(br + bl, sizeof(br) - bl, ", NO REGEN SEEN"); }
        if (auBrakeRun()) { size_t bl = strlen(br); if (auBrakeMs) snprintf(br + bl, sizeof(br) - bl, ", brake seen +%.2f s", (auBrakeMs - auCutMs) / 1000.0f); else snprintf(br + bl, sizeof(br) - bl, ", BRAKE NEVER SEEN"); }
        if (auGround) {
            float ft = (auMiles - auMilesCut) * 5280.0f, ftAll = auMiles * 5280.0f;
            eventLog("GROUND TEST: %s RESULT: peak %u rpm / %.1f mph, cut at %u rpm (%s), %s in %.2f s (%.0f rpm/s)%s, stopping distance %.0f ft (total %.0f ft), spin draw %.1f A, regen peak %.1f A, volts %.1f -> %.1f",
                     kind, auPeakRpm, auMphPeak, auCutRpm, auCutWhy, stopped ? "stopped" : "NOT STOPPED (40 s timeout)", dt, dec, br, ft, ftAll, auIMax, auIMin, auV0, auVMax);
            auRecord(stopped, dt, dec, ft, ftAll);
            eventLog("GROUND TEST: %s", auSummary(standTestPct));
            standCut = true; standTestPct = 0; auState = AU_IDLE; guardLatch = true;
            if (!stopped) strcpy(auResult, "GROUND TEST: DID NOT FULLY STOP (40 s). NOT AVERAGED.");
            toast(auResult);
            break;
        }
        eventLog("AUTO TEST: run %u/%u %s RESULT: peak %u rpm, cut at %u rpm (%s), %s in %.2f s (%.0f rpm/s)%s, spin draw %.1f A, regen peak %.1f A, volts %.1f -> %.1f",
                 auRun, AUTO_RUNS, kind, auPeakRpm, auCutRpm, auCutWhy, stopped ? "stopped" : "NOT STOPPED (20 s timeout)", dt, dec, br, auIMax, auIMin, auV0, auVMax);
        snprintf(auSum[auRun - 1], sizeof(auSum[0]), "%s %.1fs %.0fA", kind, dt, auIMin);
        auRecord(stopped, dt, dec, 0, 0);
        if (auRun >= AUTO_RUNS) {
            standCut = true; standTestPct = 0; auState = AU_IDLE; guardLatch = true;
            eventLog("AUTO TEST: DONE | %s | %s | %s | %s | %s | %s | %s | %s", auSum[0], auSum[1], auSum[2], auSum[3], auSum[4], auSum[5], auSum[6], auSum[7]);
            eventLog("AUTO TEST: %s", auSummary(auPctRun));   // never re-set standTestPct here: the throttle task would see it
            toast(auResult);
        } else { auState = AU_PAUSE; auT0 = now; }
        break; }
    case AU_PAUSE:
        standCut = true;
        if (now - auT0 >= AUTO_PAUSE_MS) { auRun++; auState = AU_GRIP; auT0 = now; }
        break;
    }
}


// ---- pop detection + saving (loop task) ----
static PopS* popCopy = nullptr; static volatile uint32_t popCopyN = 0; static uint32_t popFileNo = 0;
static char popPath[40];
static void popWriteJob(void*) {                          // runs in the SD writer task
    SD_MMC.mkdir("/spotter/pops");
    File f = SD_MMC.open(popPath, FILE_WRITE);
    if (!f) { eventLog("POP: could not open %s", popPath); popCopyN = 0; return; }
    f.println("ms,pitch_deg,rate_dps,rider_v,dash_v,rpm,phase_a,line_a,brake,gov_cut");
    static char line[96]; uint32_t t0 = popCopy[0].ms; size_t bytes = 0;
    for (uint32_t i = 0; i < popCopyN; i++) {
        const PopS& p = popCopy[i];
        int L = snprintf(line, sizeof(line), "%lu,%.1f,%.1f,%.2f,%.2f,%u,%.1f,%.1f,%u,%u\n", (unsigned long)(p.ms - t0), p.pitch10 / 10.0f, p.rate10 / 10.0f,
                         p.reqMv / 1000.0f, p.outMv / 1000.0f, p.rpm, p.phase10 / 10.0f, p.line10 / 10.0f, p.brake, p.cut);
        bytes += f.write((const uint8_t*)line, L);
    }
    f.close();
    eventLog("POP: saved %s (%lu samples, %u bytes)", popPath, (unsigned long)popCopyN, (unsigned)bytes);
    popCopyN = 0;
}
static void popTick(float pitch) {
    static bool in = false; static uint32_t startW = 0, startMs = 0, lowSince = 0, peakMs = 0, offMs = 0;
    static float peak = 0, maxRate = 0, minRate = 0, offPitch = 0, offRate = 0, reqAtPeak = 0; static bool govActed = false, wasPushing = false;
    if (!popRing) {
        popRing = (PopS*)heap_caps_calloc(POP_RING, sizeof(PopS), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        popCopy = (PopS*)heap_caps_calloc(POP_RING, sizeof(PopS), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!popRing || !popCopy) { eventLog("POP: recorder disabled (no memory)"); return; }
        Preferences pp; pp.begin("pops", true); popFileNo = pp.getULong("n", 0); pp.end();
    }
    if (!popCopy || standAutoRunning() || !isfinite(pitch)) return;
    uint32_t now = millis(), w = popW;
    float rate = govRateDps, out = lastDacV, req = lastReqV;
    if (!in) {
        if (pitch >= POP_START_DEG) {
            in = true; startMs = now; startW = w > POP_PRE ? w - POP_PRE : 0; lowSince = 0;
            peak = pitch; peakMs = now; maxRate = rate; minRate = rate; offMs = 0; govActed = false; wasPushing = out > 1.0f; reqAtPeak = req;
        }
        return;
    }
    if (pitch > peak) { peak = pitch; peakMs = now; reqAtPeak = req; }
    if (rate > maxRate) maxRate = rate;
    if (rate < minRate) minRate = rate;
    if (out < req - 0.05f) govActed = true;
    if (out > 1.0f) wasPushing = true;
    if (!offMs && wasPushing && out < 0.9f && pitch > POP_START_DEG) { offMs = now; offPitch = pitch; offRate = rate; }   // power came off (rider or dash)
    if (pitch < POP_END_DEG) { if (!lowSince) lowSince = now; } else lowSince = 0;
    bool end = (lowSince && now - lowSince >= 500) || now - startMs >= POP_MAX_MS;
    if (!end) return;
    in = false;
    popFileNo++;
    char after[96] = "power never came off";
    if (offMs) snprintf(after, sizeof(after), "power off at %.1f deg rising %.0f deg/s -> kept rising %+.1f deg for %.2f s", offPitch, offRate, peak - offPitch, peakMs > offMs ? (peakMs - offMs) / 1000.0f : 0.0f);
    eventLog("POP %lu (%s): peak %.1f deg %.2f s after 5 deg, max rise %.0f deg/s, max fall %.0f deg/s, %s, rider throttle at peak %.2f V, governor %s",
             (unsigned long)popFileNo, govMode == GOV_MODE_HOLD ? "HOLD" : "LIMIT", peak, (peakMs - startMs) / 1000.0f,
             maxRate, -minRate, after, reqAtPeak, govActed ? "ACTED" : "did not act");
    uint32_t n = w - startW; if (n > POP_RING - 20) { n = POP_RING - 20; startW = w - n; }
    if (popCopyN) { eventLog("POP %lu: not saved to SD (previous pop still being written)", (unsigned long)popFileNo); return; }
    for (uint32_t i = 0; i < n; i++) popCopy[i] = popRing[(startW + i) % POP_RING];
    popCopyN = n;
    snprintf(popPath, sizeof(popPath), "/spotter/pops/pop_%04lu.csv", (unsigned long)popFileNo);
    Preferences pp; pp.begin("pops", false); pp.putULong("n", popFileNo); pp.end();
    if (!logRunInWriter(popWriteJob, nullptr)) { eventLog("POP %lu: SD writer busy, not saved", (unsigned long)popFileNo); popCopyN = 0; }
}

static bool tapRequireLift = false;   // set by one-shot buttons: ignore auto-repeat until finger lifts
// The tap logic below works in the original 640x172 "legacy" coordinates. The 480x320
// UI registers a touch zone for every control (ui.cpp) and uiMapTap() translates a real
// touch into the matching legacy point, so all button behaviour stays exactly the same.
static void handleTap(int16_t tx, int16_t ty);
static void handleTapInner(int16_t tx, int16_t ty);
static void tapAt(int16_t x, int16_t y) {
    int16_t lx, ly;
    if (uiMapTap(currentWindow, x, y, lx, ly)) handleTap(lx, ly);
}
static void handleTap(int16_t tx, int16_t ty) {
    // Navigation zones (v1.3) carry a negative x
    if (tx < 0) {
        if (millis() < tapSuppressUntil) return;
        if (sndCfg.click) audioPlay(SND_CLICK);
        if (tx == NAV_BACK) navBack();
        else if (tx <= NAV_CODE_BASE) navigateTo((ActiveWindow)(NAV_CODE_BASE - tx));
        return;
    }
    handleTapInner(tx, ty);   // legacy button logic
}
static void handleTapInner(int16_t tx, int16_t ty) {
    // Notification pop-up sits above everything: a tap on it only dismisses it
    if (uiPopupHit(tx, ty)) { uiDismissPopup(); tapSuppressUntil = millis() + 400; return; }
    if (millis() < tapSuppressUntil) return;
    if (sndCfg.click) audioPlay(SND_CLICK);

    if (!isPage(currentWindow)) {                   // modal windows: X closes
        if (tx >= 520 && ty <= 55) {
            currentWindow = (currentWindow == WIN_KEYPAD) ? keyReturn : (currentWindow == WIN_PACK ? packReturn
                          : (currentWindow == WIN_PITCH_TUNE ? pitchTuneReturn
                          : (currentWindow == WIN_KEYBOARD ? WIN_PROFILES : WIN_DASHBOARD)));
            return;
        }
    }

    if (currentWindow == WIN_FD_SETTINGS) {
        if (tx == 440 && ty == 40 && selectedFdCategory == CAT_REGEN) {  // REGEN ON / OFF (controller write: 2 taps, stopped, throttle released)
            tapRequireLift = true;
            if (standAutoRunning()) { toast("STOP THE TEST FIRST"); return; }
            toast(fdRegenTap(fd.commsActive && fd.motorRPM == 0, gripSteadyV < 1.0f));
            return;
        }
        if (tx >= FDA_CARD) {                                       // a card: ly = action
            int i = tx - FDA_CARD; if (i < 0 || i >= FD_PARAM_COUNT) return;
            FarDriverParam& P = fdParams[i];
            if (ty == 6) { P.val = fdBase[i]; fdUntouch(i); return; }   // the card's UNDO badge
            if (ty == 1 || ty == 2 || P.type == PT_TOGGLE || P.type == PT_ENUM) fdTouch(i);   // changed by hand (keypad touches on OK)
            if (P.type == PT_TOGGLE) {
                P.val = P.val > 0.5f ? 0.0f : 1.0f;
                if (strcmp(P.key, "auto_lrn") == 0 && P.val > 0.5f) { toastMessage = "AUTO-LEARN STARTED!"; showSaveToast = true; toastTimer = millis(); }
            } else if (P.type == PT_ENUM) {
                int n = (int)P.maxVal + 1, e = (int)lroundf(P.val);
                e = (ty == 1) ? (e + n - 1) % n : (e + 1) % n;      // < previous, > / tap next (wraps)
                P.val = (float)e;
            } else if (ty == 1) fdSetVal(i, P.val - P.step);
            else if (ty == 2) fdSetVal(i, P.val + P.step);
            else if (ty == 3) {
                activeFdParamIdx = i; keyLen = 0; keyBuf[0] = 0; keyTarget = KT_FD_PARAM;
                keyReturn = WIN_FD_SETTINGS; currentWindow = WIN_KEYPAD;
            }
            return;
        }
        if (tx >= FDA_CURVE) {                                      // curve page buttons
            int c = selectedFdCategory, first = fdCatFirst(c);
            if (first < 0) return;
            int i = first + constrain(tx - FDA_CURVE, 0, FD_CURVE_POINTS - 1);
            int dir = (c == CAT_REGEN_CURVE) ? -1 : 1;              // "+" means more effect on both curves
            if (ty == 1) fdSetVal(i, fdParams[i].val - dir);
            else if (ty == 2) fdSetVal(i, fdParams[i].val + dir);
            else if (ty == 3) {
                activeFdParamIdx = i; keyLen = 0; keyBuf[0] = 0; keyTarget = KT_FD_PARAM;
                keyReturn = WIN_FD_SETTINGS; currentWindow = WIN_KEYPAD;
            } else if (ty == 6 || ty == 7) {
                for (int k = 0; k < FD_CURVE_POINTS; k++) fdSetVal(first + k, fdParams[first + k].val + (ty == 7 ? 5 : -5) * dir);
            }
            return;
        }
        if (tx >= FDA_TILE) {
            int t = tx - FDA_TILE;
            if (t == FD_TILE_READ) {                                // copy the controller's values onto the cards
                int n = fdReadAllFromController();
                fdUntouchAll(); fdWriteCancelPlan();
                static char m[32];
                if (n) snprintf(m, sizeof(m), "READ %d VALUES - SAVE TO KEEP", n); else snprintf(m, sizeof(m), "NO CONTROLLER DATA YET");
                toast(m);
            } else if (t == FD_TILE_BACKUP) {
                static char name[40];
                LogStatus ls; logGetStatus(ls);
                if (!ls.sdOk) toast("NO SD CARD");
                else if (fdMemSeenCount() == 0) toast("NO CONTROLLER DATA YET");
                else toast(fdBackupToSd(name, sizeof(name)) ? "BACKUP SAVED TO SD" : "BACKUP FAILED");
            } else { selectedFdCategory = constrain(t, 0, CAT_COUNT - 1); scrollOffsetY = 0; }
            return;
        }
        if (tx >= 520 && ty >= 65) {                                // SAVE (header) — logic in fd_write.cpp (tested on PC)
            const char* t = fdSaveTap(fd.commsActive && fd.motorRPM == 0, gripSteadyV < 1.0f, saveAllFdParams);
            if (t) toast(t);
            return;
        }
        if (tx == 460 && ty == 20 && selectedFdCategory >= 0) {     // UNDO (header): whole tile back to last SAVE
            int f = fdCatFirst(selectedFdCategory), k = fdCatCount(selectedFdCategory), n = 0;
            for (int i = f; f >= 0 && i < f + k; i++) { if (fdEdited(i)) { fdParams[i].val = fdBase[i]; n++; } fdUntouch(i); }
            static char m[24]; snprintf(m, sizeof(m), "UNDID %d CHANGES", n); toast(m);
            return;
        }
        return;
    }

    if (currentWindow == WIN_DASHBOARD) {
        if (tx <= 190 && ty >= 15) { editPitchCut = targetPitchCut; editGovEnabled = wheelieGovEnabled; calStep = 0; pitchTuneReturn = WIN_DASHBOARD; currentWindow = WIN_PITCH_TUNE; return; }
        if (tx > 190 && tx < 350 && ty <= 85) { currentWindow = WIN_MODE_SELECT; return; }
        if (tx >= 400) {
            if (ty < 68) { editPhaseAmps = targetPhaseAmps; currentWindow = WIN_PHASE_TUNE; return; }
            else if (ty >= 68 && ty < 120) { editLineAmps = targetLineAmps; currentWindow = WIN_LINE_TUNE; return; }
            else { editCtrlTemp = targetCtrlTemp; editMtrTemp = targetMtrTemp; currentWindow = WIN_TEMP_TUNE; return; }
        }
    } else if (currentWindow == WIN_WHEELIE) {
        if (tx == 250 && ty == 100) {                                   // AUTO TEST: start / stop the 6-spin sequence
            tapRequireLift = true;
            if (standAutoRunning()) { standAutoStop("stopped by rider"); return; }
            if (govMode != GOV_MODE_LIMIT) return;
            if (throttleBypass || relPitchNow() > STAND_FRONT_UP_DEG) { toast("AUTO TEST: FRONT MUST BE DOWN, NO BYPASS"); return; }
            if (!fd.commsActive) { eventLog("AUTO TEST: refused - controller link off (no rpm)"); toast("NO CONTROLLER LINK: TURN ON CTRL BT (LINK SCREEN) FIRST"); return; }
            standAutoStart(0);
            return;
        }
        if (tx == 250 && (ty == 120 || ty == 140)) {                    // GROUND REGEN (120) / GROUND EASE (140): one run per tap
            tapRequireLift = true;
            if (standAutoRunning()) { standAutoStop("stopped by rider"); return; }
            if (govMode != GOV_MODE_LIMIT) return;
            if (throttleBypass || relPitchNow() > STAND_FRONT_UP_DEG) { toast("GROUND TEST: FRONT MUST BE DOWN, NO BYPASS"); return; }
            if (!fd.commsActive) { eventLog("GROUND TEST: refused - controller link off (no rpm)"); toast("NO CONTROLLER LINK: TURN ON CTRL BT (LINK SCREEN) FIRST"); return; }
            if (fd.motorRPM >= AUTO_STOP_RPM) { toast("GROUND TEST: COME TO A STOP FIRST"); return; }
            if (!standSelGndRpmGet()) { eventLog("GROUND TEST: refused - no plausible wheel settings from the controller (%.4f mph/rpm)", fdMphPerRpm());
                                        toast("GROUND TEST: NO WHEEL SIZE FROM CONTROLLER - CHECK TIRE / RATIO IN THE APP"); return; }
            standAutoStart(ty == 120 ? 1 : 2);
            return;
        }
        if (tx == 250 && ty == 80) {                                    // STAND TEST: OFF -> 25 -> 50 -> 75 -> OFF (LIMIT mode only)
            tapRequireLift = true;
            if (standAutoRunning()) { toast("STOP THE TEST FIRST"); return; }
            if (govMode != GOV_MODE_LIMIT) return;
            standPresetIdx = (standPresetIdx + 1) % (sizeof(STAND_PRESETS) / sizeof(STAND_PRESETS[0]));   // selects only - no power until a run
            { static char m[96]; const StandPreset& P = STAND_PRESETS[standPresetIdx];
              snprintf(m, sizeof(m), "TEST SPEED: HOLD %u RPM (STAND) / %u MPH = %u RPM (GROUND), MAX %u%% THROTTLE", P.standRpm, P.gndMph, (unsigned)standSelGndRpmGet(), P.pct); toast(m); }
            return;
        }
        if (tx >= 240 && tx <= 260 && ty >= 10 && ty <= 70) {           // MODE / HOLD - / HOLD +
            tapRequireLift = true;
            if (ty < 30) {
                if (standAutoRunning()) { toast("STOP THE TEST FIRST"); return; }
                govMode = govMode == GOV_MODE_HOLD ? GOV_MODE_LIMIT : GOV_MODE_HOLD;   // (OBSERVE mode parked for later)
                eventLog("GOV MODE: %s (hold target %.0f deg, cutoff %.0f deg)", govMode == GOV_MODE_HOLD ? "HOLD" : "LIMIT", holdTargetDeg, targetPitchCut);
                toastMessage = govMode == GOV_MODE_HOLD ? "WHEELIE HOLD" : "LIMIT MODE";
            } else if (govMode == GOV_MODE_HOLD) {
                float d = (ty < 50) ? -1.0f : 1.0f;
                holdTargetDeg = constrain(holdTargetDeg + d, HOLD_MIN_DEG, fminf(HOLD_MAX_DEG, targetPitchCut - 3.0f));
                static char hb[24]; snprintf(hb, sizeof(hb), "HOLD AT %.0f DEG", holdTargetDeg); toastMessage = hb;
            }
            savePitchCut(); showSaveToast = true; toastTimer = millis(); return;
        }
        auto nudge = [](float d) { targetPitchCut = constrain(targetPitchCut + d, CUT_MIN, CUT_MAX); editPitchCut = targetPitchCut; cutDirty = true; cutDirtyAt = millis(); };
        if (ty >= 74 && ty <= 114) {
            if (tx >= 466 && tx <= 520) { nudge(-1.0f); return; }
            if (tx >= 522 && tx <= 572) { nudge(+1.0f); return; }
            if (tx >= 574 && tx <= 634) { keyLen = 0; keyBuf[0] = 0; keyTarget = KT_CUT; keyReturn = WIN_WHEELIE; currentWindow = WIN_KEYPAD; return; }
        }
        if (ty >= 114 && tx >= 466) {                    // GOV tap: ON <-> OFF; in BYPASS a tap returns to ON. BYPASS itself = HOLD 3 s
            tapRequireLift = true;
            if (throttleBypass) {                        // leaving bypass: back to governor ON, throttle must be released first
                throttleBypass = false; wheelieGovEnabled = true; guardLatch = true;
                eventLog("BYPASS: off -> dash drives the throttle again (governor ON)");
                toastMessage = "GOV ON - RELEASE THROTTLE";
            } else {
                wheelieGovEnabled = !wheelieGovEnabled;
                toastMessage = wheelieGovEnabled ? "GOVERNOR ON" : "GOVERNOR OFF  (HOLD 3 s = BYPASS)";
            }
            editGovEnabled = wheelieGovEnabled; savePitchCut();
            showSaveToast = true; toastTimer = millis(); return;
        }
        if (tx >= 98 && tx <= 190 && ty >= 114) {        // CALIB: open pitch tune with step 1 armed
            tapRequireLift = true;
            editPitchCut = targetPitchCut; editGovEnabled = wheelieGovEnabled;
            calStep = imuReady ? 1 : 0; pitchTuneReturn = WIN_WHEELIE; currentWindow = WIN_PITCH_TUNE;
            toastMessage = imuReady ? "BIKE LEVEL, THEN TAP" : "IMU NOT FOUND"; showSaveToast = true; toastTimer = millis(); return;
        }
        if (tx <= 96 && ty >= 114) { toastMessage = imuReady ? zeroHandlebarAngle() : "IMU NOT FOUND"; showSaveToast = true; toastTimer = millis(); return; }
    } else if (currentWindow == WIN_PITCH_TUNE) {
        if (ty >= 48 && ty <= 100) {
            if (calStep != 0 && tx < 400) return;               // top row is the calibration guide right now
            if (tx >= 20 && tx <= 130) { tapRequireLift = true; editGovEnabled = !editGovEnabled; return; }
            if (tx >= 140 && tx <= 184) { editPitchCut = constrain(editPitchCut - 1.0f, CUT_MIN, CUT_MAX); return; }
            if (tx >= 278 && tx <= 322) { editPitchCut = constrain(editPitchCut + 1.0f, CUT_MIN, CUT_MAX); return; }
            if (tx >= 332 && tx <= 390) { keyLen = 0; keyBuf[0] = 0; keyTarget = KT_CUT; keyReturn = WIN_PITCH_TUNE; currentWindow = WIN_KEYPAD; return; }
            if (tx >= 400 && tx <= 610) {
                tapRequireLift = true;
                targetPitchCut = editPitchCut; wheelieGovEnabled = editGovEnabled;
                savePitchCut(); toastMessage = wheelieGovEnabled ? "GOVERNOR ON & SAVED" : "SAVED - GOVERNOR OFF"; showSaveToast = true; toastTimer = millis(); return;
            }
        }
        if (ty >= 104 && ty <= 156) {
            if (tx >= 20 && tx <= 210) {
                tapRequireLift = true;                   // one action per finger press (no auto-repeat)
                if (!imuReady) { toastMessage = "IMU NOT FOUND"; showSaveToast = true; toastTimer = millis(); return; }
                if (calStep == 0) {                      // tap 1: arm step 1, sample nothing yet
                    calStep = 1; calDoneAt = 0;
                    toastMessage = "STEP 1: BIKE LEVEL, THEN TAP";
                } else {
                    toastMessage = calibrateStep();      // tap 2: level  |  tap 3: wheelie
                }
                showSaveToast = true; toastTimer = millis(); return;
            }
            if (tx >= 220 && tx <= 310) {
                tapRequireLift = true;
                if (calStep != 0) { calStep = 0; toastMessage = "CALIBRATION CANCELLED"; showSaveToast = true; toastTimer = millis(); return; }
                toastMessage = imuReady ? zeroHandlebarAngle() : "IMU NOT FOUND"; showSaveToast = true; toastTimer = millis(); return;
            }
            if (tx >= 512 && tx <= 620) {
                tapRequireLift = true;                   // auto-repeat used to flip it twice
                if (angleSourceState() != 0 || calStep != 0) return;   // button hidden: only for an uncalibrated dash sensor
                if (pitchCalibrated) {                   // 3D: direction comes from CALIBRATE; a flip would
                    pitchSign = 1.0f;                    // make the governor blind to real wheelies
                    toastMessage = "NOT NEEDED: 3D CAL SETS DIRECTION"; showSaveToast = true; toastTimer = millis(); return;
                }
                pitchSign = -pitchSign;
                prefs.begin("gov", false); prefs.putFloat("psign", pitchSign); prefs.end();
                toastMessage = "TILT DIRECTION FLIPPED"; showSaveToast = true; toastTimer = millis(); return;
            }
        }
    } else if (currentWindow == WIN_KEYPAD) {
        if (ty >= 58 && ty <= 160) {
            if (tx >= 540 && tx <= 620) {
                if (keyLen > 0) {
                    float v = atof(keyBuf);
                    if (keyTarget == KT_PHASE) editPhaseAmps = (uint16_t)constrain((int)(v + 0.5f), PHASE_MIN_A, PHASE_MAX_A);
                    else if (keyTarget == KT_LINE) editLineAmps = (uint16_t)constrain((int)(v + 0.5f), LINE_MIN_A, LINE_MAX_A);
                    else if (keyTarget == KT_FD_PARAM && activeFdParamIdx >= 0) { fdSetVal(activeFdParamIdx, v); fdTouch(activeFdParamIdx); }   // snapped to the card's step
                    else editPitchCut = constrain(v, CUT_MIN, CUT_MAX);

                    if (keyTarget == KT_CUT && keyReturn == WIN_WHEELIE) {
                        targetPitchCut = editPitchCut; savePitchCut(); toastMessage = "ANGLE SAVED"; showSaveToast = true; toastTimer = millis();
                    }
                }
                currentWindow = keyReturn; return;
            }
            int col = (tx - 20) / 86, row = (ty - 58) / 54;
            if (tx >= 20 && col >= 0 && col < 6 && row >= 0 && row < 2 && ((tx - 20) % 86) < 80) {
                char k = KEYPAD_KEYS[row * 6 + col];
                if (k == '<') { if (keyLen) keyBuf[--keyLen] = 0; }
                else if (keyLen < 5) {
                    bool hasDot = strchr(keyBuf, '.') != nullptr;
                    if (!(k == '.' && (hasDot || keyLen == 0))) { keyBuf[keyLen++] = k; keyBuf[keyLen] = 0; }
                }
            }
        }
    } else if (currentWindow == WIN_PHASE_TUNE) {
        if (tx >= 20 && tx <= 170 && ty >= 56 && ty <= 150) { keyLen = 0; keyBuf[0] = 0; keyTarget = KT_PHASE; keyReturn = WIN_PHASE_TUNE; currentWindow = WIN_KEYPAD; return; }
        if (ty >= 106 && ty <= 144 && tx >= 175 && tx < 415) {
            int presetIndex = (tx - 175) / 60; const uint16_t presets[] = {150, 200, 250, 300};
            if (presetIndex >= 0 && presetIndex < 4) editPhaseAmps = presets[presetIndex]; return;
        }
        if (tx >= 430 && tx <= 605 && ty >= 55 && ty <= 101) {
            targetPhaseAmps = editPhaseAmps;            // dash alert target only (old code wrote this into card 0 = Position Sensor)
            prefs.begin("fd_cfg", false); prefs.putUShort("phase", targetPhaseAmps); prefs.end();
            toastMessage = "SAVED ON DASH ONLY"; showSaveToast = true; toastTimer = millis(); currentWindow = WIN_DASHBOARD; return;
        }
        if (tx >= 430 && tx <= 605 && ty >= 108 && ty <= 144) { editPhaseAmps = targetPhaseAmps; currentWindow = WIN_DASHBOARD; return; }
    } else if (currentWindow == WIN_LINE_TUNE) {
        if (tx >= 20 && tx <= 170 && ty >= 56 && ty <= 150) { keyLen = 0; keyBuf[0] = 0; keyTarget = KT_LINE; keyReturn = WIN_LINE_TUNE; currentWindow = WIN_KEYPAD; return; }
        if (ty >= 106 && ty <= 144 && tx >= 175 && tx < 415) {
            int presetIndex = (tx - 175) / 60; const uint16_t presets[] = {60, 90, 120, 150};
            if (presetIndex >= 0 && presetIndex < 4) editLineAmps = presets[presetIndex]; return;
        }
        if (tx >= 430 && tx <= 605 && ty >= 55 && ty <= 101) {
            targetLineAmps = editLineAmps;              // dash alert target only (old code wrote this into card 1 = Motor Temp Sensor)
            prefs.begin("fd_cfg", false); prefs.putUShort("line", targetLineAmps); prefs.end();
            toastMessage = "SAVED ON DASH ONLY"; showSaveToast = true; toastTimer = millis(); currentWindow = WIN_DASHBOARD; return;
        }
        if (tx >= 430 && tx <= 605 && ty >= 108 && ty <= 144) { editLineAmps = targetLineAmps; currentWindow = WIN_DASHBOARD; return; }
    } else if (currentWindow == WIN_MODE_SELECT) {
        if (ty >= 52 && ty <= 150 && tx >= 25 && tx < 625) {
            uint8_t mode = (tx - 25) / 120;
            if (mode <= 4) {
                fd.modeCode = mode; prefs.begin("fd_cfg", false); prefs.putUChar("mode", mode); prefs.end();
                currentWindow = WIN_DASHBOARD;   // display only; gear comes from the controller
            }
            return;
        }
    } else if (currentWindow == WIN_TEMP_TUNE) {
        static const int8_t STEPS[4] = {-5, -1, 1, 5}; int bi = -1;
        if (tx >= 240 && tx <= 450) { int c = (tx - 240) / 54; if (c >= 0 && c < 4 && ((tx - 240) % 54) < 48) bi = c; }
        if (bi >= 0 && ty >= 50 && ty <= 98) { editCtrlTemp = (uint8_t)constrain((int)editCtrlTemp + STEPS[bi], TEMP_MIN_F, TEMP_MAX_F); return; }
        if (bi >= 0 && ty >= 104 && ty <= 152) { editMtrTemp = (uint8_t)constrain((int)editMtrTemp + STEPS[bi], TEMP_MIN_F, TEMP_MAX_F); return; }
        if (tx >= 470 && tx <= 610 && ty >= 50 && ty <= 152) {
            targetCtrlTemp = editCtrlTemp; targetMtrTemp = editMtrTemp;
            for (int i = 0; i < FD_PARAM_COUNT; i++) {
                if (strcmp(fdParams[i].key, "ctrl_maxf") == 0) fdParams[i].val = targetCtrlTemp;
                if (strcmp(fdParams[i].key, "mtr_maxf") == 0) fdParams[i].val = targetMtrTemp;
            }
            prefs.begin("fd_cfg", false); prefs.putUChar("ctrl_f", targetCtrlTemp); prefs.putUChar("mtr_f", targetMtrTemp); prefs.end();
            toastMessage = "TEMP ALERTS SAVED ON DASH"; showSaveToast = true; toastTimer = millis(); currentWindow = WIN_DASHBOARD; return;
        }
    } else if (currentWindow == WIN_MUSIC) {
        if (ty >= 4 && ty <= 82) {
            if (tx >= 414 && tx < 487) { phoneCommand(PC_PREV); return; }
            if (tx >= 487 && tx < 567) { phoneCommand(PC_PLAY_PAUSE); return; }
            if (tx >= 567)             { phoneCommand(PC_NEXT); return; }
        }
        if (ty >= 84 && ty <= 150) {
            if (tx >= 414 && tx < 525) { phoneCommand(PC_VOL_DOWN); return; }
            if (tx >= 525)             { phoneCommand(PC_VOL_UP); return; }
        }
    } else if (currentWindow == WIN_LINK) {
        if (tx == 690 && ty == 10 && bleLockedOut) { toast("BLUETOOTH OFF: LOW MEMORY. RESTART THE DASH"); return; }
        if (tx == 690 && ty == 10) {                         // controller Bluetooth on/off
            fdBleSetEnabled(!fdBleEnabled());
            toastMessage = fdBleEnabled() ? "CONTROLLER BT ON" : "CONTROLLER BT OFF"; showSaveToast = true; toastTimer = millis(); return;
        }
        if (tx == 690 && ty == 30) {                         // forget the remembered controller
            fdBleForget();
            toastMessage = "CONTROLLER FORGOTTEN - PAIRING NEXT ONE FOUND"; showSaveToast = true; toastTimer = millis(); return;
        }
        if (ty >= 98 && ty <= 158) {
            if (tx >= 12 && tx < 109) {
                if (bleLockedOut) { toast("BLUETOOTH OFF: LOW MEMORY. RESTART THE DASH"); return; }
                btEnabled = !btEnabled; phoneSetEnabled(btEnabled); savePhonePrefs();
                toastMessage = btEnabled ? "BLUETOOTH ON" : "BLUETOOTH OFF"; showSaveToast = true; toastTimer = millis(); return;
            }
            if (tx >= 109 && tx < 205) { linkShowPairHelp = !linkShowPairHelp; return; }
            if (tx >= 205 && tx < 306) {
                phoneForget();
                toastMessage = "PHONE FORGOTTEN"; showSaveToast = true; toastTimer = millis(); return;
            }
        }
        if (tx >= 318 && ty >= 120) { notifHoldWhileRiding = !notifHoldWhileRiding; savePhonePrefs(); return; }
    } else if (currentWindow == WIN_TRAINER) {
        if (ty >= 104 && ty <= 162) {
            float lo = trainer.lowDeg, hi = trainer.highDeg;
            float hiMax = wheelieGovEnabled ? targetPitchCut : CUT_MAX;
            if      (tx >= 12  && tx <= 62)  lo = fmaxf(3.0f, lo - 1.0f);
            else if (tx >= 104 && tx <= 155) lo = fminf(hi - 2.0f, lo + 1.0f);
            else if (tx >= 156 && tx <= 206) hi = fmaxf(lo + 2.0f, hi - 1.0f);
            else if (tx >= 248 && tx <= 300) hi = fminf(hiMax, hi + 1.0f);
            else if (tx >= 490) { trainerResetSession(); toastMessage = "SESSION RESET"; showSaveToast = true; toastTimer = millis(); return; }
            else return;
            trainerSetBand(lo, hi); return;
        }
    } else if (currentWindow == WIN_ENERGY) {
        if (tx >= 214 && tx <= 430 && ty >= 120) {
            navigateTo(WIN_PACK); return;
        }
    } else if (currentWindow == WIN_PACK) {
        if (ty >= 50 && ty <= 98) {
            if (tx >= 256 && tx <= 310) { editPackSeries = max(7, editPackSeries - 1); return; }
            if (tx >= 312 && tx <= 366) { editPackSeries = min(30, editPackSeries + 1); return; }
        }
        if (ty >= 104 && ty <= 152) {
            if (tx >= 256 && tx <= 310) { editPackAh = fmaxf(5.0f, editPackAh - 1.0f); return; }
            if (tx >= 312 && tx <= 366) { editPackAh = fminf(200.0f, editPackAh + 1.0f); return; }
        }
        if (tx >= 536 && ty >= 50 && ty <= 152) {
            packSet(editPackSeries, editPackAh);
            toastMessage = "PACK SAVED"; showSaveToast = true; toastTimer = millis(); currentWindow = packReturn; return;
        }
    } else if (currentWindow == WIN_TRIP) {
        LogStatus ls; logGetStatus(ls);
        if (tx >= 436 && ty >= 26 && ty <= 80) {
            if (!ls.sdOk) { toastMessage = "NO SD CARD"; showSaveToast = true; toastTimer = millis(); return; }
            if (ls.active) logStop(); else logStart(false);
            return;
        }
        if (ty >= 112) {
            if (tx >= 436 && tx < 533) { logSetAuto(!ls.autoOn); return; }
            if (tx >= 533) {
                if (millis() < tripResetArmUntil) { rideResetTrip(); tripResetArmUntil = 0; toastMessage = "TRIP RESET"; showSaveToast = true; toastTimer = millis(); }
                else tripResetArmUntil = millis() + 3000;
                return;
            }
        }
    } else if (currentWindow == WIN_PROFILES) {
        if (tx == 600 && ty == 20) {                                // SAVE AS...
            kbMode = 1; kbBuf[0] = 0; tapRequireLift = true; currentWindow = WIN_KEYBOARD; return;
        }
        if (tx == 100) {                                            // confirm box
            if (ty == 10) { profConfirm = 0; return; }
            if (ty == 11 && profSel >= 0 && profSel < profCount) {
                if (profConfirm == 1) toast(profLoad(profSel) ? "LOADED - OPEN PARAMETERS, SAVE TO KEEP" : "LOAD FAILED");
                else if (profConfirm == 2) { toast(profDelete(profSel) ? "PROFILE DELETED" : "DELETE FAILED"); profScan(); }
                profConfirm = 0;
            }
            return;
        }
        if (tx >= 200) {
            int j = tx - 200; if (j < 0 || j >= profCount) return;
            if (ty == 1) { profSel = j; profConfirm = 1; }
            else if (ty == 2 && !profList[j].locked) {
                kbMode = 2; kbRenameIdx = j; strncpy(kbBuf, profList[j].name, PROF_NAME_LEN - 1); kbBuf[PROF_NAME_LEN - 1] = 0;
                tapRequireLift = true; currentWindow = WIN_KEYBOARD;
            } else if (ty == 3 && !profList[j].locked) { profSel = j; profConfirm = 2; }
        }
        return;
    } else if (currentWindow == WIN_KEYBOARD) {
        if (ty != 900) return;
        int len = strlen(kbBuf);
        if (tx == 8) { if (len) kbBuf[len - 1] = 0; return; }
        if (tx == 13) {                                             // OK
            tapRequireLift = true;
            if (!profNameOk(kbBuf)) { toast(len ? "NAME NOT ALLOWED" : "TYPE A NAME"); return; }
            LogStatus ls; logGetStatus(ls);
            if (!ls.sdOk) { toast("NO SD CARD"); return; }
            bool ok = (kbMode == 2) ? profRename(kbRenameIdx, kbBuf) : profSave(kbBuf);
            toast(ok ? (kbMode == 2 ? "PROFILE RENAMED" : "PROFILE SAVED") : (kbMode == 2 ? "NAME TAKEN OR FAILED" : "SAVE FAILED"));
            if (ok) { profScan(); currentWindow = WIN_PROFILES; }
            return;
        }
        if (len < PROF_NAME_LEN - 1 && tx >= 32 && tx < 127) { kbBuf[len] = (char)tx; kbBuf[len + 1] = 0; tapRequireLift = true; }
        return;
    } else if (currentWindow == WIN_SDCARD) {
        LogStatus ls; logGetStatus(ls);
        if (ty == 10) { sdConfirm = 0; return; }
        if (ty == 11) {
            if (sdConfirm == 1) {
                int n = sdDeleteRideLogs();
                if (n < 0) snprintf(sdMsg, sizeof(sdMsg), "Stop the ride log first");
                else snprintf(sdMsg, sizeof(sdMsg), "Deleted %d ride logs", n);
            } else if (sdConfirm == 2) {
                toast("FORMATTING...");
                snprintf(sdMsg, sizeof(sdMsg), "%s", sdFormat() ? "Card formatted (FAT32)" : "Format failed - check the card");
            }
            sdConfirm = 0; sdGetInfo(sdInfo); return;
        }
        if (ty == 1) {
            if (!sdInfo.ok) snprintf(sdMsg, sizeof(sdMsg), "No card");
            else if (ls.active) snprintf(sdMsg, sizeof(sdMsg), "Stop the ride log first");
            else sdConfirm = 1;
        } else if (ty == 2) {
            static char name[40];
            if (!sdInfo.ok) snprintf(sdMsg, sizeof(sdMsg), "No card");
            else if (fdMemSeenCount() == 0) snprintf(sdMsg, sizeof(sdMsg), "No controller data yet - connect the comm cable");
            else if (fdBackupToSd(name, sizeof(name))) snprintf(sdMsg, sizeof(sdMsg), "Saved %s", name);
            else snprintf(sdMsg, sizeof(sdMsg), "Backup failed");
            sdGetInfo(sdInfo);
        } else if (ty == 3) {
            snprintf(sdMsg, sizeof(sdMsg), ls.active ? "Stop the ride log first" : "Hold FORMAT for 3 seconds");
        }
        return;
    } else if (currentWindow == WIN_SETTINGS) {
        if (tx >= 500 && ty <= 40) { cycleScreenMode(); return; }
    } else if (currentWindow == WIN_SOUND) {
        if (tx <= 256 && ty >= 98) {
            if (tx < 89)        sndCfg.volume = sndCfg.volume >= 10 ? sndCfg.volume - 10 : 0;
            else if (tx < 173) { audioPlay(SND_TEST); return; }
            else                sndCfg.volume = min(100, sndCfg.volume + 10);
            audioApplyVolume(); soundSave(); audioPlay(SND_TICK); return;
        }
        if (tx >= 268 && ty >= 28 && ty <= 162) {
            int c = tx >= 450 ? 1 : 0, r = constrain((ty - 30) / 42, 0, 2);
            bool* f[6] = { &sndCfg.govAlert, &sndCfg.trainer, &sndCfg.overheat, &sndCfg.lowBatt, &sndCfg.notif, &sndCfg.click };
            bool& v = *f[r * 2 + c];
            v = !v; soundSave();
            if (v) audioPlay(SND_TICK);
            return;
        }
    }
}

static bool forceRender = false;   // load a new screen on this loop pass (after a swipe)

// v1.3 swipes: dash <-> big speed, tab pairs flip, swipe right = BACK elsewhere.
// Returns true if the swipe did something.
static bool doSwipe(bool left) {
    ActiveWindow w = currentWindow;
    if (w == WIN_FD_SETTINGS) return false;                       // list screen: sideways drags are ignored
    if (w == WIN_DASHBOARD) { navigateTo(WIN_SIMPLE); return true; }
    if (w == WIN_SIMPLE)    { navBack(); return true; }
    if (left) {
        if (w == WIN_WHEELIE || w == WIN_ENERGY) { navigateTo(tabSibling(w)); return true; }
        return false;
    }
    if (w == WIN_TRAINER || w == WIN_TRIP) { navigateTo(tabSibling(w)); return true; }
    navBack(); return true;
}

void processTouchEvents() {
    static bool down = false, needRelease = false, fdDrag = false, sdHoldFired = false;
    static uint8_t govHold = 0;                           // 0 none, 1 holding GOV (no tap on release), 2 fired
    static int16_t sx = 0, sy = 0, lx = 0, ly = 0;
    static unsigned long downAt = 0, lastSeen = 0, lastRepeat = 0;

    int16_t tx = 0, ty = 0;
    bool touching = getTouchPoint(tx, ty);
    unsigned long now = millis();
    if (touching) lastSeen = now;
    bool lifted = !touching && (now - lastSeen > 30);      // finger-up debounce (was 60 ms)

    bool onSwipeable = isPage(currentWindow);

    if (!onSwipeable) {
        down = false;
        if (tapRequireLift) { if (lifted) tapRequireLift = false; return; }   // wait for finger up
        if (touching && now - lastRepeat >= 220) {
            lastRepeat = now; tapAt(tx, ty);
            if (isPage(currentWindow)) needRelease = true;   // back on a page: wait for finger lift
        }
        return;
    }

    if (needRelease) {
        down = false; if (lifted) needRelease = false; return;
    }

    if (touching) {
        if (!down) {
            down = true; sx = tx; sy = ty; lx = tx; ly = ty; downAt = now; sdHoldFired = false; govHold = 0;
            // parameter screen: a finger on a slider or curve bar edits instead of scrolling
            fdDrag = (currentWindow == WIN_FD_SETTINGS) && !uiPopupActive() && uiFdDragBegin(tx, ty);
        } else if (fdDrag) {
            uiFdDragMove(tx, ty); lx = tx; ly = ty;
        } else if (currentWindow == WIN_WHEELIE && !throttleBypass && govHold != 2 && abs(tx - sx) < 30 && abs(ty - sy) < 30 &&
                   now - downAt >= 600 && [&]{ int16_t gx, gy; return uiMapTap(WIN_WHEELIE, sx, sy, gx, gy) && gy >= 114 && gx >= 466; }()) {
            // BYPASS is hold-to-arm (3 s on GOV) so a stray tap can never drop the governor out
            uint32_t held = now - downAt;
            if (govHold == 0) { govHold = 1; toastMessage = "KEEP HOLDING FOR BYPASS..."; showSaveToast = true; toastTimer = millis(); }
            if (held >= 3000) {
                govHold = 2; throttleBypass = true; wheelieGovEnabled = false; editGovEnabled = false; savePitchCut();
                eventLog("BYPASS: on (held GOV 3 s) -> relay off, stock throttle straight to controller (no governor)");
                toastMessage = "BYPASS: STOCK THROTTLE, NO GOVERNOR"; showSaveToast = true; toastTimer = millis();
                down = false; needRelease = true;
            }
            lx = tx; ly = ty;
        } else if (currentWindow == WIN_SDCARD && !sdHoldFired && uiSdFormatHit(sx, sy) &&
                   abs(tx - sx) < 30 && abs(ty - sy) < 30) {
            // FORMAT is hold-to-arm: 3 s on the button, then the ERASE EVERYTHING? box
            LogStatus ls; logGetStatus(ls);
            uint32_t held = now - downAt;
            if (ls.active) { snprintf(sdMsg, sizeof(sdMsg), "Stop the ride log first"); sdHoldPct = 0; }
            else sdHoldPct = held >= 3000 ? 100 : (uint8_t)(held / 30);
            if (held >= 3000 && !ls.active) {
                sdHoldFired = true; sdHoldPct = 0; sdGetInfo(sdInfo); sdConfirm = 2;
                down = false; needRelease = true;
            }
            lx = tx; ly = ty;
        } else {
            if ((currentWindow == WIN_FD_SETTINGS && uiFdListArea(tx, ty)) ||
                (currentWindow == WIN_PROFILES && uiProfListArea(tx, ty))) {
                int dy = ly - ty; if (abs(dy) >= 2) scrollOffsetY = constrain(scrollOffsetY + dy, 0, maxScrollOffset);
            }
            lx = tx; ly = ty;
            // Swipe fires WHILE the finger is still moving (no waiting for lift): 40 px sideways, mostly horizontal
            int dx = lx - sx, dy = ly - sy;
            if (abs(dx) >= 40 && abs(dx) > 2 * abs(dy) && (now - downAt) < 1200) {
                if (doSwipe(dx < 0)) forceRender = true;    // load the new page on this loop pass
                down = false; needRelease = true;            // one action per swipe
            }
        }
        return;
    }

    if (down && lifted) {
        down = false;
        if (sdHoldPct) { sdHoldPct = 0; return; }                  // let go of FORMAT before 3 s: nothing
        if (govHold) { govHold = 0; toastMessage = "BYPASS CANCELLED"; showSaveToast = true; toastTimer = millis(); return; }  // let go of GOV early: no change
        if (fdDrag) { fdDrag = false; uiFdDragEnd(); return; }
        int dx = lx - sx, dy = ly - sy;
        if (abs(dx) < 30 && abs(dy) < 30) tapAt(sx, sy);
    }
}

void setup() {
    // Waveshare's factory firmware restarts once after a cold power-on: the ST7796 on this
    // board does not always initialise on the very first boot.
    if (esp_reset_reason() == ESP_RST_POWERON) esp_restart();

    // Big allocations prefer PSRAM so Bluetooth can't starve the internal RAM the safety tasks need
    heap_caps_malloc_extmem_enable(128);
    Serial.begin(115200);
    esp_log_level_set("i2c.master", ESP_LOG_NONE);        // module not connected = expected NACKs

    pinMode(RELAY_EN_PIN, OUTPUT);
    relaySet(false);                                      // stock throttle until the DAC is proven
    // FIRST THING after any reset (incl. a crash mid-ride): DAC to idle, then relay ON = the bike is
    // HELD AT IDLE through the whole boot (~9 s) instead of passing the raw twist to the controller.
    DacWire.begin(DAC_I2C_SDA, DAC_I2C_SCL, DAC_I2C_HZ);
    DacWire.setTimeOut(20);
    dacSafeInit();
    if (dacOk) { guardLatch = true; relaySet(true); }
    for (uint32_t t0 = millis(); !Serial && millis() - t0 < 2500; ) delay(10);   // let the monitor attach (throttle already safe)
    delay(200);
    pinMode(UNLOCK_PIN, OUTPUT);
    digitalWrite(UNLOCK_PIN, LOW);
    pinMode(THROTTLE_IN_PIN, INPUT);
    analogRead(THROTTLE_IN_PIN);                          // attaches the pin to ADC2 first (core 3.x needs this)
    analogSetPinAttenuation(THROTTLE_IN_PIN, ADC_11db);   // 0 - ~3.1 V input range
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
    Serial1.begin(FARDRIVER_BAUD, SERIAL_8N1, FARDRIVER_RX_PIN, FARDRIVER_TX_PIN);
    Serial2.setRxBufferSize(512);
    Serial2.begin(FRAME_BAUD, SERIAL_8N1, FRAME_RX_PIN, -1);   // frame sensor (RX only)
    gpio_pullup_en((gpio_num_t)FRAME_RX_PIN);            // idle-high when nothing is plugged in (keeps the UART mux)
    fdProtoBegin();

    // (DAC already pulled to idle + relay held at the top of setup())
    Wire.begin(BOARD_I2C_SDA, BOARD_I2C_SCL, 400000);
    Wire.setTimeOut(15);                                  // noisy touch/IMU read must not stall the loop
    initBoardHardware();

    bool lcdOk = lcdInit();                               // esp_lcd, exactly like the factory firmware
    Serial.printf("[boot] lcd init %s\n", lcdOk ? "OK" : "FAILED");
    lcdFill(0x0000);                                      // clear leftover pixels BEFORE the backlight shows them
    setBacklight(true);
    {
        esp_reset_reason_t rr = esp_reset_reason();
        const char* why = rr == ESP_RST_PANIC ? "PANIC/CRASH" : rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT ? "WATCHDOG" :
                          rr == ESP_RST_BROWNOUT ? "BROWNOUT" : rr == ESP_RST_POWERON ? "power on" : "other";
        char b[40]; snprintf(b, sizeof(b), "reset: %s", why); bootStep(b);
        Serial.printf("[boot] PSRAM %s, size %u\n", psramFound() ? "found" : "MISSING", (unsigned)ESP.getPsramSize());
    }
    bootStep("display ok");

    initLvgl();   // LVGL display driver -> partial SPI flush
    bootStep("lvgl init");
    uiInit();     // build every screen once (widgets live in PSRAM)
    bootStep("ui built");

    prefs.begin("gov", true);
    pitchOffset    = prefs.getFloat("off1d", 0.0f);   // new key: old wrong-sign offset ignored
    pitchSign      = prefs.getFloat("psign", 1.0f) < 0 ? -1.0f : 1.0f;
    targetPitchCut = constrain(prefs.getFloat("cut_ang", 26.0f), CUT_MIN, CUT_MAX);
    wheelieGovEnabled = prefs.getBool("enabled", false);
    govMode = prefs.getUChar("mode", GOV_MODE_LIMIT) == GOV_MODE_HOLD ? GOV_MODE_HOLD : GOV_MODE_LIMIT;
    holdTargetDeg = constrain(prefs.getFloat("hold_deg", 15.0f), HOLD_MIN_DEG, HOLD_MAX_DEG);
    currentWindow = WIN_DASHBOARD;   // v1.3: always start on the home dash
    screenMode  = prefs.getUChar("scr_mode", SCR_AUTO) % SCR_MODE_COUNT;
    flipRefSign = prefs.getFloat("scr_ref", 1.0f) < 0 ? -1.0f : 1.0f;
    
    pitchCalibrated = prefs.getBool("cal", false);
    if (pitchCalibrated) {
        if (prefs.getBytes("g0", g0, sizeof(g0)) != sizeof(g0) ||
            prefs.getBytes("nax", nAx, sizeof(nAx)) != sizeof(nAx)) {
            pitchCalibrated = false;
        }
    }
    if (pitchCalibrated) pitchSign = 1.0f;               // FLIP is a 1D-only tool
    if (!pitchCalibrated || prefs.getBytes("g0cal", g0cal, sizeof(g0cal)) != sizeof(g0cal))
        for (int i = 0; i < 3; i++) g0cal[i] = g0[i];     // older calibration: use the saved level
    extCalibrated = prefs.getBool("xcal", false) &&
                    prefs.getBytes("xg0", extG0, sizeof(extG0)) == sizeof(extG0) &&
                    prefs.getBytes("xnax", extNAx, sizeof(extNAx)) == sizeof(extNAx);
    bootCalXcal = prefs.getBool("xcal", false);
    bootCalG0n = prefs.getBytes("xg0", extG0, sizeof(extG0)) ; bootCalNaxN = prefs.getBytes("xnax", extNAx, sizeof(extNAx));
    if (!extCalibrated || prefs.getBytes("xg0c", extG0cal, sizeof(extG0cal)) != sizeof(extG0cal))
        for (int i = 0; i < 3; i++) extG0cal[i] = extG0[i];
    prefs.end();

    prefs.begin("fd_cfg", true);
    targetPhaseAmps = prefs.getUShort("phase", 240);
    targetLineAmps  = prefs.getUShort("line", 110);
    targetCtrlTemp  = prefs.getUChar("ctrl_f", 167);
    targetMtrTemp   = prefs.getUChar("mtr_f", 203);
    fd.modeCode     = prefs.getUChar("mode", 2);
    prefs.end();

    fdIndexInit();
    fdMirrorInit();
    loadAllFdParams();
    { Preferences pp; pp.begin("regen", true); uint8_t md = pp.getUChar("mode", 0xFF); pp.end();
      fdRegenSetRemembered(md); }                             // regen mode from before the last REGEN OFF (ignored if none)
    dacSafeInit();            // re-check with the saved th_start value

    prefs.begin("phone", true);
    btEnabled            = prefs.getBool("bt_en", true);
    notifHoldWhileRiding = prefs.getBool("hold", true);
    prefs.end();
    // (Bluetooth is started at the END of setup(), after the throttle/safety tasks have their memory)

    audioBegin();            // ES8311 speaker (amp enabled via IO expander in initBoardHardware)
    bootStep(audioOk() ? "speaker ok" : "speaker FAIL");
    clockBegin();            // PCF85063 -> system time
    rideBegin();             // trip / odometer / trainer / pack settings
    bootStep("clock+ride");
    logBegin();              // microSD ride logger
    logNvsStats("BOOT");
    fdParamsMigrate();       // one-time: ~170 parameter keys -> one record (frees the settings memory)
    if (extCalibrated) {
        eventLog("FRAME SENSOR: calibration loaded from settings memory");
        LogStatus ls; logGetStatus(ls);
        if (ls.sdOk && !SD_MMC.exists(EXTCAL_PATH)) extCalSave();     // make the SD backup once
    } else if (extCalLoadSd()) {
        extCalibrated = true;
        eventLog("FRAME SENSOR: calibration NOT in settings memory (xcal=%d, %u/%u bytes) -> loaded from SD backup",
                 (int)bootCalXcal, (unsigned)bootCalG0n, (unsigned)bootCalNaxN);
        extCalSave();                                                   // try to put it back
    } else {
        eventLog("FRAME SENSOR: NO calibration found (settings memory: xcal=%d, %u/%u bytes; no SD backup) -> calibrate",
                 (int)bootCalXcal, (unsigned)bootCalG0n, (unsigned)bootCalNaxN);
    }
    bootStep("sd card");

    editPhaseAmps   = targetPhaseAmps;
    editLineAmps    = targetLineAmps;
    editCtrlTemp    = targetCtrlTemp;
    editMtrTemp     = targetMtrTemp;
    editPitchCut    = targetPitchCut;
    editGovEnabled  = wheelieGovEnabled;

    if (qmi.begin(Wire, QMI8658_H_SLAVE_ADDRESS, -1, -1) ||
        qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, -1, -1)) {
        qmi.configAccelerometer(SensorQMI8658::ACC_RANGE_4G, SensorQMI8658::ACC_ODR_1000Hz, SensorQMI8658::LPF_MODE_0);
        qmi.configGyroscope(SensorQMI8658::GYR_RANGE_1024DPS, SensorQMI8658::GYR_ODR_896_8Hz, SensorQMI8658::LPF_MODE_3);
        qmi.enableGyroscope();
        qmi.enableAccelerometer();
        imuReady = true;
        delay(50);
        gyroMeasureBias(150);                             // dash boots with the bike parked
        if (qmi.getAccelerometer(acc.x, acc.y, acc.z)) intPitch = calculateInstantPitch();
        xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 8, nullptr, 0);
    }

    imuResync = true;                                     // imuTask snaps to the current angle
    lastMicros = micros();
    bootStep(imuReady ? "imu ok -> run" : "imu FAIL -> run");

    // ---- REDLINE LABS / SPOTTER splash (DAC already held at idle by dacSafeInit) ----
    uiShowSplash();
    if (audioOk()) audioPlay(SND_NEW_BEST);
    unsigned long splashStart = millis();
    while (millis() - splashStart < 2600) {
        lv_timer_handler();
        fdProtoTick();                       // start talking to the controller meanwhile
        delay(5);
    }
    Serial.printf("[boot] splash done: %u LVGL flushes (0 = LVGL never drew)\n", (unsigned)lvFlushCount);
    uiEndSplash();
    {
        esp_reset_reason_t rr = esp_reset_reason();
        static char wdtMsg[64];
        bool wdt = rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT;
        if (crumbMagic != 0x5EED5EED) { crumbMagic = 0x5EED5EED; crumbCount = 0; crumbStage = 0; crumbGuard = 0; }
        uint32_t st = crumbStage < sizeof(CRUMB_NAMES) / sizeof(CRUMB_NAMES[0]) ? crumbStage : 0;
        if (wdt) crumbCount++; else if (rr != ESP_RST_BROWNOUT && rr != ESP_RST_PANIC) crumbCount = 0;
        snprintf(wdtMsg, sizeof(wdtMsg), "FREEZE IN %s (x%u)", CRUMB_NAMES[st], (unsigned)crumbCount);
        crumbStage = 0;
        const char* msg = rr == ESP_RST_BROWNOUT ? "RECOVERED: POWER DIP (BROWNOUT)" :
                          (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT) ? wdtMsg :
                          rr == ESP_RST_PANIC ? "RECOVERED: CRASH" : nullptr;
        const char* rs = rr == ESP_RST_POWERON ? "power on" : rr == ESP_RST_SW ? "software restart" : rr == ESP_RST_BROWNOUT ? "BROWNOUT (power dip)" :
                         wdt ? "WATCHDOG (freeze)" : rr == ESP_RST_PANIC ? "CRASH" : rr == ESP_RST_EXT ? "reset pin" : rr == ESP_RST_DEEPSLEEP ? "deep sleep" : "other";
        eventLog("BOOT: ---- dash started, last reset = %s%s%s ----", rs, wdt ? ", froze in " : "", wdt ? CRUMB_NAMES[st] : "");
        if (wdt) eventLog("BOOT: watchdog type = %s, safety guard %s before the reset", rr == ESP_RST_TASK_WDT ? "TASK (main loop stuck, other core alive)" :
                          rr == ESP_RST_INT_WDT ? "INTERRUPT (whole chip stuck: power/noise glitch likely)" : "OTHER",
                          crumbGuard == 1 ? "HAD dropped the relay" : "did NOT get to run");
        if (rr == ESP_RST_SW && crumbGuard == 2) eventLog("BOOT: restarted on purpose because the screen link was stuck");
        crumbGuard = 0;
        eventLog("BOOT: DAC %s at 0x%02X, relay %s", dacOk ? "found" : "NOT found", dacAddr, dacOk ? "armed" : "off (stock throttle)");
        if (msg) { toastMessage = msg; showSaveToast = true; toastTimer = millis(); }
    }
    xTaskCreatePinnedToCore(touchTask, "touch", 3072, nullptr, 7, nullptr, 0);
    touchTaskRunning = true;
    startSafetyWatchdogs();
    logHeap("BOOT: before Bluetooth");
    phoneBegin(btEnabled);   // BLE: Chronos (Android) + ANCS/AMS (iPhone); worker task on core 0
    logHeap("BOOT: after phone Bluetooth");
    fdBleBegin();            // BLE: FarDriver controller (read-only telemetry); own task on core 0
    bootStep("bluetooth");
    logHeap("BOOT: after controller Bluetooth");
    memoryGuardCheck();
}

void loop() {
    {   // 2-second heartbeat for bring-up: page, LVGL flushes, last drawn area, pitch, touch
        static uint32_t hb = 0;
        if (millis() - hb > 2000) {
            hb = millis();
            Serial.printf("[run] page %d  flushes %u  last area %d,%d-%d,%d  pitch %.1f  touch %d,%d\n",
                (int)currentWindow, (unsigned)lvFlushCount, lvLastArea.x1, lvLastArea.y1, lvLastArea.x2, lvLastArea.y2,
                pitchAngle, lastTouchX, lastTouchY);
        }
    }
    CRUMB(1); processTouchEvents();
    if (cutDirty && millis() - cutDirtyAt > 1500) {
        cutDirty = false; savePitchCut();
        toastMessage = "ANGLE SAVED"; showSaveToast = true; toastTimer = millis();
    }

    static unsigned long bootPressStart = 0;
    static bool tareCompleted = false;
    float holdSecs = 0.0f; bool isZeroing = false;

    if (digitalRead(BOOT_BUTTON_PIN) == LOW) {
        if (bootPressStart == 0) bootPressStart = millis();
        unsigned long dur = millis() - bootPressStart;
        holdSecs = dur / 1000.0f;
        if (!tareCompleted && dur >= 2000) { 
            isZeroing = true;
            toastMessage = imuReady ? zeroHandlebarAngle() : "IMU NOT FOUND"; showSaveToast = true; toastTimer = millis();
            tareCompleted = true;
        }
    } else { bootPressStart = 0; tareCompleted = false; }

    CRUMB(2);
    if (imuReady) updateScreenFlip();                    // angle itself is computed in imuTask
    imuServiceLoop();
    float relativePitch = relPitchNow();                 // + = wheelie direction (frame sensor if present)
    frameLinkTick();
    {   // frame sensor health + cross-check log (dash IMU vs frame sensor)
        static uint32_t lastChk = 0, disagreeSince = 0, lastDisLog = 0, lastStatLog = 0, statBad = 0;
        static bool wasFresh = false;
        uint32_t now = millis();
        if (extSeen && now - lastChk > 100) {
            lastChk = now;
            bool fresh = now - extLastMs < FRAME_STALE_MS;
            if (fresh != wasFresh) { eventLog(fresh ? "FRAME SENSOR: sending again" : "FRAME SENSOR: LOST (no valid packets %u ms)", (unsigned)(now - extLastMs)); wasFresh = fresh; }
            if (fresh && extCalibrated && pitchCalibrated) {
                float d = fabsf(relativePitch - intPitch);
                if (d > 15.0f) { if (!disagreeSince) disagreeSince = now; } else disagreeSince = 0;
                if (disagreeSince && now - disagreeSince > 1000 && now - lastDisLog > 10000) {
                    lastDisLog = now;
                    eventLog("CROSS-CHECK: frame %.1f deg vs dash IMU %.1f deg for >1 s (logged only)", relativePitch, intPitch);
                }
            }
            uint32_t bad = extBadSum + extJumps;
            if (bad != statBad && now - lastStatLog > 10000) {
                lastStatLog = now; statBad = bad;
                eventLog("FRAME SENSOR: %u packets ok, %u bad checksum, %u impossible jumps, %u sequence breaks",
                         (unsigned)extPkts, (unsigned)extBadSum, (unsigned)extJumps, (unsigned)extSeqBreaks);
            }
        }
    }
    CRUMB(11); rideUpdate(relativePitch);                    // trainer, trip, energy, alert beeps

    // Throttle + governor now run in their own task (throttleTask, 100 Hz) so screen drawing can
    // never delay them. They used to run here and stalled 150-250 ms whenever the wheelie screen
    // redrew the tilting rider during a wheelie - exactly when the governor needed to be fastest.

    CRUMB(4); fdProtoTick();                             // real FarDriver frames (wire + Bluetooth)
    fdWriteTick(fd.commsActive && fd.motorRPM == 0, gripSteadyV < 1.0f);   // guarded register writes (idle unless SAVE x2)
    if (fdWriteTakeStatusChange()) toast(fdWriteStatus());
    { uint8_t md; if (fdRegenTakeRemembered(md)) {                     // REGEN OFF succeeded: keep the old mode for REGEN ON
        Preferences pp; pp.begin("regen", false); pp.putUChar("mode", md); pp.end(); } }
    if (standAutoRunning() && currentWindow != WIN_WHEELIE) standAutoStop("left the screen");
    if (standTestPct && !standAutoRunning()) { standCut = true; standTestPct = 0; guardLatch = true; }   // never armed without a run
    standAutoTick();
    popTick(relPitchNow());
    if (standTestOffMsg) { standTestOffMsg = false; toast("STAND TEST OFF"); }
    {   static uint32_t sdWarnMs = 0;                     // SD card not writing / missing: say so on screen every 30 s
        LogStatus lsd; logGetStatus(lsd);
        if ((!lsd.sdOk || logSdWriteBad()) && millis() > 15000 && millis() - sdWarnMs > 30000) {
            sdWarnMs = millis(); toast(!lsd.sdOk ? "NO SD CARD - NOTHING IS BEING LOGGED" : "SD CARD NOT WRITING - CHECK / RE-SEAT THE CARD");
        } }
    if (memoryGuardRequest) { memoryGuardRequest = false; memoryGuardCheck(); }
    { static uint32_t offT = 0; if (govOffline && millis() - offT > 8000) { offT = millis(); toast("GOVERNOR OFFLINE - THROTTLE LOCKED. RESTART THE DASH"); } }
    CRUMB(10); profTick();                                          // saves the ORIGINAL profile once everything is read

    // Controller Throttle High above what the DAC can output -> rider never gets full throttle
    static bool thWarned = false;
    if (fdCfg.throttleSeen && !thWarned && fdCfg.thHighV > DAC_MAX_OUT_V + 0.05f) {
        thWarned = true;
        toastMessage = "CONTROLLER THROTTLE HIGH ABOVE DAC RANGE"; showSaveToast = true; toastTimer = millis();
    }

    {   static bool lastComm = false;
        if (fd.commsActive != lastComm) {
            lastComm = fd.commsActive;
            eventLog(lastComm ? "COMM: controller talking (%.1f V)" : "COMM: controller went silent (last %.1f V)", fd.batteryVoltage);
        }
    }
    if (!fd.commsActive) updateDemoSweep();

    // ---- Phone link: service BLE + feed pop-ups ----
    CRUMB(5); phoneLoop();
    {
        static PhoneNotif pending; static bool hasPending = false;
        if (!hasPending && phonePopNotif(pending)) hasPending = true;
        bool riding = notifHoldWhileRiding && fd.vehicleSpeed > NOTIF_HOLD_MPH;
        if (hasPending && !riding && !uiPopupActive()) {
            uiShowNotif(pending); hasPending = false;
            if (sndCfg.notif) audioPlay(SND_NOTIF);
        }
        static unsigned long lastRing = 0;
        PhoneStatus ps; phoneGetStatus(ps);
        if (ps.ringing && sndCfg.notif && millis() - lastRing > 1800) { audioPlay(SND_RING); lastRing = millis(); }
        if (phoneTakeTimeSync()) clockSaveToRtc();
    }
    CRUMB(6); clockTick();
    CRUMB(7); logTick(relativePitch, wheelieGovEnabled && relativePitch >= targetPitchCut, lastThrottleV, lastDacV);

    static unsigned long lastRender = 0;
    if (forceRender || millis() - lastRender > 33) {     // ~30 Hz value updates (was 20 Hz)
        forceRender = false;
        lastRender = millis();
        CRUMB(8); uiUpdate(relativePitch, holdSecs, isZeroing);   // push live values into LVGL widgets
    }
    if (lvStuckFrames && millis() - lvStuckSince > 1500) {
        // Screen DMA never came back: the throttle still works (this loop is alive), but the
        // picture is frozen. Log it, drop to stock throttle, and restart cleanly.
        eventLog("LCD: screen transfer stuck %u ms -> clean restart (relay OFF first)", (unsigned)(millis() - lvStuckSince));
        relaySet(false);
        crumbGuard = 2;
        delay(400);                                       // let the SD writer save the line
        esp_restart();
    }
    CRUMB(9); lv_timer_handler();                        // LVGL redraws only dirty areas
    delay(2);
}
