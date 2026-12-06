// ============================================================================
// app_state.h — shared types + state between main.cpp (logic/hardware) and
// ui.cpp (LVGL rendering). All variables are DEFINED in main.cpp.
// ============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define RPM_GAUGE_MAX 6500.0f
#define TEMP_MIN_F 100
#define TEMP_MAX_F 250
#define PHASE_MIN_A 10
#define PHASE_MAX_A 850
#define LINE_MIN_A 10
#define LINE_MAX_A 450
#define CUT_MIN 5.0f
#define CUT_MAX 25.0f   // = the 22 deg ceiling (GOV_CEILING_DEG) - 5: a higher cutoff would only be overruled by the ceiling.
                        // Rider set 2026-12-04 (balance point with the rider sat back estimated ~25 deg; was 25)
#define GOV_MODE_LIMIT 0
#define GOV_MODE_HOLD  1
#define HOLD_MIN_DEG 5.0f
#define HOLD_MAX_DEG 20.0f   // HOLD target stays at least 3 deg under the cutoff (CUT_MAX - 3)
// ---- riders (2026-12-04): each has a name, a max power and their own governor settings; last rider is used at boot ----
#define RIDER_N         4
#define RIDER_NAME_LEN  17          // 16 characters + terminator (same rules as profile names)
#define RIDER_PWR_MIN   30          // max power range, % of the dash's full throttle output
#define RIDER_PWR_STEP  10

enum ActiveWindow {
    WIN_FD_SETTINGS = 0,
    WIN_DASHBOARD,
    WIN_SIMPLE,
    WIN_WHEELIE,
    WIN_PHASE_TUNE,
    WIN_LINE_TUNE,
    WIN_MODE_SELECT,
    WIN_TEMP_TUNE,
    WIN_PITCH_TUNE,
    WIN_KEYPAD,
    WIN_MUSIC,            // phone now-playing + remote
    WIN_LINK,             // Bluetooth phone link
    WIN_TRAINER,          // wheelie trainer (sweet-spot band, timer, best)
    WIN_ENERGY,           // power / range / voltage sag
    WIN_TRIP,             // trip summary + SD ride log
    WIN_SOUND,            // speaker volume + alert toggles
    WIN_PACK,             // battery pack editor (modal from ENERGY / SETTINGS)
    WIN_SETTINGS,         // v1.3 settings hub (FarDriver, tilt cal, pack, sound, phone, log, SD card)
    WIN_SDCARD,           // v1.3 SD card: status, delete ride logs, controller backup, format
    WIN_PROFILES,         // v1.3 parameter profiles: ORIGINAL, DASH DEFAULTS, saved profiles
    WIN_KEYBOARD,         // v1.3 on-screen keyboard (profile names)
    WIN_RIDERS,           // rider profiles: name, max power (dash throttle cap), own governor settings
    WIN_TESTS,            // stand / ground / ANGLE TEST buttons (opened from the GOVERNOR page)
    WIN_COUNT
};

struct TelemetryState {
    float batteryVoltage  = 0.0f;
    float phaseAmps       = 0.0f;
    float lineAmps        = 0.0f;
    uint16_t motorRPM     = 0;
    float vehicleSpeed    = 0.0f;
    int8_t controllerTemp = 0;
    int8_t motorTemp      = 0;
    uint8_t modeCode      = 2;
    bool commsActive      = false;
    unsigned long lastPacketTime = 0;
};

enum KeyTarget { KT_CUT = 0, KT_PHASE, KT_LINE, KT_FD_PARAM };

// v1.3: categories follow the FarDriver app's parameter pages (see fd_params_table.h)
enum FdCategory { CAT_MOTOR = 0, CAT_THROTTLE, CAT_POWER, CAT_PWR_CURVE, CAT_REGEN, CAT_REGEN_CURVE, CAT_PINS,
                  CAT_FEATURES, CAT_DISPLAY, CAT_PROTECT, CAT_BATTERY, CAT_PID, CAT_FACTORY, CAT_COUNT };
static inline bool fdCatIsCurve(int c) { return c == CAT_PWR_CURVE || c == CAT_REGEN_CURVE; }
#define FD_CURVE_POINTS 18          // 500 .. 9000 RPM in 500 RPM steps
enum ParamType { PT_INT, PT_FLOAT, PT_TOGGLE, PT_ENUM };

struct FarDriverParam {
    const char* key;
    const char* name;
    FdCategory  category;
    ParamType   type;
    float       val;
    float       minVal;
    float       maxVal;
    float       step;
    const char* unit;
    const char* const* opts;         // PT_ENUM option labels (count = maxVal + 1)
};

extern const int fdParamCount;
#define FD_PARAM_COUNT fdParamCount

static const char KEYPAD_KEYS[12] = {'1','2','3','4','5','6','7','8','9','0','.','<'};

#define FW_VERSION "1.3"
static inline int cToF(int c) { return (c * 9 + (c >= 0 ? 2 : -2)) / 5 + 32; }
static inline uint8_t fToC(int f) { int c = ((f - 32) * 5 + 4) / 9; if (c < 0) c = 0; if (c > 255) c = 255; return (uint8_t)c; }

// ---- State owned by main.cpp ----
extern TelemetryState fd;
extern FarDriverParam fdParams[];
extern const char* const FD_CAT_NAMES[CAT_COUNT];
extern const char* const FD_CAT_TITLES[CAT_COUNT];
extern const uint32_t    FD_CAT_COLORS[CAT_COUNT];
// indices of the parameters other code reads (looked up by key at boot, -1 = missing)
extern int FDI_PH_MAX, FDI_LINE_MAX, FDI_TH_START, FDI_TH_END, FDI_POLES, FDI_CTRL_F, FDI_MTR_F;
int  fdIdx(const char* key);
void fdIndexInit();
static inline float fdVal(int idx, float dflt) { return idx >= 0 ? fdParams[idx].val : dflt; }
void fdSetVal(int idx, float v);       // clamp to range + snap to step
extern float fdBase[];                 // value at the last SAVE: what UNDO restores
static inline bool fdEdited(int i) { return fabsf(fdParams[i].val - fdBase[i]) > fdParams[i].step * 0.5f + 1e-4f; }
int  fdCatEdits(int cat);              // how many settings in a tile differ from the last SAVE
extern int fdCurveSel;                 // selected point on a curve page
// legacy tap codes for the parameter screen (x >= these; see ui.cpp fdMapTap)
#define FDA_TILE  2000
#define FDA_CURVE 2500
#define FDA_CARD  3000
#define FD_TILE_READ   CAT_COUNT        // extra tiles after the 13 categories
#define FD_TILE_BACKUP (CAT_COUNT + 1)
extern ActiveWindow currentWindow;

extern float   pitchAngle;       // frame-sensor angle (the only angle source)
extern uint8_t calStep;

extern uint8_t keyTarget;
extern int     activeFdParamIdx;
extern char    keyBuf[8];
extern uint8_t keyLen;

extern uint16_t targetPhaseAmps, targetLineAmps;
extern uint8_t  targetCtrlTemp, targetMtrTemp;
extern float    targetPitchCut;
extern bool     wheelieGovEnabled;
extern bool     throttleBypass;
extern bool     govOffline;       // throttle control could not start: stock throttle, NO governor (red banner)
extern volatile uint8_t standTestPct;   // STAND TEST fixed-throttle % (0 = off). Wheelie screen only, never on at boot
extern uint8_t  govMode;
extern float    holdTargetDeg;
extern bool     holdActive;
extern uint8_t  holdMaxMph;       // HOLD speed limit (mph, 0 = off), per rider
extern volatile bool holdLetDown; // HOLD letting the front down at the speed limit
extern bool     ceilingCut;
extern char     riderName[RIDER_N][RIDER_NAME_LEN];
extern uint8_t  riderPct[RIDER_N];
extern uint8_t  riderCur;
extern volatile uint8_t riderPowerPct;   // active rider's max power: scales + caps the dash's throttle output
void riderGovSummary(int i, char* out, int n);   // "HOLD 12/17", "LIMIT 12", "GOV OFF"
extern float    govRateDps;   // dash BYPASS: relay off, rider's throttle straight to the controller (not saved; off at boot)

extern uint16_t editPhaseAmps, editLineAmps;
extern uint8_t  editCtrlTemp, editMtrTemp;
extern float    editPitchCut;
extern bool     editGovEnabled;

extern bool          showSaveToast;
extern const char*   toastMessage;
extern unsigned long toastTimer;

extern int16_t       lastTouchX, lastTouchY;
extern unsigned long touchFeedbackTimer;

// ---- Phone link settings (main.cpp) ----
#define NOTIF_HOLD_MPH 5.0f          // pop-ups wait until below this speed when "hold" is on
extern bool btEnabled;
extern bool notifHoldWhileRiding;
extern bool linkShowPairHelp;

// ---- Ride features (main.cpp) ----
extern uint8_t       editPackSeries;
extern float         editPackAh;
extern unsigned long tripResetArmUntil;   // 2-tap confirm for RESET TRIP

// v1.3 navigation: one home dash, sub-screens with a BACK button (no swipe carousel).
// Touch zones pass a negative legacy x to request navigation (see ui.cpp mkHeader / navZone).
#define NAV_BACK       (-50)
#define NAV_CODE_BASE  (-100)          // NAV_TO(w) = NAV_CODE_BASE - w

// Screen orientation (v1.3): AUTO follows the motion sensor, or force one way
enum ScreenMode : uint8_t { SCR_AUTO = 0, SCR_NORMAL, SCR_FLIPPED, SCR_MODE_COUNT };
extern uint8_t screenMode;
extern bool    screenFlipped;              // true = picture and touch turned 180 deg

extern int selectedFdCategory;
extern int scrollOffsetY;
extern int maxScrollOffset;
