// fd_params_table.h — FarDriver parameter table DEFINITION (v1.3: full FarDriver app parameter set).
// Include from exactly ONE .cpp (main.cpp).
//
// Pages and names follow the FarDriver PC / phone app ("Fardriver Controller Parameter Description",
// github.com/jackhumbert/fardriver-controllers MANUAL.md): basic motor, throttle, current limit,
// speed gears, energy regeneration, function pins, special features, instruments, tire ratio,
// protection, battery, PID and Factory 2. Values are stored on the dash (NVS "fd_app"); writing them
// to the controller is not enabled yet. Keys must stay <= 15 characters (NVS limit) and must not
// change once released, or saved values are lost.
#pragma once
#include "app_state.h"

// ---- category tiles (order = enum FdCategory) ----
const char* const FD_CAT_NAMES[CAT_COUNT] = {
    "MOTOR", "THROTTLE", "POWER &\nGEARS", "POWER\nCURVE", "REGEN", "REGEN\nCURVE", "FUNCTION\nPINS",
    "FEATURES", "DISPLAY &\nTIRE", "PROTECT", "BATTERY", "PID", "FACTORY 2" };
const char* const FD_CAT_TITLES[CAT_COUNT] = {
    "MOTOR", "THROTTLE", "POWER & GEARS", "POWER CURVE", "REGEN", "REGEN CURVE", "FUNCTION PINS",
    "FEATURES", "DISPLAY & TIRE", "PROTECTION", "BATTERY", "PID", "FACTORY 2" };
const uint32_t FD_CAT_COLORS[CAT_COUNT] = {
    0x22E6FF, 0xFFD60A, 0xFF8A00, 0xFF8A00, 0x39FF6A, 0x39FF6A, 0xB28CFF,
    0xB28CFF, 0x22E6FF, 0xFF3B3B, 0x39FF6A, 0xFFD60A, 0x9AA6B2 };

// ---- option lists ----
static const char* const O_SENSOR[]  = { "120 HALL", "INCR ENC", "INCR 4096", "INCR 8192", "DIFF 2048", "DIFF 4096",
                                         "DIFF 8192", "DIFF 16384", "ABS ENC 13", "ABS ENC 14", "60 HALL" };
static const char* const O_TEMP[]    = { "NONE", "PTC-1000", "NTC-230K", "KTY84-130", "THEORETICAL", "KTY83-122",
                                         "NTC-10K", "NTC-100K" };
static const char* const O_DIR[]     = { "SPROCKET R", "SPROCKET L" };
static const char* const O_FWPROP[]  = { "FAST", "MEDIUM", "SLOW" };
static const char* const O_FWRESP[]  = { "NONE", "1", "2", "3", "4", "5", "6" };
static const char* const O_TRESP[]   = { "LINEAR", "SPORT", "ECONOMY" };
// order = the controller's own pin codes (0..15), so the option index is the raw value
static const char* const O_PIN[]     = { "NC", "PIN24", "PIN15", "PIN5", "PIN17", "PIN14", "PIN3", "PIN8", "PB4",
                                         "INVALID", "PIN2", "PIN18", "PIN9", "PD1", "INVALID 2", "INVALID 3" };
static const char* const O_GEARS[]   = { "HIGH ONLY", "UP/DOWN BTN", "TAP HIGH/LOW", "TAP LOW/MID", "TAP 3 LOW",
                                         "TAP 3 MID", "TAP 3 HIGH", "TAP 4 LOW", "TAP 4 2ND", "TAP 4 3RD", "TAP 4 HIGH",
                                         "TOGGLE 3", "SERIAL", "CAN", "DISABLED" };
static const char* const O_GEARING[] = { "NEUTRAL", "FORWARD", "MODE 2", "LOW / THEFT", "BUTTON HIGH", "BUTTON MID" };
static const char* const O_BRAKE[]   = { "STOP GROUND", "STOP FLOAT", "P + GROUND", "P + FLOAT", "DISABLED" };
static const char* const O_PC13[]    = { "NORMAL", "TRACK" };
static const char* const O_FOLLOW[]  = { "FOLLOW", "OFF", "E-BRAKE", "THROTTLE BRAKE" };
static const char* const O_HDC[]     = { "OFF", "1", "2", "3", "4", "5", "6", "7" };
static const char* const O_SPDWAY[]  = { "PULSE", "ANALOG", "ISO PULSE" };
static const char* const O_UVMODE[]  = { "+2 V", "+4 V", "+8 V", "+12 V", "+16 V", "SOC 5%", "SOC 6%", "SOC 7%",
                                         "SOC 8%", "SOC 9%", "SOC 10%", "SOP (BMS)", "OTHER" };
static const char* const O_TALG[]    = { "50C RANGE", "70C BALANCED", "80C PERFORM" };
static const char* const O_SOCSRC[]  = { "ONE-LINE", "SERIAL", "CAN", "LI-ION", "LEAD ACID", "LIFEPO4" };
static const char* const O_THEFT[]   = { "RESIST", "LOCK MOTOR" };
static const char* const O_TPULSE[]  = { "OFF", "TYPE 1", "TYPE 2", "TYPE 3" };

#define I(k, n, c, v, lo, hi, st, u)       { k, n, c, PT_INT,    v, lo, hi, st, u, nullptr }
#define F(k, n, c, v, lo, hi, st, u)       { k, n, c, PT_FLOAT,  v, lo, hi, st, u, nullptr }
#define T(k, n, c, v)                      { k, n, c, PT_TOGGLE, v, 0, 1, 1, "", nullptr }
#define E(k, n, c, v, opts)                { k, n, c, PT_ENUM,   v, 0, (float)(sizeof(opts) / sizeof(opts[0]) - 1), 1, "", opts }
// curve points: 500 .. 9000 RPM in 500 RPM steps (18 points)
#define PC(r, v) I("pc" #r, "Current Limit " #r " RPM", CAT_PWR_CURVE, v, 0, 100, 1, "%")
#define RC(r, v) I("rc" #r, "Regen " #r " RPM", CAT_REGEN_CURVE, v, -100, 0, 1, "%")

FarDriverParam fdParams[] = {
    // ---------------- MOTOR (basic motor parameters) ----------------
    E("m_sensor",  "Position Sensor",        CAT_MOTOR, 0, O_SENSOR),
    E("m_temp",    "Motor Temp Sensor",      CAT_MOTOR, 6, O_TEMP),
    F("m_phase",   "Phase Shift (Offset)",   CAT_MOTOR, 30, -360, 360, 0.1f, "deg"),
    I("pole_prs",  "Pole Pairs",             CAT_MOTOR, 15, 2, 64, 1, "P"),
    E("m_dir",     "Motor Direction",        CAT_MOTOR, 0, O_DIR),
    I("mtr_rate",  "Rated Speed",            CAT_MOTOR, 4500, 500, 15000, 50, "RPM"),
    F("m_rvolt",   "Rated Voltage",          CAT_MOTOR, 72.0f, 24.0f, 150.0f, 0.1f, "V"),
    I("m_rpow",    "Rated Power",            CAT_MOTOR, 3000, 500, 30000, 100, "W"),
    I("mtr_max",   "Maximum Speed",          CAT_MOTOR, 7000, 1000, 15000, 50, "RPM"),
    I("ph_max",    "Max Phase Current",      CAT_MOTOR, 240, 10, 850, 5, "A"),
    I("line_max",  "Max Line Current",       CAT_MOTOR, 110, 10, 450, 5, "A"),
    I("m_rev",     "Reverse Speed",          CAT_MOTOR, 1000, 100, 5000, 50, "RPM"),
    T("ph_swap",   "Swap Phase Wires",       CAT_MOTOR, 0),
    E("m_fwprop",  "Weak Magnetic Property", CAT_MOTOR, 0, O_FWPROP),
    E("m_fwresp",  "Weak Magnetic Response", CAT_MOTOR, 0, O_FWRESP),
    T("auto_lrn",  "Self-Learning (Tap)",    CAT_MOTOR, 0),

    // ---------------- THROTTLE (acceleration / deceleration, thresholds) ----------------
    F("th_start",  "Throttle Low Threshold", CAT_THROTTLE, 1.15f, 0.5f, 2.5f, 0.05f, "V"),
    F("th_end",    "Throttle High Threshold",CAT_THROTTLE, 3.85f, 2.5f, 4.9f, 0.05f, "V"),
    I("t_accel",   "Acceleration Sensitivity",CAT_THROTTLE, 32, 8, 224, 8, ""),
    I("t_decel",   "Deceleration Sensitivity",CAT_THROTTLE, 32, 16, 224, 8, ""),
    I("t_return",  "Throttle Return",        CAT_THROTTLE, 0, 0, 255, 1, ""),
    E("t_resp",    "Throttle Response",      CAT_THROTTLE, 0, O_TRESP),
    I("t_ecoacc",  "Economic Acceleration",  CAT_THROTTLE, 8, 1, 64, 1, ""),
    I("t_mid",     "Middle Throttle (LQVOL)",CAT_THROTTLE, 0, 0, 4000, 50, "mV"),

    // ---------------- POWER & GEARS (current limit, speed gears, BOOST) ----------------
    I("p_lowline", "Low Gear Line Current",  CAT_POWER, 50, 10, 100, 1, "%"),
    I("p_lowph",   "Low Gear Phase Current", CAT_POWER, 60, 10, 100, 1, "%"),
    I("p_lowspd",  "Low Gear Speed",         CAT_POWER, 3000, 0, 15000, 50, "RPM"),
    I("p_midline", "Mid Gear Line Current",  CAT_POWER, 75, 10, 100, 1, "%"),
    I("p_midph",   "Mid Gear Phase Current", CAT_POWER, 80, 10, 100, 1, "%"),
    I("p_midspd",  "Mid Gear Speed",         CAT_POWER, 4500, 0, 15000, 50, "RPM"),
    I("p_cmline",  "BOOST Max Line Current", CAT_POWER, 120, 10, 450, 5, "A"),
    I("p_cmph",    "BOOST Max Phase Current",CAT_POWER, 280, 10, 850, 5, "A"),
    I("p_bstdur",  "BOOST Duration",         CAT_POWER, 45, 0, 131, 1, "s"),
    I("p_bstcool", "BOOST Cooldown",         CAT_POWER, 90, 0, 131, 1, "s"),
    I("p_ldvol",   "LDVOL",                  CAT_POWER, 900, 200, 900, 10, ""),
    I("p_faif",    "FAIF",                   CAT_POWER, 64, 0, 1023, 1, ""),
    I("p_limrpm",  "Speed Limit RPM",        CAT_POWER, 3000, 0, 15000, 50, "RPM"),

    // ---------------- POWER CURVE (current limit coefficient per RPM) ----------------
    PC(500, 100), PC(1000, 100), PC(1500, 100), PC(2000, 100), PC(2500, 100), PC(3000, 100),
    PC(3500, 100), PC(4000, 100), PC(4500, 100), PC(5000, 100), PC(5500, 95),  PC(6000, 90),
    PC(6500, 85),  PC(7000, 80),  PC(7500, 75),  PC(8000, 70),  PC(8500, 65),  PC(9000, 60),

    // ---------------- REGEN (energy regeneration) ----------------
    I("ebs_amp",   "Brake Current",          CAT_REGEN, 5, 0, 250, 1, "A"),
    I("r_maxbrk",  "Max Brake Current",      CAT_REGEN, 10, 0, 250, 1, "A"),
    I("r_retpt",   "Throttle Return Brake Pt",CAT_REGEN, 0, 0, 9000, 100, "RPM"),

    // ---------------- REGEN CURVE (negative current coefficient per RPM) ----------------
    RC(500, 0),    RC(1000, -10), RC(1500, -15), RC(2000, -20), RC(2500, -20), RC(3000, -20),
    RC(3500, -20), RC(4000, -20), RC(4500, -20), RC(5000, -20), RC(5500, -20), RC(6000, -20),
    RC(6500, -20), RC(7000, -20), RC(7500, -20), RC(8000, -20), RC(8500, -20), RC(9000, -20),

    // ---------------- FUNCTION PINS ----------------
    E("f_boost",   "BOOST Button Pin",       CAT_PINS, 9, O_PIN),
    E("f_cruise",  "Cruise Button Pin",      CAT_PINS, 9, O_PIN),
    E("f_ppos",    "P (Park) Button Pin",    CAT_PINS, 0, O_PIN),
    E("f_fwd",     "Forward Pin",            CAT_PINS, 9, O_PIN),
    E("f_back",    "Reverse Pin",            CAT_PINS, 9, O_PIN),
    E("f_high",    "High Speed Pin",         CAT_PINS, 9, O_PIN),
    E("f_low",     "Low Speed Pin",          CAT_PINS, 9, O_PIN),
    E("f_charge",  "Charging Protect Pin",   CAT_PINS, 9, O_PIN),
    E("f_theft",   "Anti-Theft Pin",         CAT_PINS, 9, O_PIN),
    E("f_seat",    "Seat Switch Pin",        CAT_PINS, 9, O_PIN),
    E("f_limit",   "Speed Limit Pin",        CAT_PINS, 9, O_PIN),
    E("f_volt",    "Voltage Switch Pin",     CAT_PINS, 9, O_PIN),
    E("f_repair",  "One-Touch Repair Pin",   CAT_PINS, 9, O_PIN),

    // ---------------- FEATURES (special features + function switches) ----------------
    E("x_gears",   "Speed Gears",            CAT_FEATURES, 11, O_GEARS),
    E("x_gearing", "Default Gear",           CAT_FEATURES, 1, O_GEARING),
    T("x_lprev",   "Long-Press Reverse",     CAT_FEATURES, 0),
    E("x_brake",   "Brake Mode",             CAT_FEATURES, 0, O_BRAKE),
    E("x_pc13",    "PC13 Response",          CAT_FEATURES, 0, O_PC13),
    T("x_hold",    "Incline Hold",           CAT_FEATURES, 0),
    E("x_follow",  "Follow Mode",            CAT_FEATURES, 2, O_FOLLOW),
    E("x_hdc",     "Hill Descent Control",   CAT_FEATURES, 0, O_HDC),
    T("x_side",    "Side Stand Function",    CAT_FEATURES, 1),
    T("x_seat",    "Seat Switch Function",   CAT_FEATURES, 1),
    T("x_pgear",   "P Gear Function",        CAT_FEATURES, 1),
    T("x_autop",   "Auto Return to P",       CAT_FEATURES, 0),
    T("x_cruise",  "Cruise Control",         CAT_FEATURES, 1),
    T("x_eabs",    "EABS",                   CAT_FEATURES, 1),
    T("x_push",    "Push Assist",            CAT_FEATURES, 1),
    T("x_ftheft",  "Forced Anti-Theft",      CAT_FEATURES, 0),
    T("x_spdalm",  "Speeding Alarm",         CAT_FEATURES, 0),
    T("x_brkpark", "Brake Keeps Park On",    CAT_FEATURES, 0),
    T("x_gearmem", "Gear Memory",            CAT_FEATURES, 1),
    T("x_reverse", "Reverse Function",       CAT_FEATURES, 1),
    T("x_0spd",    "Shift Only at 0 Speed",  CAT_FEATURES, 0),
    T("x_relay",   "Relay Delay 1 s",        CAT_FEATURES, 0),

    // ---------------- DISPLAY & TIRE (instruments, tire ratio) ----------------
    I("d_pulse",   "Speed Pulse",            CAT_DISPLAY, 8, 1, 31, 1, ""),
    I("d_pbase",   "Speed Pulse Base",       CAT_DISPLAY, 40459, 1000, 65535, 1, ""),
    E("d_spdway",  "Speedometer Type",       CAT_DISPLAY, 0, O_SPDWAY),
    I("d_analog",  "Analog Meter Coeff",     CAT_DISPLAY, 128, 0, 255, 1, ""),
    I("d_can",     "CAN Command No.",        CAT_DISPLAY, 60, 0, 99, 1, ""),
    I("d_candly",  "CAN Detect Delay",       CAT_DISPLAY, 150, 0, 2000, 50, "ms"),
    I("d_twidth",  "Tire Width",             CAT_DISPLAY, 120, 50, 400, 5, "mm"),
    I("d_tflat",   "Tire Aspect (Flatness)", CAT_DISPLAY, 70, 20, 120, 5, "%"),
    I("d_rim",     "Rim Size (R)",           CAT_DISPLAY, 12, 8, 24, 1, "in"),
    F("d_ratio",   "Transmission Ratio",     CAT_DISPLAY, 1.0f, 0.1f, 20.0f, 0.1f, ":1"),

    // ---------------- PROTECTION (voltage, temperature, functional) ----------------
    F("hi_volt",   "Over-Voltage Protect",   CAT_PROTECT, 60.0f, 20.0f, 140.0f, 0.5f, "V"),
    F("low_volt",  "Under-Voltage Protect",  CAT_PROTECT, 42.0f, 15.0f, 120.0f, 0.5f, "V"),
    E("pv_mode",   "Under-Voltage Mode",     CAT_PROTECT, 1, O_UVMODE),
    I("ctrl_maxf", "Controller Temp Cutoff", CAT_PROTECT, 167, 120, 230, 5, "F"),
    I("mtr_maxf",  "Motor Temp Cutoff",      CAT_PROTECT, 203, 140, 260, 5, "F"),
    E("pr_talg",   "Temp Control Start",     CAT_PROTECT, 1, O_TALG),
    T("pr_lost",   "Lost Throttle Alarm",    CAT_PROTECT, 1),
    T("pr_plug",   "Throttle Plug Protect",  CAT_PROTECT, 1),
    I("pr_backp",  "Back to P Idle Time",    CAT_PROTECT, 10, 0, 255, 1, "s"),
    I("pr_seatd",  "Seat Switch Delay",      CAT_PROTECT, 1, 0, 10, 1, "s"),
    F("pr_turn",   "Plug Turn Time",         CAT_PROTECT, 5.0f, 0.0f, 25.5f, 0.1f, "s"),
    F("pr_park",   "Parking Time",           CAT_PROTECT, 0.1f, 0.1f, 132.0f, 0.1f, "s"),

    // ---------------- BATTERY (controller battery protection + the dash's pack set-up) ----------------
    I("bat_s",     "Pack Series Cells",      CAT_BATTERY, 13, 7, 30, 1, "S"),
    I("bat_ah",    "Pack Capacity",          CAT_BATTERY, 30, 5, 200, 1, "Ah"),
    F("bat_full",  "Full Charge Voltage",    CAT_BATTERY, 54.6f, 20.0f, 130.0f, 0.1f, "V"),
    F("bat_empty", "Empty (0%) Voltage",     CAT_BATTERY, 42.0f, 15.0f, 120.0f, 0.1f, "V"),
    E("b_src",     "SOC Source",             CAT_BATTERY, 3, O_SOCSRC),
    I("b_zero",    "0% Power Factor",        CAT_BATTERY, 128, 0, 255, 1, ""),
    I("b_full",    "Full Power Factor",      CAT_BATTERY, 128, 0, 255, 1, ""),
    I("b_limst",   "Limit Start Power",      CAT_BATTERY, 30, 0, 100, 1, "%"),
    I("b_limmin",  "Limit Minimum Power",    CAT_BATTERY, 10, 0, 100, 1, "%"),
    I("b_limfac",  "Power Limit Factor",     CAT_BATTERY, 64, 0, 255, 1, ""),
    I("b_turtle",  "Turtle Current Factor",  CAT_BATTERY, 53, 0, 2048, 1, ""),
    I("b_ires",    "Internal Resistance",    CAT_BATTERY, 8, 0, 255, 1, ""),

    // ---------------- PID ----------------
    I("k_an",      "AN (Motor Type)",        CAT_PID, 0, 0, 16, 1, ""),
    I("k_lm",      "LM (Accel Matching)",    CAT_PID, 18, 1, 30, 1, ""),
    I("k_ki0",     "Start KI",               CAT_PID, 4, 1, 32, 1, ""),
    I("k_ki1",     "Mid KI",                 CAT_PID, 8, 1, 32, 1, ""),
    I("k_ki2",     "Max KI",                 CAT_PID, 12, 1, 32, 1, ""),
    I("k_kp0",     "Start KP",               CAT_PID, 40, 10, 320, 10, ""),
    I("k_kp1",     "Mid KP",                 CAT_PID, 80, 10, 320, 10, ""),
    I("k_kp2",     "Max KP",                 CAT_PID, 120, 10, 320, 10, ""),
    I("k_ski",     "Speed Loop SKI",         CAT_PID, 9, 1, 18, 1, ""),
    I("k_skp",     "Speed Loop SKP",         CAT_PID, 10, 5, 20, 1, ""),
    T("k_moe",     "MOE Protection",         CAT_PID, 1),
    I("k_samp",    "Curve Sampling",         CAT_PID, 100, 10, 1000, 10, "ms"),

    // ---------------- FACTORY 2 ----------------
    I("y_gear",    "Front/Rear Gear Ratio",  CAT_FACTORY, 64, 16, 255, 1, ""),
    I("y_fwdrev",  "Fwd/Rev Speed Ratio",    CAT_FACTORY, 64, 0, 255, 1, ""),
    I("y_vsel",    "Voltage Select Factor",  CAT_FACTORY, 128, 0, 255, 1, ""),
    I("y_torque",  "Torque Coefficient",     CAT_FACTORY, 8192, 256, 16384, 256, ""),
    I("y_fwcur",   "Weak Mag Current Coeff", CAT_FACTORY, 64, 48, 80, 1, ""),
    I("y_backac",  "Backward Accel Factor",  CAT_FACTORY, 32, 8, 224, 8, ""),
    I("y_alarm",   "Alarm Delay",            CAT_FACTORY, 500, 0, 2000, 100, "ms"),
    I("y_slow",    "Slow Start",             CAT_FACTORY, 512, 0, 2048, 16, ""),
    I("y_follow",  "Follow Speed",           CAT_FACTORY, 0, 0, 1000, 10, "RPM"),
    E("y_curthf",  "Current Anti-Theft",     CAT_FACTORY, 0, O_THEFT),
    E("y_tpulse",  "Anti-Theft Pulse Type",  CAT_FACTORY, 0, O_TPULSE),
    I("y_revt",    "Reverse Time",           CAT_FACTORY, 36, 2, 48, 1, ""),
    I("y_sdrpm",   "Slow-Down RPM",          CAT_FACTORY, 320, 256, 1024, 16, "RPM"),
    I("y_sdcoef",  "Slow-Down Coefficient",  CAT_FACTORY, 2, 1, 7, 1, ""),
    T("y_deepfw",  "Deep Weak Magnetism",    CAT_FACTORY, 0),
    I("y_slthr",   "Self-Learn Throttle",    CAT_FACTORY, 24, 23, 36, 1, ""),
    I("y_vql",     "Self-Learn VQL",         CAT_FACTORY, 18432, 0, 65535, 1, ""),
    I("y_vqh",     "Self-Learn VQH",         CAT_FACTORY, 24320, 0, 65535, 1, ""),
};
#undef I
#undef F
#undef T
#undef E
#undef PC
#undef RC

const int fdParamCount = sizeof(fdParams) / sizeof(fdParams[0]);
