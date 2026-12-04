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


