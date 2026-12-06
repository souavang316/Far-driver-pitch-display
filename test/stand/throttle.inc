void readThrottleAndDriveDAC(float relativePitch) {
    // Factory-calibrated reading (raw/4095*3.3 is off by up to ~0.2 V on the S3), noise-proofed.
    // The frame sensor's 3 Mbaud SH-2 data couples into the grip wire in the bundle: on the bench (BYPASS,
    // 2026-12-04) the grip read up to +0.7 V spikes, 11 per 30 s with the sensor sending, 2 tiny ones with
    // it silenced, and with the relay on every spike reached the controller as a motor twitch.
    // 1) GRIP_ADC_N samples spread over ~0.6 ms (longer than one sensor packet burst), median: a spike that
    //    lands on a few samples is ignored.
    // 2) the reading may only RISE to a value also seen on the previous run (min of the two, 10 ms): one
    //    bad run can't open the throttle; a drop / release still acts at once.
    float readVoltage;
    {
        int mv[GRIP_ADC_N];
        for (int i = 0; i < GRIP_ADC_N; i++) {
            if (i) delayMicroseconds(GRIP_ADC_GAP_US);
            int v = analogReadMilliVolts(THROTTLE_IN_PIN), k = i;
            while (k > 0 && mv[k - 1] > v) { mv[k] = mv[k - 1]; k--; }   // insertion sort
            mv[k] = v;
        }
        float med = mv[GRIP_ADC_N / 2] / 1000.0f;
        static float prevMed = 0.0f;
        readVoltage = fminf(med, prevMed);
        prevMed = med;
        float rawV = mv[GRIP_ADC_N - 1] / 1000.0f * ((THROTTLE_DIV_TOP_OHMS + THROTTLE_DIV_BOT_OHMS) / THROTTLE_DIV_BOT_OHMS);
        if (rawV > dbgGripRawMaxV) dbgGripRawMaxV = rawV;        // diagnostic only: what the spikes would have been
    }

    // Undo the divider: 10k/22k -> x1.4545
    float throttleVoltage = readVoltage * ((THROTTLE_DIV_TOP_OHMS + THROTTLE_DIV_BOT_OHMS) / THROTTLE_DIV_BOT_OHMS);

    // Re-map the hall range onto the controller's own throttle window (th_start..th_end),
    // capped at what the DAC can output (5 V DAC: stock controller throttle settings work).
    float thStart = thStartVolts();
    float thEnd   = fminf(thEndVolts() - 0.05f, DAC_MAX_OUT_V);   // stay just under Throttle High (no FarDriver throttle error)
    float pos = (throttleVoltage - (HALL_REST_V + HALL_DEADBAND_V)) / (HALL_FULL_V - HALL_REST_V - HALL_DEADBAND_V);
    pos = constrain(pos, 0.0f, 1.0f);
    // Rider's max power (RIDERS): the twist is scaled to it, so the whole grip range still works, and the
    // dash's output is clamped to it at the end (governor, HOLD and tests included). Stock path not covered.
    float pwr = constrain((float)riderPowerPct, (float)RIDER_PWR_MIN, 100.0f) / 100.0f;
    float finalOutputVoltage = (pos <= 0.0f) ? dacIdleVolts() : thStart + pos * pwr * (thEnd - thStart);

    // ---- STAND / GROUND TEST power (timed runs only, see the AUTO TEST sequencer) ----
    // The dash drives the throttle by itself while the rider's grip stays RELEASED. Twisting the grip
    // ends the test (idle until released). Released grip means that even if the relay ever drops, the
    // controller gets the raw grip = idle. Brake lever (controller cut), STOP button, front lift,
    // BYPASS, leaving the screen, 3.2 s hard cap and the 4 min limit all end it too.
    if (standTestPct) {
        const char* why = nullptr;
        if (!isfinite(relativePitch) || relativePitch > (standGroundRun ? GND_FRONT_UP_DEG : STAND_FRONT_UP_DEG)) why = "front lifted";
        else if (millis() - imuBeatMs > IMU_STALE_MS) why = "frame sensor angle lost";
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
        static float prevRel = NAN, rateD = 0.0f, rateG = 0.0f;
        static bool gyroWas = false;
        static uint32_t prevMs = 0;
        static float govPrevOut = 0.0f;
        static bool govRecovering = false;
        uint32_t tnow = millis();
        float dtg = prevMs ? (tnow - prevMs) / 1000.0f : 0.0f;
        prevMs = tnow;
        if (isfinite(relativePitch) && isfinite(prevRel) && dtg > 0.0f && dtg < 0.1f) {
            float r = constrain((relativePitch - prevRel) / dtg, -400.0f, 400.0f);
            rateD += (dtg / (GOV_RATE_TAU_S + dtg)) * (r - rateD);
        } else if (dtg >= 0.1f || !isfinite(relativePitch)) rateD = 0.0f;
        prevRel = relativePitch;
        // Rate source: the gyro, measured directly, once it is proven (govGyroRate); else the angle's rate.
        // Either way the switch is smooth: the gyro filter starts from the angle rate, and falls straight
        // back to the (always running) angle rate if the gyro goes quiet.
        float gyroDps = 0.0f;
        bool useGyro = govGyroRate(gyroDps);
        if (useGyro) {
            if (!gyroWas) rateG = rateD;
            if (dtg > 0.0f && dtg < 0.1f) rateG += (dtg / (GOV_GYRO_TAU_S + dtg)) * (constrain(gyroDps, -400.0f, 400.0f) - rateG);
        }
        gyroWas = useGyro;
        float rateF = useGyro ? rateG : rateD;
        govRateDps = rateF; govRateFromGyro = useGyro;

        float request = finalOutputVoltage;
        static float holdI = HOLD_BASE;
        static bool holdLandRamp = false;
        static bool liftClimb = false;                                     // LIFT is metering the climb (HOLD mode only)
        static bool brakeSoft = false;                                     // HOLD mode: brake seen, power held / coming back gently
        static float brakeRampV = 0.0f;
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
            // LIFT: with the grip past LIFT_REQ, take over as soon as the front is 1 deg up and meter the climb.
            // Measured on the GRIP position, not the request: a capped rider still arms it (the output stays
            // under the hand, so under the cap too).
            if (!holdActive && liftOn && pos >= LIFT_REQ && rel >= LIFT_START_DEG && rel < tgt - LIFT_HANDOVER_DEG && rateF >= LIFT_ARM_DPS) {
                holdActive = true; liftClimb = true; holdI = LIFT_BASE; holdLandRamp = false;
            }
            // LIFT ON + gyro rate: LIFT's rate loop also runs a hold that HOLD's own engage started (part twist)
            if (!holdActive && rel >= engage && reqFrac >= HOLD_EXIT_REQ) { holdActive = true; holdI = HOLD_BASE; if (liftOn && useGyro) liftClimb = true; }
            if (holdActive && reqFrac < HOLD_EXIT_REQ) { holdActive = false; holdLandRamp = false; }   // rolled off: instant re-pop
            float exitDeg = liftClimb ? LIFT_START_DEG - 1.0f : HOLD_EXIT_DEG;                         // a climb starts under HOLD_EXIT_DEG
            if (holdActive && rel < exitDeg) { holdActive = false; holdLandRamp = true; }             // landed with it held: soft return
            if (!holdActive || !liftOn) liftClimb = false;
            // With the gyro rate, LIFT's rate loop holds the angle too (one controller, no handover: ride 85 showed
            // the HOLD PID drifting high and catching the sink late after a perfect climb; sim wobble +/-0.5-0.8 deg
            // vs +/-2-6). Without the gyro the angle-difference rate lags ~0.1 s and the rate loop swings, so the
            // HOLD PID takes over near the target as before. Once handed over it stays HOLD until the pop ends.
            if (liftClimb && !useGyro && rel >= tgt - LIFT_HANDOVER_DEG) liftClimb = false;
            liftClimbing = liftClimb && rel < tgt - LIFT_HANDOVER_DEG;
            liftActive = liftClimb && holdActive;
            if (govPredicted >= targetPitchCut) {
                finalOutputVoltage = dacIdleVolts();                                   // hard cut, always
                holdI = fmaxf(HOLD_I_MIN, holdI - 0.5f * dtg);
            } else if (holdActive && liftClimb) {
                // rise speed wanted: LIFT_K deg/s per degree still to go (fast far below, zero at the target,
                // negative = come back down above it). Without the gyro (climb only) never slower than LIFT_MIN_DPS.
                float rStar = constrain(LIFT_K * (tgt - rel), -LIFT_DOWN_DPS, LIFT_MAX_DPS);
                if (!useGyro) rStar = fmaxf(rStar, LIFT_MIN_DPS);
                float e = rStar - rateF;                                                // + = climbing too slowly
                if (dtg > 0.0f && dtg < 0.1f && !brakeSoft) holdI = constrain(holdI + LIFT_KI * e * dtg, HOLD_I_MIN, HOLD_I_MAX);
                float u = constrain(holdI + LIFT_KR * e, 0.0f, 1.0f);
                float out = (u < 0.02f) ? dacIdleVolts() : thStart + u * span;
                finalOutputVoltage = fminf(out, request);                              // never more than the hand asks
            } else if (holdActive) {
                float err = tgt - rel;
                if (dtg > 0.0f && dtg < 0.1f && !brakeSoft) holdI = constrain(holdI + HOLD_KI * err * dtg, HOLD_I_MIN, HOLD_I_MAX);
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
            // BRAKE: the lever cuts motor power in the controller, but the front falling meanwhile would make
            // LIFT/HOLD wind their base power up -> a surge when the lever is let go with the throttle open.
            // So: no learning while braking or coming back; the dash's own output stays at zero pull while the
            // brake is on (the controller ignores it then anyway; and it covers the ~0.2 s the release takes to
            // reach the dash); after the release power climbs from zero to full over BRAKE_RETURN_S. Ends once
            // HOLD/LIFT/the rider want less than the ramp, or the rider rolls off.
            {
                bool brk = ctrlBrake();
                if (brk) {
                    if (!brakeSoft && (holdActive || reqFrac >= HOLD_EXIT_REQ))
                        eventLog("BRAKE in HOLD%s: at %.1f deg, learning held, power back over %.1f s after release", liftOn ? "/LIFT" : "", rel, BRAKE_RETURN_S);
                    brakeSoft = true; brakeRampV = thStart;
                } else if (brakeSoft && dtg > 0.0f && dtg < 0.1f) brakeRampV += (span / BRAKE_RETURN_S) * dtg;
                if (brakeSoft) {
                    if (finalOutputVoltage > brakeRampV) finalOutputVoltage = brakeRampV;
                    else if (!brk) brakeSoft = false;                                  // caught up: normal from here
                    if (!brk && reqFrac < HOLD_EXIT_REQ) brakeSoft = false;          // rolled off
                }
            }
            govRecovering = false;
        } else if (wheelieGovEnabled) {
            holdActive = false; holdLandRamp = false; liftClimb = false; liftClimbing = false; liftActive = false; brakeSoft = false;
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
            govRecovering = false; holdActive = false; holdLandRamp = false; liftClimb = false; liftClimbing = false; liftActive = false; brakeSoft = false;
            govPredicted = relativePitch;
        }
        // ---- 30 DEG CEILING (always on while the dash drives the throttle: GOV ON or OFF, not BYPASS) ----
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
    bool imuFault = wheelieGovEnabled && (nowMs - imuBeatMs > IMU_STALE_MS || !isfinite(relativePitch));   // frame sensor only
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
        static const char* const why[] = { "OK: throttle live", "THROTTLE SIGNAL TOO HIGH / ADC SATURATED (wiring fault)", "ANGLE NOT TRUSTED (frame sensor missing, not calibrated or not sending)",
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

    finalOutputVoltage = fminf(finalOutputVoltage, thStart + pwr * (thEnd - thStart));   // rider's max power, always
    finalOutputVoltage = fminf(finalOutputVoltage, DAC_MAX_OUT_V);
    lastThrottleV = throttleVoltage; lastDacV = finalOutputVoltage;   // ride log + wheelie page
    if (throttleVoltage > dbgGripMaxV) dbgGripMaxV = throttleVoltage;  // diagnostic only (read + reset by the [thr] print)
    if (finalOutputVoltage > dbgDacMaxV) dbgDacMaxV = finalOutputVoltage;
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

