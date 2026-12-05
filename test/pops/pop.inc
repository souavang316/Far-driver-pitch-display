struct PopS { uint32_t ms; int16_t pitch10, rate10; uint16_t reqMv, outMv, rpm; int16_t phase10, line10; uint8_t brake, cut; int16_t sens10; uint8_t gyroAng; };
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
    float sp = sensorPitchNow();                         // the sensor's own angle beside the governor's (gyro) angle
    p.sens10 = isfinite(sp) ? (int16_t)constrain(sp * 10.0f, -32000.0f, 32000.0f) : -32768;
    p.gyroAng = govAngleGyro ? 1 : 0;
    popW = popW + 1;
}
// ---- pop detection + saving (loop task) ----
// All pops of one power-up go into one file, /spotter/pops/session_NNNN.csv, one row per sample;
// the first column is the pop number (the same number as the POP line in events.txt) and ms restarts
// at 0 for each pop. The file is opened, appended and closed per pop, so a power cut can only cost
// the pop being written.
static PopS* popCopy = nullptr; static volatile uint32_t popCopyN = 0; static uint32_t popFileNo = 0, popCopyNo = 0;
static uint32_t popSessNo = 0; static bool popHdrDone = false;
static char popPath[48];
static void popWriteJob(void*) {                          // runs in the SD writer task
    SD_MMC.mkdir("/spotter/pops");
    File f = SD_MMC.open(popPath, popHdrDone ? FILE_APPEND : FILE_WRITE);
    if (!f) { eventLog("POP %lu: could not open %s", (unsigned long)popCopyNo, popPath); popCopyN = 0; return; }
    if (!popHdrDone)
        f.println("pop,ms,pitch_deg,rate_dps,rider_v,dash_v,rpm,phase_a,line_a,brake,gov_cut,sensor_deg,ang_src");   // pitch_deg = governor angle
    static char line[128]; uint32_t t0 = popCopy[0].ms; size_t bytes = 0;
    for (uint32_t i = 0; i < popCopyN; i++) {
        const PopS& p = popCopy[i];
        int L = snprintf(line, sizeof(line), "%lu,%lu,%.1f,%.1f,%.2f,%.2f,%u,%.1f,%.1f,%u,%u,%.1f,%s\n", (unsigned long)popCopyNo, (unsigned long)(p.ms - t0), p.pitch10 / 10.0f, p.rate10 / 10.0f,
                         p.reqMv / 1000.0f, p.outMv / 1000.0f, p.rpm, p.phase10 / 10.0f, p.line10 / 10.0f, p.brake, p.cut,
                         p.sens10 / 10.0f, p.gyroAng ? "G" : "S");
        bytes += f.write((const uint8_t*)line, L);
    }
    f.close();
    popHdrDone = true;
    eventLog("POP %lu: saved to %s (%lu samples, %u bytes)", (unsigned long)popCopyNo, popPath, (unsigned long)popCopyN, (unsigned)bytes);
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
    popCopyN = n; popCopyNo = popFileNo;
    Preferences pp; pp.begin("pops", false); pp.putULong("n", popFileNo);
    if (!popSessNo) {                                       // first pop since power-up: start a session file
        popSessNo = pp.getULong("s", 0) + 1; pp.putULong("s", popSessNo);
        snprintf(popPath, sizeof(popPath), "/spotter/pops/session_%04lu.csv", (unsigned long)popSessNo);
    }
    pp.end();
    if (!logRunInWriter(popWriteJob, nullptr)) { eventLog("POP %lu: SD writer busy, not saved", (unsigned long)popFileNo); popCopyN = 0; }
}

