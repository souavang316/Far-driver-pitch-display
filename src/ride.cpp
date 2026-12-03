// ============================================================================
// ride.cpp — trainer / trip / energy math + sound alert policy
// ============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include "ride.h"
#include "app_state.h"
#include "audio.h"

PackCfg      pack;
TripStats    trip;
float        odoMi = 0;
TrainerStats trainer;
EnergyLive   energy;
float        vHist[VHIST_N];
uint16_t     vHistCount = 0;

#define CELL_FULL  4.20f
#define CELL_EMPTY 3.23f          // 42.0 V on 13S — same as the original SOC formula
#define CELL_NOM   3.70f

#define WHEELIE_START_DEG 6.0f    // must exceed for 150 ms to count as a wheelie
#define WHEELIE_END_DEG   3.0f
#define WHEELIE_DEBOUNCE  150

float packFullV()  { return pack.fullV  > 0 ? pack.fullV  : pack.series * CELL_FULL; }
float packEmptyV() { return pack.emptyV > 0 ? pack.emptyV : pack.series * CELL_EMPTY; }
float packSoc(float v) {
    float f = packFullV(), e = packEmptyV();
    if (f - e < 1.0f) { f = pack.series * CELL_FULL; e = pack.series * CELL_EMPTY; }   // bad custom values
    float s = (v - e) / (f - e);
    return s < 0 ? 0 : (s > 1 ? 1 : s);
}

// ------------------------------------------------------------ persistence ----
static Preferences rp;
static void saveTrip() {
    rp.begin("ride", false);
    rp.putULong("t_ms", trip.rideMs);   rp.putFloat("t_mi", trip.distMi);
    rp.putFloat("t_top", trip.topMph);  rp.putFloat("t_wh", trip.whUsed);
    rp.putFloat("t_lw", trip.longestWheelieS); rp.putFloat("t_ang", trip.maxAngle);
    rp.putFloat("t_ph", trip.maxPhaseA); rp.putFloat("odo", odoMi);
    rp.end();
}

void rideBegin() {
    rp.begin("ride", true);
    trip.rideMs = rp.getULong("t_ms", 0);   trip.distMi = rp.getFloat("t_mi", 0);
    trip.topMph = rp.getFloat("t_top", 0);  trip.whUsed = rp.getFloat("t_wh", 0);
    trip.longestWheelieS = rp.getFloat("t_lw", 0); trip.maxAngle = rp.getFloat("t_ang", 0);
    trip.maxPhaseA = rp.getFloat("t_ph", 0); odoMi = rp.getFloat("odo", 0);
    trainer.bestS   = rp.getFloat("best", 0);
    trainer.lowDeg  = rp.getFloat("z_lo", 15.0f);
    trainer.highDeg = rp.getFloat("z_hi", 25.0f);
    pack.series = rp.getUChar("p_s", 13);
    pack.ah     = rp.getFloat("p_ah", 30.0f);
    pack.fullV  = rp.getFloat("p_vf", 0);
    pack.emptyV = rp.getFloat("p_ve", 0);
    rp.end();
}

void rideResetTrip() { trip = TripStats(); saveTrip(); }
void trainerResetSession() { trainer.count = 0; trainer.zoneS = 0; trainer.lastS = 0; }

void trainerSetBand(float lo, float hi) {
    trainer.lowDeg = lo; trainer.highDeg = hi;
    rp.begin("ride", false); rp.putFloat("z_lo", lo); rp.putFloat("z_hi", hi); rp.end();
}

void packSet(uint8_t s, float ah) {
    pack.series = s; pack.ah = ah; pack.fullV = 0; pack.emptyV = 0;
    rp.begin("ride", false); rp.putUChar("p_s", s); rp.putFloat("p_ah", ah);
    rp.putFloat("p_vf", 0); rp.putFloat("p_ve", 0); rp.end();
}
void packSetVolts(float f, float e) {
    if (f - e < 1.0f) return;                       // full must sit clearly above empty
    pack.fullV = f; pack.emptyV = e;
    rp.begin("ride", false); rp.putFloat("p_vf", f); rp.putFloat("p_ve", e); rp.end();
}

// --------------------------------------------------------------- trainer ----
static void updateTrainer(float p, uint32_t now, float dt) {
    static uint32_t candSince = 0, upSince = 0, lastTick = 0, lastHigh = 0;
    TrainerStats& t = trainer;

    if (!t.up) {
        if (p >= WHEELIE_START_DEG) {
            if (!candSince) candSince = now;
            if (now - candSince >= WHEELIE_DEBOUNCE) { t.up = true; upSince = candSince; lastTick = now; }
        } else candSince = 0;
    } else if (p < WHEELIE_END_DEG) {
        t.up = false; candSince = 0;
        t.lastS = t.curS; t.count++;
        if (t.curS > trip.longestWheelieS) trip.longestWheelieS = t.curS;
        if (t.curS > t.bestS && t.curS >= 1.0f) {
            t.bestS = t.curS; t.newBestUntil = now + 3000;
            rp.begin("ride", false); rp.putFloat("best", t.bestS); rp.end();
            if (sndCfg.trainer) audioPlay(SND_NEW_BEST);
        }
    }
    if (t.up) t.curS = (now - upSince) / 1000.0f;

    uint8_t z = TZ_LOW;
    if (wheelieGovEnabled && p >= targetPitchCut) z = TZ_CUT;
    else if (p > t.highDeg) z = TZ_HIGH;
    else if (p >= t.lowDeg) z = TZ_IN;

    if (t.up && sndCfg.trainer && wheelieGovEnabled) {    // governor OFF = no angle-zone ticks/beeps
        if (z == TZ_IN && t.zone != TZ_IN) { audioPlay(SND_ZONE_IN); lastTick = now; }
        else if (z == TZ_IN && now - lastTick >= 1000) { audioPlay(SND_TICK); lastTick = now; }
        if (z == TZ_HIGH && (t.zone != TZ_HIGH || now - lastHigh >= 700)) { audioPlay(SND_TOO_HIGH); lastHigh = now; }
    }
    if (t.up && z == TZ_IN) t.zoneS += dt;
    if (p > trip.maxAngle && t.up) trip.maxAngle = p;
    t.zone = z;
}

// ------------------------------------------------------------ trip/energy ----
#define BUCKETS 30
static float bWh[BUCKETS], bMi[BUCKETS];
static uint8_t bIdx = 0;

static void updateTrip(uint32_t now, float dtMs) {
    float v = fd.batteryVoltage;
    energy.powerW = v * fd.lineAmps;
    energy.soc    = packSoc(v);
    energy.packWh = pack.series * CELL_NOM * pack.ah;

    if (energy.restV <= 0) energy.restV = v;
    if (fd.lineAmps < 3.0f) energy.restV = 0.9f * energy.restV + 0.1f * v;
    energy.sagV = energy.restV - v > 0 ? energy.restV - v : 0;

    static uint32_t lastHist = 0;
    if (now - lastHist >= 500) {
        lastHist = now;
        if (vHistCount < VHIST_N) vHist[vHistCount++] = v;
        else { memmove(vHist, vHist + 1, (VHIST_N - 1) * sizeof(float)); vHist[VHIST_N - 1] = v; }
    }

    // accumulate only real controller data (never the demo sweep)
    static uint32_t lastBucket = 0, lastSave = 0;
    if (fd.commsActive) {
        float mph = fd.vehicleSpeed;
        float dMi = mph * dtMs / 3600000.0f;
        float dWh = energy.powerW * dtMs / 3600000.0f;
        if (mph > 1.0f) trip.rideMs += (uint32_t)dtMs;
        trip.distMi += dMi; odoMi += dMi; trip.whUsed += dWh;
        if (mph > trip.topMph) trip.topMph = mph;
        if (fd.phaseAmps > trip.maxPhaseA) trip.maxPhaseA = fd.phaseAmps;
        bWh[bIdx] += dWh; bMi[bIdx] += dMi;
        if (now - lastSave > 30000) { lastSave = now; saveTrip(); }
    }
    if (now - lastBucket >= 1000) {
        lastBucket = now;
        bIdx = (bIdx + 1) % BUCKETS; bWh[bIdx] = 0; bMi[bIdx] = 0;
    }
    float sWh = 0, sMi = 0;
    for (int i = 0; i < BUCKETS; i++) { sWh += bWh[i]; sMi += bMi[i]; }
    energy.whPerMiLive = sMi > 0.02f ? sWh / sMi : -1;
    energy.whPerMiAvg  = trip.distMi > 0.2f ? trip.whUsed / trip.distMi : -1;
    float rate = energy.whPerMiAvg > 0 ? energy.whPerMiAvg : energy.whPerMiLive;
    energy.rangeMi = rate > 1.0f ? energy.soc * energy.packWh / rate : -1;
}

// ---------------------------------------------------------------- alerts ----
static void updateAlerts(float p, uint32_t now) {
    static bool wasCut = false;
    static uint32_t lastCut = 0, lastHot = 0, lastLow = 0;
    bool cut = wheelieGovEnabled && p >= targetPitchCut;
    if (cut && !wasCut && sndCfg.govAlert && now - lastCut > 1500) { audioPlay(SND_GOV_CUT); lastCut = now; }
    wasCut = cut;

    if (!fd.commsActive) return;
    bool hot = cToF(fd.controllerTemp) >= (int)targetCtrlTemp - 9 || cToF(fd.motorTemp) >= (int)targetMtrTemp - 18;
    if (hot && sndCfg.overheat && now - lastHot > 20000) { audioPlay(SND_OVERHEAT); lastHot = now; }
    if (energy.soc < 0.20f && sndCfg.lowBatt && now - lastLow > 60000) { audioPlay(SND_LOW_BATT); lastLow = now; }
}

void rideUpdate(float relPitch) {
    static uint32_t last = 0;
    uint32_t now = millis();
    if (last == 0) { last = now; return; }
    uint32_t dtMs = now - last;
    if (dtMs < 20) return;                      // 50 Hz
    last = now;
    updateTrainer(relPitch, now, dtMs / 1000.0f);
    updateTrip(now, (float)dtMs);
    updateAlerts(relPitch, now);
}
