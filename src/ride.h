// ============================================================================
// ride.h — wheelie trainer, trip summary, energy / range, alert triggers
// Pure data + logic; the UI only reads these structs.
// ============================================================================
#pragma once
#include <stdint.h>

struct PackCfg {
    uint8_t series = 13;          // cells in series (13S = 48 V nominal)
    float   ah     = 30.0f;       // pack capacity
    float   fullV  = 0;           // v1.3: custom full / empty pack voltage (0 = from cell count)
    float   emptyV = 0;
};

struct TripStats {
    uint32_t rideMs          = 0;     // time moving (> 1 mph)
    float    distMi          = 0;
    float    topMph          = 0;
    float    whUsed          = 0;
    float    longestWheelieS = 0;
    float    maxAngle        = 0;
    float    maxPhaseA       = 0;
};

enum TrainerZone : uint8_t { TZ_LOW = 0, TZ_IN, TZ_HIGH, TZ_CUT };

struct TrainerStats {
    bool     up      = false;     // front wheel currently up
    float    curS    = 0;         // current wheelie duration
    float    lastS   = 0;
    float    bestS   = 0;         // all-time best (saved)
    uint16_t count   = 0;         // wheelies this session
    float    zoneS   = 0;         // seconds spent in the sweet spot this session
    uint8_t  zone    = TZ_LOW;
    float    lowDeg  = 15.0f;     // sweet-spot band (saved)
    float    highDeg = 25.0f;
    uint32_t newBestUntil = 0;    // millis() until which "NEW BEST!" shows
};

struct EnergyLive {
    float powerW      = 0;
    float whPerMiLive = -1;       // rolling 30 s (-1 = not enough data)
    float whPerMiAvg  = -1;       // trip average (-1 = < 0.2 mi)
    float rangeMi     = -1;
    float soc         = 0;        // 0..1
    float restV       = 0;        // voltage with no load
    float sagV        = 0;
    float packWh      = 0;
};

#define VHIST_N 120               // 60 s of pack voltage @ 2 Hz
extern PackCfg      pack;
extern TripStats    trip;
extern float        odoMi;
extern TrainerStats trainer;
extern EnergyLive   energy;
extern float        vHist[VHIST_N];
extern uint16_t     vHistCount;   // valid samples (oldest first in vHist[0..count-1])

float packSoc(float volts);                 // 0..1 from pack voltage + pack config
float packFullV();
float packEmptyV();

#ifdef ARDUINO
void rideBegin();                           // load saved trip / odo / trainer / pack
void rideUpdate(float relPitch);            // call every loop()
void rideResetTrip();
void trainerResetSession();
void trainerSetBand(float lo, float hi);
void packSet(uint8_t series, float ah);     // also resets full/empty voltage to the cell-count default
void packSetVolts(float fullV, float emptyV); // custom full / empty pack voltage (FarDriver BATT tab)
#endif
