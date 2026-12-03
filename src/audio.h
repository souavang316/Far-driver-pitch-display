// ============================================================================
// audio.h — ES8311 speaker + non-blocking beep/alert engine
// Waveshare ESP32-S3-Touch-LCD-3.49 (V2): I2S MCLK 7, BCLK 15, WS 46, DOUT 45
// ============================================================================
#pragma once
#include <stdint.h>

enum Snd : uint8_t {
    SND_CLICK = 0,     // touch click
    SND_ZONE_IN,       // trainer: entered the sweet spot
    SND_TICK,          // trainer: each full second in the zone
    SND_TOO_HIGH,      // trainer: above the sweet spot
    SND_GOV_CUT,       // governor cut throttle
    SND_NEW_BEST,      // trainer: new personal best
    SND_OVERHEAT,      // controller / motor hot
    SND_LOW_BATT,      // pack low
    SND_NOTIF,         // phone notification
    SND_RING,          // incoming call
    SND_TEST,          // test chime
    SND_COUNT
};

struct SoundCfg {
    uint8_t volume   = 70;     // 0..100 (0 = mute)
    bool    govAlert = true;
    bool    trainer  = true;
    bool    overheat = true;
    bool    lowBatt  = true;
    bool    notif    = true;
    bool    click    = false;
};
extern SoundCfg sndCfg;

void audioBegin();               // after Wire.begin() + IO expander init
bool audioOk();                  // codec answered on I2C
void audioPlay(Snd s);           // queue a sound (never blocks)
void audioApplyVolume();         // push sndCfg.volume to the codec
void soundLoad();
void soundSave();
