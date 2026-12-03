// ============================================================================
// audio.cpp — ES8311 DAC (slave, MCLK = 256*fs, 48 kHz, 16-bit I2S) + tone synth
// Register sequence follows Espressif esp_codec_dev es8311 driver (open/config/start).
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <ESP_I2S.h>
#include <Preferences.h>
#include <math.h>
#include "audio.h"

#define I2S_MCLK  12      // ESP32-S3-Touch-LCD-3.5
#define I2S_BCLK  13
#define I2S_WS    15
#define I2S_DOUT  16      // ESP -> ES8311 DSDIN
#define ES8311_ADDR 0x18          // 0x30 >> 1
#define SAMPLE_RATE 48000

SoundCfg sndCfg;
static I2SClass i2s;
static QueueHandle_t sndQ = nullptr;
static bool codecOk = false;

// ------------------------------------------------------------- codec I2C ----
static bool wr(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(ES8311_ADDR); Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
}
static uint8_t rd(uint8_t reg) {
    Wire.beginTransmission(ES8311_ADDR); Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0;
    if (Wire.requestFrom((uint8_t)ES8311_ADDR, (uint8_t)1) != 1) return 0;
    return Wire.read();
}

static bool es8311Init() {
    // open(): noise immunity (written twice, first write can fail) + defaults
    wr(0x44, 0x08);
    if (!wr(0x44, 0x08)) return false;
    wr(0x01, 0x30); wr(0x02, 0x00); wr(0x03, 0x10); wr(0x16, 0x24);
    wr(0x04, 0x10); wr(0x05, 0x00); wr(0x0B, 0x00); wr(0x0C, 0x00);
    wr(0x10, 0x1F); wr(0x11, 0x7F); wr(0x00, 0x80);
    wr(0x00, rd(0x00) & 0xBF);                 // slave mode
    wr(0x01, 0x3F);                            // clocks on, MCLK from pin, not inverted
    wr(0x06, rd(0x06) & ~0x20);                // SCLK not inverted
    wr(0x13, 0x10); wr(0x1B, 0x0A); wr(0x1C, 0x6A);
    wr(0x44, 0x58);                            // internal reference (ADCL + DACR)

    // config_sample(): 48 kHz with 12.288 MHz MCLK  {pre_div 1, x1, adc/dac div 1, ss, lrck 0x00FF, bclk 4, osr 0x10}
    wr(0x02, (rd(0x02) & 0x07));
    wr(0x05, 0x00);
    wr(0x03, (rd(0x03) & 0x80) | 0x10);
    wr(0x04, (rd(0x04) & 0x80) | 0x10);
    wr(0x07, (rd(0x07) & 0xC0) | 0x00);
    wr(0x08, 0xFF);
    wr(0x06, (rd(0x06) & 0xE0) | (4 - 1));

    // I2S normal format, 16-bit
    wr(0x09, (rd(0x09) & 0xFC) | 0x0C);
    wr(0x0A, (rd(0x0A) & 0xFC) | 0x0C);

    // start(): DAC on, ADC off
    wr(0x00, 0x80);
    wr(0x01, 0x3F);
    wr(0x09, rd(0x09) & ~0x40);                // enable DAC serial input
    wr(0x0A, rd(0x0A) | 0x40);                 // disable ADC serial output
    wr(0x17, 0xBF); wr(0x0E, 0x02); wr(0x12, 0x00);
    wr(0x14, 0x1A & ~0x40);                    // analog mic, no PDM
    wr(0x0D, 0x01); wr(0x15, 0x40); wr(0x37, 0x08); wr(0x45, 0x00);
    wr(0x31, rd(0x31) & 0x9F);                 // unmute DAC
    return true;
}

void audioApplyVolume() {
    if (!codecOk) return;
    uint8_t reg = 0;                           // 0x00 = mute
    if (sndCfg.volume > 0) {
        float db = (sndCfg.volume - 100) * 0.4f;            // 100% = 0 dB ... 10% = -36 dB
        int r = 0xBF + (int)lroundf(db * 2.0f);             // 0.5 dB / step, 0xBF = 0 dB
        reg = (uint8_t)constrain(r, 1, 0xBF);
    }
    wr(0x32, reg);
}

// ------------------------------------------------------------- patterns ----
struct Note { uint16_t hz; uint16_t ms; };     // hz 0 = rest
static const Note P_CLICK[]   = { {2400, 12} };
static const Note P_ZONE_IN[] = { {1568, 70}, {2093, 90} };
static const Note P_TICK[]    = { {2093, 35} };
static const Note P_HIGH[]    = { {880, 90}, {0, 50}, {880, 90} };
static const Note P_GOV[]     = { {440, 220}, {0, 40}, {330, 260} };
static const Note P_BEST[]    = { {1047, 90}, {1319, 90}, {1568, 90}, {2093, 220} };
static const Note P_HOT[]     = { {988, 200}, {0, 60}, {740, 320} };
static const Note P_LOWB[]    = { {523, 150}, {0, 80}, {392, 150}, {0, 80}, {262, 320} };
static const Note P_NOTIF[]   = { {1319, 80}, {0, 30}, {1760, 130} };
static const Note P_RING[]    = { {1319, 110}, {1047, 110}, {1319, 110}, {1047, 110} };
static const Note P_TEST[]    = { {523, 120}, {659, 120}, {784, 120}, {1047, 260} };

struct Pattern { const Note* n; uint8_t len; };
#define PAT(a) { a, (uint8_t)(sizeof(a) / sizeof(a[0])) }
static const Pattern PATTERNS[SND_COUNT] = {
    PAT(P_CLICK), PAT(P_ZONE_IN), PAT(P_TICK), PAT(P_HIGH), PAT(P_GOV), PAT(P_BEST),
    PAT(P_HOT), PAT(P_LOWB), PAT(P_NOTIF), PAT(P_RING), PAT(P_TEST)
};

// ------------------------------------------------------------ synthesis ----
#define CHUNK 256                              // stereo frames per write
static int16_t buf[CHUNK * 2];

static void playNote(uint16_t hz, uint16_t ms) {
    const uint32_t total = (uint32_t)SAMPLE_RATE * ms / 1000;
    const uint32_t ramp  = SAMPLE_RATE * 4 / 1000;           // 4 ms fade in/out = no clicks
    const float    step  = 2.0f * (float)M_PI * hz / SAMPLE_RATE;
    float phase = 0;
    for (uint32_t done = 0; done < total; ) {
        uint32_t n = min<uint32_t>(CHUNK, total - done);
        for (uint32_t i = 0; i < n; i++) {
            uint32_t k = done + i;
            float env = 1.0f;
            if (k < ramp) env = (float)k / ramp;
            else if (total - k < ramp) env = (float)(total - k) / ramp;
            float s = 0;
            if (hz) {
                // sine + a little 3rd harmonic: cuts through wind/motor noise better than pure sine
                s = sinf(phase) + 0.25f * sinf(3.0f * phase);
                phase += step; if (phase > 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
            }
            int16_t v = (int16_t)(s * env * 0.62f * 32767.0f);
            buf[2 * i] = v; buf[2 * i + 1] = v;
        }
        i2s.write((uint8_t*)buf, n * 4);
        done += n;
    }
}

static void audioTask(void*) {
    Snd s;
    for (;;) {
        if (xQueueReceive(sndQ, &s, portMAX_DELAY) != pdTRUE) continue;
        if (s >= SND_COUNT || sndCfg.volume == 0) continue;
        const Pattern& p = PATTERNS[s];
        for (uint8_t i = 0; i < p.len; i++) playNote(p.n[i].hz, p.n[i].ms);
        playNote(0, 20);                       // flush DMA with silence (auto_clear keeps it quiet after)
    }
}

void audioBegin() {
    soundLoad();
    codecOk = es8311Init();
    i2s.setPins(I2S_BCLK, I2S_WS, I2S_DOUT, -1, I2S_MCLK);
    if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) codecOk = false;
    audioApplyVolume();
    sndQ = xQueueCreate(4, sizeof(Snd));
    xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 2, nullptr, 0);
    Serial.printf("[audio] ES8311 %s\n", codecOk ? "OK" : "NOT FOUND");
}

bool audioOk() { return codecOk; }

void audioPlay(Snd s) {
    if (!sndQ || !codecOk || sndCfg.volume == 0) return;
    if (s == SND_GOV_CUT) { xQueueReset(sndQ); xQueueSendToFront(sndQ, &s, 0); }   // safety alert jumps the line
    else xQueueSend(sndQ, &s, 0);
}

void soundLoad() {
    Preferences p; p.begin("snd", true);
    sndCfg.volume   = p.getUChar("vol", 70);
    sndCfg.govAlert = p.getBool("gov", true);
    sndCfg.trainer  = p.getBool("trn", true);
    sndCfg.overheat = p.getBool("hot", true);
    sndCfg.lowBatt  = p.getBool("lowb", true);
    sndCfg.notif    = p.getBool("ntf", true);
    sndCfg.click    = p.getBool("clk", false);
    p.end();
}

void soundSave() {
    Preferences p; p.begin("snd", false);
    p.putUChar("vol", sndCfg.volume);
    p.putBool("gov", sndCfg.govAlert); p.putBool("trn", sndCfg.trainer);
    p.putBool("hot", sndCfg.overheat); p.putBool("lowb", sndCfg.lowBatt);
    p.putBool("ntf", sndCfg.notif);    p.putBool("clk", sndCfg.click);
    p.end();
}
