// ============================================================================
// SPOTTER — stand-alone screen test, factory esp_lcd driver (same as SPOTTER now uses)
// Build/flash:  pio run -e lcd_test -t upload    then    pio device monitor
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "lcd_panel.h"

bool boardPowerInit();   // board_power.cpp

static void wr(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(0x20); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}

void setup() {
    if (esp_reset_reason() == ESP_RST_POWERON) esp_restart();   // factory cold-start workaround
    Serial.begin(115200);
    for (uint32_t t = millis(); !Serial && millis() - t < 3000; ) delay(10);
    delay(300);
    Serial.println("\n=== SPOTTER LCD TEST (esp_lcd, factory config) ===");
    pinMode(6, OUTPUT); digitalWrite(6, LOW);
    Wire.begin(8, 7, 400000);
    boardPowerInit();
    wr(0x01, 0x80); wr(0x03, 0x7D); delay(100);   // TCA9554: EXIO1 reset LOW, EXIO1+7 outputs
    wr(0x01, 0x82); delay(100);                   // release reset
    lcdInit();
    lcdFill(0x0000);
    digitalWrite(6, HIGH);
}

void loop() {
    static const uint16_t col[] = { 0xF800, 0x07E0, 0x001F, 0xFFFF };
    static const char* name[]   = { "RED", "GREEN", "BLUE", "WHITE" };
    static int i = 0;
    lcdFill(col[i]);
    Serial.printf("[test] screen now %s\n", name[i]);
    i = (i + 1) % 4;
    delay(1200);
}
