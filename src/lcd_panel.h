// SPOTTER — ST7796 display through Espressif's esp_lcd driver, set up exactly like
// Waveshare's factory firmware (the only code proven to light this panel).
#pragma once
#include <stdint.h>
bool lcdInit();                                                    // SPI bus + panel, landscape 480x320
void lcdDraw(int x1, int y1, int x2, int y2, const uint16_t* px);  // inclusive area, big-endian RGB565, DMA-capable buf
void lcdFill(uint16_t rgb565);
bool lcdSetFlip(bool flipped);   // v1.3: rotate the picture 180 deg (call only when no transfer is in flight)
// Async: returns at once; doneCb runs (from the DMA interrupt) when the pixels have gone out.
void lcdSetDoneCallback(void (*doneCb)(void*), void* arg);
void lcdDrawAsync(int x1, int y1, int x2, int y2, const uint16_t* px);                                     // whole screen, normal (little-endian) RGB565
