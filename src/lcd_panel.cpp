// ============================================================================
// SPOTTER — ST7796 via esp_lcd, configured exactly like Waveshare's factory BSP
// (esp32_s3_touch_lcd_3_5.cpp, 20261021):
//   SPI2_HOST, SCLK 5, MOSI 1, MISO none, DC 3, CS none, SPI mode 0, 80 MHz,
//   panel reset by SWRESET (no reset GPIO), BGR, 16 bpp, factory vendor init list,
//   colour inversion ON, mirror_x. SPOTTER adds swap_xy for landscape.
// ============================================================================
#include "lcd_panel.h"
#include <Arduino.h>
#include <string.h>
#include <esp_heap_caps.h>
#include <driver/spi_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <freertos/semphr.h>
#include "esp_lcd_st7796.h"

#define LCD_HOST     SPI2_HOST
#define LCD_SCLK     5
#define LCD_MOSI     1
#define LCD_DC       3
#define LCD_PCLK_HZ  (40 * 1000 * 1000)     // factory is 80 MHz; 40 MHz gives margin against motor noise
#define LCD_W        480                    // landscape
#define LCD_H        320
#define LCD_MAX_TX   (LCD_W * 40 * 2)       // one LVGL band (480 x 40 px)

static esp_lcd_panel_io_handle_t io = nullptr;
static esp_lcd_panel_handle_t panel = nullptr;
static SemaphoreHandle_t txDone = nullptr;
static void (*volatile asyncCb)(void*) = nullptr;   // set while an async (LVGL) transfer is in flight
static void* asyncArg = nullptr;
static void (*doneCb)(void*) = nullptr;
static void* doneArg = nullptr;

static bool IRAM_ATTR onTxDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void*) {
    void (*cb)(void*) = asyncCb;
    if (cb) { asyncCb = nullptr; cb(asyncArg); return false; }
    BaseType_t woke = pdFALSE;
    xSemaphoreGiveFromISR(txDone, &woke);
    return woke == pdTRUE;
}

void lcdSetDoneCallback(void (*cb)(void*), void* arg) { doneCb = cb; doneArg = arg; }

void lcdDrawAsync(int x1, int y1, int x2, int y2, const uint16_t* px) {
    if (!panel) { if (doneCb) doneCb(doneArg); return; }
    asyncArg = doneArg; asyncCb = doneCb;
    if (esp_lcd_panel_draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1, px) != ESP_OK) {
        asyncCb = nullptr; if (doneCb) doneCb(doneArg);
    }
}

#define CHK(x, what) do { esp_err_t e_ = (x); if (e_ != ESP_OK) { \
    Serial.printf("[lcd] %s FAILED: %s\n", what, esp_err_to_name(e_)); return false; } } while (0)

bool lcdInit() {
    txDone = xSemaphoreCreateBinary();

    spi_bus_config_t bus = {};
    bus.sclk_io_num = LCD_SCLK;
    bus.mosi_io_num = LCD_MOSI;
    bus.miso_io_num = -1;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = LCD_MAX_TX;
    CHK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO), "spi bus");

    esp_lcd_panel_io_spi_config_t ioc = {};
    ioc.cs_gpio_num = -1;
    ioc.dc_gpio_num = LCD_DC;
    ioc.spi_mode = 0;
    ioc.pclk_hz = LCD_PCLK_HZ;
    ioc.trans_queue_depth = 10;
    ioc.lcd_cmd_bits = 8;
    ioc.lcd_param_bits = 8;
    ioc.on_color_trans_done = onTxDone;
    CHK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &ioc, &io), "panel io");

    esp_lcd_panel_dev_config_t pc = {};
    pc.reset_gpio_num = -1;
    pc.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR;
    pc.bits_per_pixel = 16;
    CHK(esp_lcd_new_panel_st7796(io, &pc, &panel), "st7796 panel");
    CHK(esp_lcd_panel_reset(panel), "reset");
    CHK(esp_lcd_panel_init(panel), "init");
    CHK(esp_lcd_panel_invert_color(panel, true), "invert");
    CHK(esp_lcd_panel_swap_xy(panel, true), "swap_xy");          // landscape
    CHK(esp_lcd_panel_mirror(panel, false, false), "mirror");    // MADCTL = MV only: landscape, right way up (matches touch map)
    CHK(esp_lcd_panel_disp_on_off(panel, true), "display on");
    Serial.println("[lcd] esp_lcd ST7796 ready (40 MHz)");
    return true;
}

// 180-degree turn = mirror both axes on top of the landscape swap (MADCTL MV|MX|MY)
bool lcdSetFlip(bool flipped) {
    if (!panel) return false;
    return esp_lcd_panel_mirror(panel, flipped, flipped) == ESP_OK;
}

void lcdDraw(int x1, int y1, int x2, int y2, const uint16_t* px) {
    if (!panel) return;
    xSemaphoreTake(txDone, 0);                                   // clear a stale give
    if (esp_lcd_panel_draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1, px) == ESP_OK)
        xSemaphoreTake(txDone, pdMS_TO_TICKS(100));              // buffer must stay put until DMA is done
}

void lcdFill(uint16_t c) {
    static uint16_t* line = nullptr;
    const int rows = 20;
    if (!line) line = (uint16_t*)heap_caps_malloc(LCD_W * rows * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!line) return;
    const uint16_t be = (uint16_t)((c >> 8) | (c << 8));         // panel wants high byte first
    for (int i = 0; i < LCD_W * rows; i++) line[i] = be;
    for (int y = 0; y < LCD_H; y += rows) lcdDraw(0, y, LCD_W - 1, y + rows - 1, line);
}
