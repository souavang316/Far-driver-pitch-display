// ============================================================================
// lv_mem_psram.cpp — LVGL heap in PSRAM (LV_USE_STDLIB_MALLOC = LV_STDLIB_CUSTOM)
// All widgets/styles/labels live in the 8 MB PSRAM so the scarce internal RAM
// stays free for Bluetooth, I2S (speaker) and SD-card DMA buffers.
// ============================================================================
#include <lvgl.h>
#include <esp_heap_caps.h>

#define LV_PSRAM_CAPS (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)

extern "C" {

void lv_mem_init(void) {}
void lv_mem_deinit(void) {}
lv_mem_pool_t lv_mem_add_pool(void* mem, size_t bytes) { LV_UNUSED(mem); LV_UNUSED(bytes); return NULL; }
void lv_mem_remove_pool(lv_mem_pool_t pool) { LV_UNUSED(pool); }

void* lv_malloc_core(size_t size) {
    void* p = heap_caps_malloc(size, LV_PSRAM_CAPS);
    return p ? p : heap_caps_malloc(size, MALLOC_CAP_8BIT);          // fallback: any RAM
}
void* lv_realloc_core(void* p, size_t new_size) {
    void* r = heap_caps_realloc(p, new_size, LV_PSRAM_CAPS);
    return r ? r : heap_caps_realloc(p, new_size, MALLOC_CAP_8BIT);
}
void lv_free_core(void* p) { heap_caps_free(p); }

void lv_mem_monitor_core(lv_mem_monitor_t* mon_p) {
    lv_memzero(mon_p, sizeof(lv_mem_monitor_t));
    mon_p->total_size = heap_caps_get_total_size(LV_PSRAM_CAPS);
    mon_p->free_size  = heap_caps_get_free_size(LV_PSRAM_CAPS);
    mon_p->free_biggest_size = heap_caps_get_largest_free_block(LV_PSRAM_CAPS);
    mon_p->used_pct = mon_p->total_size ? 100 - (uint8_t)(mon_p->free_size * 100 / mon_p->total_size) : 0;
}
lv_result_t lv_mem_test_core(void) { return LV_RESULT_OK; }

}  // extern "C"
