// ============================================================================
// ui.cpp — LVGL 9.2 anti-aliased presentation layer for SPOTTER, 480x320 landscape.
// Pure rendering: reads state from app_state.h, never changes app behavior
// (except mirroring the original maxScrollOffset / toast-expiry bookkeeping).
// Touch: every control registers a zone that maps a real touch to the legacy
// 640x172 point handleTap() was written for, so all button logic is unchanged.
// ============================================================================
#include "ui.h"
#include "app_state.h"
#include "phone_link.h"
#include "ride.h"
#include "ridelog.h"
#include <esp_heap_caps.h>
#include "audio.h"
#include "fd_mirror.h"
#include "profiles.h"
#include "fd_ble.h"
#include "fd_write.h"
#include "fd_proto.h"
#include <lvgl.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>

#ifdef ARDUINO
  #include <Arduino.h>
#else
  unsigned long millis();
#endif

// ---------------------------------------------------------------- fonts ----
LV_FONT_DECLARE(font_semi_13)
LV_FONT_DECLARE(font_semi_18)
LV_FONT_DECLARE(font_semi_24)
LV_FONT_DECLARE(font_bold_32)
LV_FONT_DECLARE(font_bold_40)
LV_FONT_DECLARE(font_num_56)    // digits . - + only
LV_FONT_DECLARE(font_num_96)    // digits . - + only

#define F_SM  (&font_semi_13)
#define F_MD  (&font_semi_18)
#define F_LG  (&font_semi_24)
#define F_B32 (&font_bold_32)
#define F_XL  (&font_bold_40)
#define F_N56 (&font_num_56)
#define F_N96 (&font_num_96)
LV_FONT_DECLARE(font_black_76)  // "SPOTER+" only — splash wordmark
LV_IMAGE_DECLARE(img_rider_big);   // Redline Labs rider, mirrored (splash)
LV_IMAGE_DECLARE(img_rider_small); // same, wheelie-page live tilt icon
#define F_BLK76 (&font_black_76)
#define F_ICON  (&lv_font_montserrat_28)   // built-in: includes LV_SYMBOL_* glyphs
#define F_ICON_S (&lv_font_montserrat_20)

#define DEG "\xC2\xB0"   // UTF-8 degree sign

// -------------------------------------------------------------- palette ----
#define C_BG_TOP     0x070A0E
#define C_BG_BOT     0x000000
#define C_PANEL_TOP  0x141B24
#define C_PANEL_BOT  0x0B0F15
#define C_BORDER     0x263241
#define C_BTN        0x1C2632
#define C_CYAN       0x00D9FF
#define C_LIME       0x3DF58A
#define C_YELLOW     0xFFD43B
#define C_ORANGE     0xFF8C1A
#define C_RED        0xFF3B4A
#define C_WHITE      0xF2F6FA
#define C_GRAY       0x6E7B8A
#define C_TRACK      0x1B222B
#define C_INK        0x061008   // dark text on bright buttons

static inline lv_color_t HX(uint32_t c) { return lv_color_hex(c); }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ============================================================================
// GENERIC HELPERS
// ============================================================================
static void bare(lv_obj_t* o) {
    lv_obj_remove_style_all(o);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_scrollbar_mode(o, LV_SCROLLBAR_MODE_OFF);
}

static lv_obj_t* mkBox(lv_obj_t* p, int x, int y, int w, int h, int r, uint32_t bg,
                       uint32_t border = 0, int bw = 0, lv_opa_t opa = LV_OPA_COVER) {
    lv_obj_t* o = lv_obj_create(p);
    bare(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_radius(o, r, 0);
    lv_obj_set_style_bg_color(o, HX(bg), 0);
    lv_obj_set_style_bg_opa(o, opa, 0);
    if (bw) {
        lv_obj_set_style_border_color(o, HX(border), 0);
        lv_obj_set_style_border_width(o, bw, 0);
    }
    return o;
}

static void setGrad(lv_obj_t* o, lv_color_t top, lv_color_t bot) {
    lv_obj_set_style_bg_color(o, top, 0);
    lv_obj_set_style_bg_grad_color(o, bot, 0);
    lv_obj_set_style_bg_grad_dir(o, LV_GRAD_DIR_VER, 0);
}

static lv_obj_t* mkPanel(lv_obj_t* p, int x, int y, int w, int h, uint32_t border = C_BORDER, int bw = 1, int r = 10) {
    lv_obj_t* o = mkBox(p, x, y, w, h, r, C_PANEL_TOP, border, bw);
    setGrad(o, HX(C_PANEL_TOP), HX(C_PANEL_BOT));
    return o;
}

static lv_obj_t* mkLine(lv_obj_t* p, int x, int y, int w) { return mkBox(p, x, y, w, 1, 0, C_BORDER); }

static lv_obj_t* mkLabel(lv_obj_t* p, int x, int y, const lv_font_t* f, uint32_t col, const char* txt,
                         int w = 0, lv_text_align_t al = LV_TEXT_ALIGN_LEFT) {
    lv_obj_t* l = lv_label_create(p);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, HX(col), 0);
    lv_label_set_text(l, txt);
    if (w > 0) {
        lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(l, w);
        lv_obj_set_style_text_align(l, al, 0);
    }
    lv_obj_set_pos(l, x, y);
    return l;
}

// --- change-only setters (avoid needless invalidation -> fewer redraws) ---
static void setText(lv_obj_t* l, const char* s) { if (strcmp(lv_label_get_text(l), s) != 0) lv_label_set_text(l, s); }
static void setTextF(lv_obj_t* l, const char* fmt, ...) {
    char b[64]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap); setText(l, b);
}
static void setTextCol(lv_obj_t* o, uint32_t c) {
    lv_color_t n = HX(c); if (!lv_color_eq(lv_obj_get_style_text_color(o, 0), n)) lv_obj_set_style_text_color(o, n, 0);
}
static void setBorderCol(lv_obj_t* o, uint32_t c) {
    lv_color_t n = HX(c); if (!lv_color_eq(lv_obj_get_style_border_color(o, 0), n)) lv_obj_set_style_border_color(o, n, 0);
}
static void setFill(lv_obj_t* o, uint32_t c) {   // fill with a subtle top->bottom sheen
    lv_color_t n = HX(c);
    if (!lv_color_eq(lv_obj_get_style_bg_color(o, 0), n)) setGrad(o, n, lv_color_darken(n, 60));
}
static void setHidden(lv_obj_t* o, bool h) {
    if (lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN) != h) { if (h) lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN); else lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN); }
}
static void setY(lv_obj_t* o, int y) { if (lv_obj_get_y(o) != y) lv_obj_set_y(o, y); }

// ------------------------------------------------------------- buttons ----
struct Btn { lv_obj_t* box; lv_obj_t* lbl; };

static Btn mkBtn(lv_obj_t* p, int x, int y, int w, int h, uint32_t fill, uint32_t border, uint32_t txt,
                 const lv_font_t* f, const char* label, int r = 8) {
    Btn b;
    b.box = mkBox(p, x, y, w, h, r, fill, border, 2);
    setGrad(b.box, HX(fill), lv_color_darken(HX(fill), 60));
    b.lbl = lv_label_create(b.box);
    lv_obj_set_style_text_font(b.lbl, f, 0);
    lv_obj_set_style_text_color(b.lbl, HX(txt), 0);
    lv_label_set_text(b.lbl, label);
    lv_obj_center(b.lbl);
    return b;
}
static void styleBtn(Btn& b, uint32_t fill, uint32_t border, uint32_t txt, const char* label = nullptr) {
    setFill(b.box, fill); setBorderCol(b.box, border); setTextCol(b.lbl, txt);
    if (label) setText(b.lbl, label);
}

// ============================================================================
// CUSTOM ANTI-ALIASED WIDGETS
// ============================================================================
static float normDeg(float a) { a = fmodf(a, 360.0f); if (a < 0) a += 360.0f; return a; }

// Segmented arc gauge (RPM ring / pitch arc). Each segment is an AA arc.
struct ArcGauge {
    lv_obj_t* obj = nullptr;
    int16_t   pad = 16, r1 = 0, r2 = 0;
    float     startDeg = 0, sweepDeg = 0;
    uint16_t  N = 0;
    float     th[4] = {0};
    uint32_t  cols[5] = {0};
    uint8_t   nCols = 1;
    uint32_t  track = C_TRACK;
    uint8_t   ticks = 0;     float tickFrac = 0;   // tick k at start + sweep*k*tickFrac
    float     markFrac = -1;                       // white set-point marker (<0 = none)
    int       lit = -1;      uint32_t key = 0;
};

// Draw an arc only if its TIGHT bounding box touches the band being rendered.
// (LVGL treats every arc as a full-circle area, so a 60-segment gauge was re-rasterising
//  ~120 full circles per 40-line band. Skipping off-band segments is the big speed-up.)
static inline bool areasTouch(const lv_area_t& a, const lv_area_t& b) {
    return a.x1 <= b.x2 && a.x2 >= b.x1 && a.y1 <= b.y2 && a.y2 >= b.y1;
}
static void drawArcClipped(lv_layer_t* layer, lv_draw_arc_dsc_t* d) {
    lv_area_t a;
    lv_draw_arc_get_area(d->center.x, d->center.y, d->radius, d->start_angle, d->end_angle, d->width, false, &a);
    if (areasTouch(a, layer->_clip_area)) lv_draw_arc(layer, d);
}

static void arcGaugeDraw(lv_event_t* e) {
    ArcGauge* g = (ArcGauge*)lv_event_get_user_data(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    lv_area_t a; lv_obj_get_coords(g->obj, &a);
    const int cx = a.x1 + g->r1 + g->pad, cy = a.y1 + g->r1 + g->pad;

    lv_draw_arc_dsc_t d; lv_draw_arc_dsc_init(&d);
    d.center.x = cx; d.center.y = cy; d.rounded = 0; d.opa = LV_OPA_COVER;

    const float seg = g->sweepDeg / g->N;
    const float gap = fminf(1.6f, seg * 0.28f);
    const int   w   = g->r1 - g->r2;

    for (int i = 0; i < g->N; i++) {
        bool on = i < g->lit;
        uint32_t col = g->track;
        if (on) { float f = (float)i / g->N; int k = 0; while (k < g->nCols - 1 && f >= g->th[k]) k++; col = g->cols[k]; }
        float s = normDeg(g->startDeg + seg * i), en = normDeg(g->startDeg + seg * (i + 1) - gap);
        if (on) {   // soft neon glow under lit segments
            d.color = HX(col); d.opa = LV_OPA_20; d.radius = g->r1 + 3; d.width = w + 6;
            d.start_angle = s; d.end_angle = en; drawArcClipped(layer, &d);
        }
        d.color = HX(col); d.opa = LV_OPA_COVER; d.radius = g->r1; d.width = w;
        d.start_angle = s; d.end_angle = en; drawArcClipped(layer, &d);
    }
    if (g->ticks) {
        d.color = HX(C_GRAY); d.opa = LV_OPA_COVER; d.radius = g->r2 - 3; d.width = 5;
        float half = 1.0f / (g->r2 - 3) * 57.2958f;
        for (int k = 0; k <= g->ticks; k++) {
            float an = g->startDeg + g->sweepDeg * (k * g->tickFrac);
            d.start_angle = normDeg(an - half); d.end_angle = normDeg(an + half); drawArcClipped(layer, &d);
        }
    }
    if (g->markFrac >= 0) {
        float an = g->startDeg + g->sweepDeg * g->markFrac;
        int ro = g->r1 + 8, ri = g->r2 - 6;
        float half = 1.6f / ro * 57.2958f;
        d.color = HX(C_WHITE); d.opa = LV_OPA_COVER; d.radius = ro; d.width = ro - ri;
        d.start_angle = normDeg(an - half); d.end_angle = normDeg(an + half); drawArcClipped(layer, &d);
    }
}

static void mkGauge(ArcGauge& g, lv_obj_t* p, int cx, int cy, int r1, int r2, float start, float sweep, int N) {
    g.r1 = r1; g.r2 = r2; g.startDeg = start; g.sweepDeg = sweep; g.N = N;
    g.obj = lv_obj_create(p); bare(g.obj);
    int R = r1 + g.pad;
    lv_obj_set_pos(g.obj, cx - R, cy - R);
    lv_obj_set_size(g.obj, 2 * R, 2 * R);
    lv_obj_add_event_cb(g.obj, arcGaugeDraw, LV_EVENT_DRAW_MAIN, &g);
}

static void gaugeSet(ArcGauge& g, float pct, uint32_t key = 0) {
    int lit = (int)(clampf(pct, 0.0f, 1.0f) * g.N + 0.5f);
    if (lit == g.lit && key == g.key) return;
    if (key != g.key || g.lit < 0) {                 // colours/marker changed: redraw the whole gauge
        g.lit = lit; g.key = key; lv_obj_invalidate(g.obj); return;
    }
    // Only the segments that switched on/off (plus their glow) are redrawn
    int lo = lit < g.lit ? lit : g.lit, hi = lit < g.lit ? g.lit : lit;   // segments [lo, hi)
    g.lit = lit;
    lv_area_t c; lv_obj_get_coords(g.obj, &c);
    const int cx = c.x1 + g.r1 + g.pad, cy = c.y1 + g.r1 + g.pad;
    const float seg = g.sweepDeg / g.N;
    const int ro = g.r1 + 6, w = ro - (g.r2 - 6);
    lv_area_t a;
    lv_draw_arc_get_area(cx, cy, ro, normDeg(g.startDeg + seg * lo - 1.0f), normDeg(g.startDeg + seg * hi + 1.0f), w, false, &a);
    lv_obj_invalidate_area(g.obj, &a);
}

// Segmented bar (top tachometer, battery meters)
struct SegBar {
    lv_obj_t* obj = nullptr;
    uint8_t   N = 10, gap = 2, radius = 2;
    bool      tach = false;
    uint32_t  active = C_LIME, track = C_TRACK;
    bool      showTrack = true;
    int       lit = -1; uint32_t key = 0;
};

static void segBarDraw(lv_event_t* e) {
    SegBar* b = (SegBar*)lv_event_get_user_data(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    lv_area_t a; lv_obj_get_coords(b->obj, &a);
    int w = lv_area_get_width(&a);
    int segW = (w - b->gap * (b->N - 1)) / b->N;
    lv_draw_rect_dsc_t r; lv_draw_rect_dsc_init(&r);
    r.radius = b->radius; r.bg_opa = LV_OPA_COVER;
    for (int i = 0; i < b->N; i++) {
        bool on = i < b->lit;
        if (!on && !b->showTrack) continue;
        uint32_t col = b->track;
        if (on) col = b->tach ? (i > 26 ? C_RED : (i > 20 ? C_ORANGE : (i > 12 ? C_YELLOW : C_LIME))) : b->active;
        lv_area_t s = { (int32_t)(a.x1 + i * (segW + b->gap)), a.y1, (int32_t)(a.x1 + i * (segW + b->gap) + segW - 1), a.y2 };
        r.bg_color = HX(col);
        lv_draw_rect(layer, &r, &s);
    }
}

static void mkSegBar(SegBar& b, lv_obj_t* p, int x, int y, int w, int h, int N, int gap, int radius) {
    b.N = N; b.gap = gap; b.radius = radius;
    b.obj = lv_obj_create(p); bare(b.obj);
    lv_obj_set_pos(b.obj, x, y); lv_obj_set_size(b.obj, w, h);
    lv_obj_add_event_cb(b.obj, segBarDraw, LV_EVENT_DRAW_MAIN, &b);
}
static void segBarSet(SegBar& b, int lit, uint32_t active) {
    if (lit != b.lit || active != b.active) { b.lit = lit; b.active = active; lv_obj_invalidate(b.obj); }
}

// ------------------------------------------------------------ chrome ----
#define SW 480
#define SH 320

static lv_obj_t* mkScreen() {
    lv_obj_t* s = lv_obj_create(NULL);
    bare(s);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    setGrad(s, HX(C_BG_TOP), HX(C_BG_BOT));
    return s;
}

// ---------------------------------------------------------- touch zones ----
// Each zone: a rectangle on the 480x320 screen + the legacy (640x172) point to feed handleTap().
struct Zone { int16_t x, y, w, h, lx, ly; lv_obj_t* obj; };   // obj: the button; a HIDDEN button's zone is skipped
#define MAX_ZONES 48              // keyboard needs 41 (OK + 38 keys + DEL + close); 32 left 9 keys dead
static Zone  (*ZN)[MAX_ZONES] = nullptr;      // [WIN_COUNT][MAX_ZONES], allocated in PSRAM by uiInit (saves ~11 KB of internal RAM for Bluetooth)
static uint8_t ZC[WIN_COUNT];

static void zone(ActiveWindow w, int x, int y, int ww, int hh, int lx, int ly) {
    if (!ZN) return;
    if (ZC[w] >= MAX_ZONES) { eventLog("UI: touch zone table full on screen %d - a button will not respond", (int)w); return; }
    ZN[w][ZC[w]++] = { (int16_t)x, (int16_t)y, (int16_t)ww, (int16_t)hh, (int16_t)lx, (int16_t)ly, nullptr };
}
// A button that is also a touch zone (zone padded 3 px so edges are forgiving)
static Btn btnZ(ActiveWindow w, lv_obj_t* p, int x, int y, int ww, int hh, uint32_t fill, uint32_t border, uint32_t txt,
                const lv_font_t* f, const char* label, int lx, int ly, int r = 8) {
    zone(w, x - 3, y - 3, ww + 6, hh + 6, lx, ly);
    Btn b = mkBtn(p, x, y, ww, hh, fill, border, txt, f, label, r);
    if (ZN && ZC[w] > 0 && ZC[w] <= MAX_ZONES) ZN[w][ZC[w] - 1].obj = b.box;   // overlapping buttons: only the visible one answers
    return b;
}

// ---- navigation zones (v1.3): a negative legacy x means "go somewhere", handled first in handleTap ----
//   NAV_TO(w) opens window w (main.cpp navigateTo() does any set-up), NAV_BACK returns to where we came from
static inline int NAV_TO(ActiveWindow w) { return NAV_CODE_BASE - (int)w; }
static void navZone(ActiveWindow w, int x, int y, int ww, int hh, int code) { zone(w, x, y, ww, hh, code, 0); }

// Header used by every sub-screen: big BACK button + title, or two tabs for sibling screens.
// Content below it starts at y = 42.
#define HDR_H 42
static Btn HDR_TAB[WIN_COUNT][2];
static void mkHeader(lv_obj_t* s, ActiveWindow w, const char* title,
                     ActiveWindow tabA = WIN_COUNT, const char* la = nullptr,
                     ActiveWindow tabB = WIN_COUNT, const char* lb = nullptr) {
    btnZ(w, s, 6, 4, 96, 34, C_BTN, C_CYAN, C_CYAN, F_MD, "< BACK", NAV_BACK, 0);
    if (tabA != WIN_COUNT) {
        const ActiveWindow t[2] = { tabA, tabB }; const char* l[2] = { la, lb };
        for (int i = 0; i < 2; i++) {
            bool on = (t[i] == w);
            HDR_TAB[w][i] = btnZ(w, s, 112 + i * 124, 4, 118, 34, on ? C_LIME : C_BTN, on ? C_LIME : C_BORDER,
                                 on ? C_INK : C_WHITE, F_MD, l[i], NAV_TO(t[i]), 0);
        }
    } else if (title) {
        mkLabel(s, 116, 10, F_LG, C_WHITE, title);
    }
}

// Modal frame shared by the pop-up editors: panel, title, X (legacy X zone = 580,25)
static lv_obj_t* mkModal(lv_obj_t* scr, ActiveWindow w, uint32_t border, const char* title, uint32_t titleCol,
                         lv_obj_t** titleOut = nullptr, const lv_font_t* tf = F_LG) {
    lv_obj_t* m = mkPanel(scr, 6, 6, 468, 308, border, 2, 14);
    lv_obj_t* t = mkLabel(scr, 124, 18, tf, titleCol, title);
    if (titleOut) *titleOut = t;
    // v1.3: BACK top-left like every other screen (same action as the old X: close without saving)
    btnZ(w, scr, 14, 12, 98, 40, C_BTN, C_CYAN, C_CYAN, F_MD, "< BACK", 580, 25);
    mkLine(scr, 16, 58, 448);
    return m;
}

static void pitchArcColors(float* th, uint32_t* cols) {
    float scaleMax = targetPitchCut / 0.8f;
    th[0] = fmaxf(0.0f, targetPitchCut - 10.0f) / scaleMax; th[1] = 0.8f;
    if (wheelieGovEnabled) { cols[0] = C_LIME; cols[1] = C_YELLOW; cols[2] = C_RED; }
    else                   { cols[0] = cols[1] = cols[2] = C_GRAY; }
}

static void fmtAngle(char* out, size_t n, float v) {
    snprintf(out, n, "%.1f", v); size_t l = strlen(out);
    if (l >= 2 && out[l - 1] == '0' && out[l - 2] == '.') out[l - 2] = 0;
}

static const float    RPM_TH[4]   = { 0.35f, 0.60f, 0.78f, 0.90f };
static const uint32_t RPM_COLS[5] = { C_CYAN, C_LIME, C_YELLOW, C_ORANGE, C_RED };

static void setupRpmGauge(ArcGauge& g) {
    memcpy(g.th, RPM_TH, sizeof(RPM_TH)); memcpy(g.cols, RPM_COLS, sizeof(RPM_COLS));
    g.nCols = 5; g.ticks = 6; g.tickFrac = 1000.0f / RPM_GAUGE_MAX;
}

static lv_obj_t* scr[WIN_COUNT];

// ============================================================================
// SCREEN: MAIN COCKPIT (WIN_DASHBOARD)
//   left: battery + wheelie arc   centre: gear, RPM ring, speed   right: amps + temps
// ============================================================================
static struct {
    SegBar   batt;
    ArcGauge pitchG, rpmG;
    lv_obj_t *volt, *range, *govA, *govB, *pitchVal, *pitchStat, *pitchSet, *tare;
    lv_obj_t *gearBox, *gearLbl, *modeLbl, *speed, *rpm;
    lv_obj_t *phVal, *phA, *phMax, *lnVal, *lnA, *lnMax, *ctrlT, *mtrT;
    lv_obj_t *clock, *bellDot;
    Btn       ic[6];
} D;

// status strip icons: what they show and where a tap goes
enum { IC_BT = 0, IC_MUSIC, IC_BELL, IC_REC, IC_SOUND, IC_SET };
#define DY 14   // v1.3: body moved down 14 px to make room for the status strip

static void buildDashboard() {
    const ActiveWindow W_ = WIN_DASHBOARD;
    lv_obj_t* s = scr[W_] = mkScreen();

    // ---- status strip (y 0..38): clock + tappable status icons ----
    D.clock = mkLabel(s, 10, 9, F_MD, C_WHITE, "", 84);
    {   // brand mark: SPOTTER over the word REDLINE in red (as on the start-up screen)
        lv_obj_t* w = mkLabel(s, 94, 2, F_SM, C_WHITE, "SPOTTER");
        lv_obj_set_style_text_letter_space(w, 2, 0);
        lv_obj_t* r = mkLabel(s, 94, 19, F_SM, C_RED, "REDLINE");
        lv_obj_set_style_text_letter_space(r, 2, 0);
    }
    static const char* const IC_TXT[6] = { LV_SYMBOL_BLUETOOTH, LV_SYMBOL_AUDIO, LV_SYMBOL_BELL, "REC",
                                           LV_SYMBOL_VOLUME_MAX, LV_SYMBOL_SETTINGS };
    static const ActiveWindow IC_GO[6] = { WIN_LINK, WIN_MUSIC, WIN_LINK, WIN_TRIP, WIN_SOUND, WIN_SETTINGS };
    for (int i = 0; i < 6; i++) {
        D.ic[i] = btnZ(W_, s, 182 + i * 50, 3, 44, 32, C_BTN, C_BORDER, C_GRAY, i == IC_REC ? F_SM : F_ICON_S,
                       IC_TXT[i], NAV_TO(IC_GO[i]), 0);
    }
    D.bellDot = mkBox(s, 182 + IC_BELL * 50 + 32, 6, 9, 9, LV_RADIUS_CIRCLE, C_RED);
    setHidden(D.bellDot, true);

    // ---- left: battery (tap -> ride stats) + wheelie arc (tap -> wheelie screen) ----
    mkPanel(s, 6, 28 + DY, 146, 274);
    navZone(W_, 6, 28 + DY, 146, 84, NAV_TO(WIN_ENERGY));
    navZone(W_, 6, 112 + DY, 146, 190, NAV_TO(WIN_WHEELIE));
    mkLabel(s, 14, 34 + DY, F_SM, C_CYAN, "BATTERY");
    D.range = mkLabel(s, 70, 34 + DY, F_SM, C_GRAY, "", 74, LV_TEXT_ALIGN_RIGHT);
    mkBox(s, 14, 54 + DY, 62, 18, 3, 0, 0xC8D0D8, 1, LV_OPA_TRANSP);
    mkBox(s, 76, 59 + DY, 3, 8, 1, 0xC8D0D8);
    mkSegBar(D.batt, s, 17, 57 + DY, 56, 12, 7, 2, 1); D.batt.showTrack = false;
    D.volt = mkLabel(s, 80, 52 + DY, F_MD, C_WHITE, "0.0", 52, LV_TEXT_ALIGN_RIGHT);
    mkLabel(s, 134, 56 + DY, F_SM, C_CYAN, "V");
    mkLine(s, 12, 82 + DY, 134);
    D.govA = mkLabel(s, 14, 90 + DY, F_SM, C_GRAY, "GOVERNOR");
    D.govB = mkLabel(s, 108, 90 + DY, F_SM, C_RED, "[OFF]");
    mkLine(s, 12, 112 + DY, 134);

    mkGauge(D.pitchG, s, 79, 232 + DY, 62, 50, 180.0f, 180.0f, 30);
    D.pitchG.nCols = 3; D.pitchG.markFrac = 0.8f;
    D.tare      = mkLabel(s, 6, 200 + DY, F_LG, C_CYAN, "TARE ZERO!", 146, LV_TEXT_ALIGN_CENTER);
    D.pitchVal  = mkLabel(s, 19, 200 + DY, F_LG, C_LIME, "0.0", 120, LV_TEXT_ALIGN_CENTER);
    D.pitchStat = mkLabel(s, 14, 246 + DY, F_SM, C_GRAY, "", 130);
    D.pitchSet  = mkLabel(s, 14, 266 + DY, F_MD, C_WHITE, "", 130);

    // ---- centre: gear (tap -> mode), RPM ring, speed (tap -> big speed) ----
    mkPanel(s, 158, 28 + DY, 164, 274);
    zone(W_, 158, 28 + DY, 164, 90, 270, 50);
    navZone(W_, 158, 118 + DY, 164, 184, NAV_TO(WIN_SIMPLE));
    D.gearBox = mkBox(s, 168, 38 + DY, 50, 44, 8, C_BTN, C_LIME, 2);
    setGrad(D.gearBox, HX(C_BTN), lv_color_darken(HX(C_BTN), 60));
    D.gearLbl = lv_label_create(D.gearBox);
    lv_obj_set_style_text_font(D.gearLbl, F_B32, 0);
    lv_obj_set_style_text_color(D.gearLbl, HX(C_LIME), 0);
    lv_label_set_text(D.gearLbl, "2"); lv_obj_center(D.gearLbl);
    D.modeLbl = mkLabel(s, 168, 88 + DY, F_SM, C_LIME, "MODE");
    mkLabel(s, 216, 88 + DY, F_SM, C_GRAY, "[TAP]");
    lv_obj_t* ready = mkBox(s, 250, 40 + DY, 64, 22, 11, C_LIME);
    setGrad(ready, HX(C_LIME), lv_color_darken(HX(C_LIME), 50));
    lv_obj_t* rl = lv_label_create(ready);
    lv_obj_set_style_text_font(rl, F_SM, 0); lv_obj_set_style_text_color(rl, HX(C_INK), 0);
    lv_label_set_text(rl, "READY"); lv_obj_center(rl);

    mkGauge(D.rpmG, s, 240, 190 + DY, 72, 60, 135.0f, 270.0f, 54); setupRpmGauge(D.rpmG);
    D.speed = mkLabel(s, 180, 152 + DY, F_N56, C_WHITE, "0", 120, LV_TEXT_ALIGN_CENTER);
    mkLabel(s, 210, 210 + DY, F_SM, C_CYAN, "MPH", 60, LV_TEXT_ALIGN_CENTER);
    D.rpm = mkLabel(s, 168, 268 + DY, F_MD, C_WHITE, "0", 100, LV_TEXT_ALIGN_RIGHT);
    mkLabel(s, 274, 272 + DY, F_SM, C_LIME, "RPM");

    // ---- right: currents + temps (tap -> quick tune) ----
    mkPanel(s, 328, 28 + DY, 146, 274);
    zone(W_, 328, 28 + DY, 146, 78, 500, 40);
    zone(W_, 328, 106 + DY, 146, 78, 500, 90);
    zone(W_, 328, 184 + DY, 146, 118, 500, 140);
    mkLabel(s, 336, 34 + DY, F_SM, C_ORANGE, "PHASE  [TAP]");
    D.phVal = mkLabel(s, 330, 50 + DY, F_XL, C_ORANGE, "0", 86, LV_TEXT_ALIGN_RIGHT);
    D.phA   = mkLabel(s, 420, 58 + DY, F_MD, C_ORANGE, "A");
    D.phMax = mkLabel(s, 420, 78 + DY, F_SM, C_GRAY, "");
    mkLine(s, 334, 104 + DY, 134);
    mkLabel(s, 336, 112 + DY, F_SM, C_CYAN, "LINE  [TAP]");
    D.lnVal = mkLabel(s, 330, 128 + DY, F_XL, C_CYAN, "0", 86, LV_TEXT_ALIGN_RIGHT);
    D.lnA   = mkLabel(s, 420, 136 + DY, F_MD, C_CYAN, "A");
    D.lnMax = mkLabel(s, 420, 156 + DY, F_SM, C_GRAY, "");
    mkLine(s, 334, 182 + DY, 134);
    lv_obj_t* cb = mkBox(s, 334, 190 + DY, 134, 52, 8, C_BTN, C_BORDER, 1); setGrad(cb, HX(C_BTN), HX(C_PANEL_BOT));
    mkLabel(s, 342, 194 + DY, F_SM, C_GRAY, "CTRL TEMP [SET]");
    D.ctrlT = mkLabel(s, 342, 212 + DY, F_LG, C_CYAN, "");
    lv_obj_t* mb = mkBox(s, 334, 246 + DY, 134, 52, 8, C_BTN, C_BORDER, 1); setGrad(mb, HX(C_BTN), HX(C_PANEL_BOT));
    mkLabel(s, 342, 250 + DY, F_SM, C_GRAY, "MOTOR  [SET]");
    D.mtrT = mkLabel(s, 342, 268 + DY, F_LG, C_LIME, "");
}

// ============================================================================
// SCREEN: SIMPLE SPEEDO (WIN_SIMPLE) — one big ring, speed in the middle
// ============================================================================
static struct {
    ArcGauge rpmG; SegBar batt;
    lv_obj_t *rpm, *speed, *modeBox, *modeLbl, *battLbl, *clock;
} S;

static void buildSimple() {
    lv_obj_t* s = scr[WIN_SIMPLE] = mkScreen();
    mkGauge(S.rpmG, s, 240, 158, 132, 110, 135.0f, 270.0f, 60); setupRpmGauge(S.rpmG);
    S.speed = mkLabel(s, 130, 92, F_N96, C_WHITE, "0", 220, LV_TEXT_ALIGN_CENTER);
    mkLabel(s, 200, 196, F_LG, C_CYAN, "MPH", 80, LV_TEXT_ALIGN_CENTER);
    S.rpm = mkLabel(s, 180, 254, F_LG, C_WHITE, "0", 120, LV_TEXT_ALIGN_CENTER);
    mkLabel(s, 210, 284, F_SM, C_GRAY, "RPM", 60, LV_TEXT_ALIGN_CENTER);

    mkHeader(s, WIN_SIMPLE, nullptr);              // BACK top-left like every screen
    mkLabel(s, 14, 50, F_SM, C_GRAY, "MODE");
    S.modeBox = mkBox(s, 10, 68, 100, 54, 12, C_PANEL_TOP, C_LIME, 2);
    setGrad(S.modeBox, HX(C_PANEL_TOP), HX(C_PANEL_BOT));
    S.modeLbl = lv_label_create(S.modeBox);
    lv_obj_set_style_text_font(S.modeLbl, F_LG, 0);
    lv_label_set_text(S.modeLbl, "MID"); lv_obj_center(S.modeLbl);

    S.clock = mkLabel(s, 370, 12, F_MD, C_WHITE, "", 100, LV_TEXT_ALIGN_RIGHT);
    mkSegBar(S.batt, s, 10, 268, 104, 12, 10, 3, 2);
    S.battLbl = mkLabel(s, 10, 284, F_SM, C_GRAY, "BATT 0%");
    mkLabel(s, 230, 298, F_SM, C_GRAY, "TAP ANYWHERE TO RETURN", 242, LV_TEXT_ALIGN_RIGHT);
    navZone(WIN_SIMPLE, 0, 0, SW, SH, NAV_BACK);   // any tap returns to the dash
}

// ============================================================================
// SCREEN: WHEELIE (WIN_WHEELIE)
// ============================================================================
static struct {
    ArcGauge g;
    lv_obj_t *cutNear, *pitch, *stat, *tare, *setVal, *rider;
    lv_obj_t *thrLbl, *thrOut, *thrIn;
    Btn gov, mode, hMinus, hPlus, tests, lift;
    lv_obj_t *holdLbl, *holdVal;
    lv_obj_t *mph;
} W;
extern float lastThrottleV, lastDacV, lastReqV;   // main.cpp throttle loop
extern bool  dacOk;
// Rider icon pivots on its rear-wheel contact patch. The artwork already sits at ~31 deg
// nose-up, so it is rotated +31 deg (clockwise) to look level at 0 deg pitch.
#define RIDER_ART_DEG  31.0f
#define RIDER_PIV_X    16      // rear wheel contact, px inside the 73x74 image (mirrored art)
#define RIDER_PIV_Y    73
#define RIDER_AT_X     48      // where that contact point sits on screen
#define RIDER_AT_Y     206

static void buildWheelie() {
    const ActiveWindow W_ = WIN_WHEELIE;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, nullptr, WIN_WHEELIE, "GOVERNOR", WIN_TRAINER, "TRAINER");
    mkGauge(W.g, s, 240, 214, 128, 104, 180.0f, 180.0f, 60);
    W.g.nCols = 3; W.g.markFrac = 0.8f;
    W.cutNear = mkLabel(s, 360, 116, F_MD, C_WHITE, "");          // beside the set-point marker
    mkLabel(s, 104, 220, F_SM, C_GRAY, "0");
    W.pitch = mkLabel(s, 120, 142, F_N56, C_LIME, "0.0", 240, LV_TEXT_ALIGN_CENTER);
    mkLabel(s, 210, 200, F_SM, C_GRAY, "DEG", 60, LV_TEXT_ALIGN_CENTER);
    W.mph = mkLabel(s, 140, 214, F_B32, C_WHITE, "-- MPH", 200, LV_TEXT_ALIGN_CENTER);   // road speed under the angle
    W.tare = mkLabel(s, 140, 112, F_LG, C_CYAN, "TARE ZERO!", 200, LV_TEXT_ALIGN_CENTER);
    W.rider = mkLabel(s, 110, 80, F_SM, C_WHITE, "", 260, LV_TEXT_ALIGN_CENTER);   // selected rider + power cap

    W.stat = mkLabel(s, 12, 48, F_LG, C_GRAY, "");
    // live throttle readout: what goes to the controller (OUT) and what the hand asks for (IN)
    W.thrLbl = mkLabel(s, 176, 56, F_SM, C_GRAY, "OUT");
    W.thrOut = mkLabel(s, 206, 48, F_LG, C_WHITE, "", 100, LV_TEXT_ALIGN_RIGHT);
    W.thrIn  = mkLabel(s, 312, 56, F_SM, C_GRAY, "");

    // (tilting rider icon removed: rotating an image is the slowest thing LVGL draws)

    mkLabel(s, 386, 8, F_SM, C_CYAN, "SET ANGLE");
    W.setVal = mkLabel(s, 384, 24, F_XL, C_WHITE, "");
    mkLabel(s, 386, 68, F_SM, C_GRAY, "DEGREES");

    btnZ(W_, s, 6,   250, 72, 54, C_BTN, C_LIME,   C_LIME,   F_MD, "ZERO",  48, 140);
    btnZ(W_, s, 84,  250, 84, 54, C_BTN, C_ORANGE, C_ORANGE, F_MD, "CALIB", 144, 140);
    btnZ(W_, s, 174, 250, 56, 54, C_BTN, C_CYAN,   C_CYAN,   F_LG, "-",     493, 94);
    btnZ(W_, s, 236, 250, 56, 54, C_BTN, C_CYAN,   C_CYAN,   F_LG, "+",     547, 94);
    btnZ(W_, s, 298, 250, 68, 54, C_BTN, C_YELLOW, C_YELLOW, F_SM, "TYPE",  604, 94);
    W.gov = btnZ(W_, s, 372, 250, 102, 54, C_BTN, C_RED, C_RED, F_MD, "GOV: OFF", 550, 140);

    // ---- WHEELIE HOLD controls (right column): mode toggle + hold target -/+ ----
    W.mode    = btnZ(W_, s, 392, 96, 84, 40, C_BTN, C_CYAN, C_CYAN, F_SM, "LIMIT", 250, 20);
    W.holdLbl = mkLabel(s, 394, 142, F_SM, C_GRAY, "HOLD AT");
    W.holdVal = mkLabel(s, 392, 158, F_LG, C_WHITE, "", 84, LV_TEXT_ALIGN_CENTER);
    W.hMinus  = btnZ(W_, s, 392, 196, 40, 44, C_BTN, C_CYAN, C_CYAN, F_LG, "-", 250, 40);
    W.hPlus   = btnZ(W_, s, 436, 196, 40, 44, C_BTN, C_CYAN, C_CYAN, F_LG, "+", 250, 60);
    // left column: LIFT (HOLD mode only) and the TESTS page (stand x8, test speed, ground REGEN / EASE, ANGLE TEST)
    W.lift    = btnZ(W_, s, 6, 120, 96, 54, C_BTN, C_LIME, C_LIME, F_SM, "", 250, 170);
    W.tests   = btnZ(W_, s, 6, 186, 96, 54, C_BTN, C_ORANGE, C_ORANGE, F_SM, "TESTS", NAV_TO(WIN_TESTS), 0);
}

// ============================================================================
// SCREEN: TESTS (WIN_TESTS) - stand x8, ground REGEN / EASE, ANGLE TEST.
// Leaving this page stops a running test. Tests need the governor in LIMIT mode and a 100 % rider.
// ============================================================================
bool angleFresh(); bool standAutoRunning(); uint8_t standAutoRun(); const char* standAutoPhase(); uint8_t standAutoGround();
uint16_t standSelRpmGet(); uint8_t standSelGndMphGet();   // main.cpp
static struct {
    lv_obj_t *stat, *ang, *mph, *rpm, *note;
    Btn speed, autoT, gCoast, gBrake, gAngle;
} TS;
static void buildTests() {
    const ActiveWindow W_ = WIN_TESTS;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "TESTS");
    TS.stat = mkLabel(s, 12, 50, F_LG, C_GRAY, "", 222);
    mkLabel(s, 12, 92, F_SM, C_GRAY, "ANGLE");
    TS.ang  = mkLabel(s, 6, 106, F_N56, C_LIME, "0.0", 200, LV_TEXT_ALIGN_CENTER);
    mkLabel(s, 186, 140, F_SM, C_GRAY, "DEG");
    TS.mph  = mkLabel(s, 6, 178, F_B32, C_WHITE, "-- MPH", 222, LV_TEXT_ALIGN_CENTER);
    TS.rpm  = mkLabel(s, 6, 216, F_MD, C_GRAY, "", 222, LV_TEXT_ALIGN_CENTER);
    TS.speed  = btnZ(W_, s, 240, 48, 234, 58, C_BTN, C_YELLOW, C_YELLOW, F_SM, "", 250, 80);
    TS.autoT  = btnZ(W_, s, 240, 114, 114, 58, C_BTN, C_ORANGE, C_ORANGE, F_SM, "STAND x8", 250, 100);
    TS.gCoast = btnZ(W_, s, 360, 114, 114, 58, C_BTN, C_LIME, C_LIME, F_SM, "GND REGEN", 250, 120);
    TS.gBrake = btnZ(W_, s, 240, 180, 114, 58, C_BTN, C_RED, C_RED, F_SM, "GND EASE", 250, 140);
    TS.gAngle = btnZ(W_, s, 360, 180, 114, 58, C_BTN, C_CYAN, C_CYAN, F_SM, "ANGLE TEST", 250, 160);
    TS.note = mkLabel(s, 12, 252, F_SM, C_GRAY, "", 462);
}
static void updateTests(float pitch) {
    setTextF(TS.ang, "%.1f", pitch); setTextCol(TS.ang, angleFresh() ? C_LIME : C_GRAY);
    {   static int lastMph = -2;
        int m = fd.commsActive ? (int)lroundf(constrain(fd.vehicleSpeed, 0.0f, 199.0f)) : -1;
        if (m != lastMph) { lastMph = m; if (m < 0) setText(TS.mph, "-- MPH"); else setTextF(TS.mph, "%d MPH", m); } }
    if (fd.commsActive) setTextF(TS.rpm, "%u RPM", (unsigned)fd.motorRPM); else setText(TS.rpm, "NO CONTROLLER LINK");
    {   static char tb[40]; snprintf(tb, sizeof(tb), "TEST SPEED\n%u RPM  /  GND %u MPH", (unsigned)standSelRpmGet(), (unsigned)standSelGndMphGet());
        styleBtn(TS.speed, C_BTN, C_YELLOW, C_YELLOW, tb); }
    bool ar = standAutoRunning(); uint8_t gm = standAutoGround(); bool st = ar && !gm;
    styleBtn(TS.autoT, st ? C_ORANGE : C_BTN, C_ORANGE, st ? C_INK : C_ORANGE, st ? "STOP" : "STAND x8");
    styleBtn(TS.gCoast, gm == 1 ? C_LIME : C_BTN, C_LIME, gm == 1 ? C_INK : C_LIME, gm == 1 ? "STOP" : "GND REGEN");
    styleBtn(TS.gBrake, gm == 2 ? C_RED : C_BTN, C_RED, gm == 2 ? C_INK : C_RED, gm == 2 ? "STOP" : "GND EASE");
    styleBtn(TS.gAngle, gm == 3 ? C_CYAN : C_BTN, C_CYAN, gm == 3 ? C_INK : C_CYAN, gm == 3 ? "STOP" : "ANGLE TEST");
    if (govOffline) { setText(TS.stat, "GOV OFFLINE!"); setTextCol(TS.stat, C_RED); }
    else if (ar && gm == 3) { setTextF(TS.stat, "ANGLE %s", standAutoPhase()); setTextCol(TS.stat, C_ORANGE); }
    else if (ar && gm) { setTextF(TS.stat, "GND %s %s", gm == 2 ? "EASE" : "REGEN", standAutoPhase()); setTextCol(TS.stat, C_ORANGE); }
    else if (ar) { setTextF(TS.stat, "AUTO %u/8 %s", (unsigned)standAutoRun(), standAutoPhase()); setTextCol(TS.stat, C_ORANGE); }
    else { setText(TS.stat, "READY"); setTextCol(TS.stat, C_GRAY); }
    if (govMode != GOV_MODE_LIMIT) { setText(TS.note, "GOVERNOR IS IN HOLD MODE: SET LIMIT ON THE GOVERNOR PAGE TO TEST"); setTextCol(TS.note, C_YELLOW); }
    else if (throttleBypass) { setText(TS.note, "BYPASS IS ON: TESTS NEED THE DASH THROTTLE"); setTextCol(TS.note, C_YELLOW); }
    else if (riderPowerPct < 100) { setTextF(TS.note, "RIDER %s HAS %u%% POWER: TESTS NEED A 100%% RIDER", riderName[riderCur], (unsigned)riderPowerPct); setTextCol(TS.note, C_YELLOW); }
    else { setText(TS.note, "STAND x8: REAR WHEEL OFF THE GROUND\nGND / ANGLE: RIDER ON, ONE RUN PER TAP\nLEAVING THIS PAGE STOPS A TEST"); setTextCol(TS.note, C_GRAY); }
}

// ============================================================================
// SCREEN: FARDRIVER PARAMETERS (WIN_FD_SETTINGS) — v1.3 card layout
//   selectedFdCategory == -1 : grid of 13 category tiles (FarDriver app pages)
//   category page           : two columns of cards (slider + -/+, < > selector, or on/off switch)
//   curve page              : 18 bars, 500..9000 RPM, drag up/down to edit
// Tap actions reach main.cpp as legacy codes: FDA_TILE + cat, FDA_CARD + param (ly = action),
// FDA_CURVE + point (ly = action). Slider / bar drags are handled here (uiFdDrag*).
// ============================================================================
#define FS_VIEW_Y0 42
#define FS_VIEW_H  (SH - FS_VIEW_Y0)
#define FS_TILE_W  90
#define FS_TILE_H  86
#define FS_CARD_W  231
#define FS_CARD_H  84
#define FS_CARD_PITCH 90
#define FS_CARD_TOP 46               // first card row top (screen y, before scrolling)
#define CARD_POOL  12
// card-relative geometry
#define CD_MINUS_X 148
#define CD_PLUS_X  190
#define CD_BTN_W   38
#define CD_BTN_Y   20
#define CD_BTN_H   34
#define CD_TRACK_X 12
#define CD_TRACK_W 207
#define CD_TRACK_Y 66
// curve chart geometry (screen)
#define CV_X0      14
#define CV_SLOT    25
#define CV_BAR_W   17
#define CV_TOP     72
#define CV_BOT     238
#define CV_H       (CV_BOT - CV_TOP)

struct FdCard {
    lv_obj_t *root, *name, *val, *sub, *track, *fill, *knob, *sw, *swKnob, *badge;
    Btn minus, plus;
};
static struct {
    lv_obj_t* title;
    Btn       undo;
    Btn       regen;                  // REGEN tile only: ON / OFF (in place of the title)
    Btn       tiles[CAT_COUNT + 2];
    lv_obj_t* tileCount[CAT_COUNT + 2];
    lv_obj_t* cards;                  // container (clips cards to the content area)
    FdCard    card[CARD_POOL];
    int       cardParam[CARD_POOL];   // which parameter each pooled card shows (-1 = hidden)
    lv_obj_t *sbTrack, *sbThumb;
    // curve page
    lv_obj_t *chart, *bar[FD_CURVE_POINTS], *barLbl, *readout, *hint, *axis[FD_CURVE_POINTS / 2], *baseLine;
    Btn       cvBtn[5];
} FS;
static int fdCatFirstIdx[CAT_COUNT], fdCatN[CAT_COUNT];
int fdCurveSel = 8;                   // selected bar on a curve page (4500 RPM)

static void fdBuildIndex() {
    for (int c = 0; c < CAT_COUNT; c++) { fdCatFirstIdx[c] = -1; fdCatN[c] = 0; }
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        int c = fdParams[i].category;
        if (fdCatFirstIdx[c] < 0) fdCatFirstIdx[c] = i;
        fdCatN[c]++;
    }
}
int fdCatFirst(int c) { return (c >= 0 && c < CAT_COUNT) ? fdCatFirstIdx[c] : -1; }
int fdCatCount(int c) { return (c >= 0 && c < CAT_COUNT) ? fdCatN[c] : 0; }

static void fdValText(const FarDriverParam& P, char* b, size_t n) {
    if (P.type == PT_TOGGLE) { snprintf(b, n, "%s", P.val > 0.5f ? "ON" : "OFF"); return; }
    if (P.type == PT_ENUM) {
        int e = (int)lroundf(P.val); if (e < 0) e = 0; if (e > (int)P.maxVal) e = (int)P.maxVal;
        snprintf(b, n, "%s", P.opts ? P.opts[e] : "?"); return;
    }
    const char* u = P.unit && P.unit[0] ? P.unit : "";
    const char* sp = u[0] && u[0] != ':' ? " " : "";
    if (P.type == PT_FLOAT) {
        int dec = P.step < 0.099f ? 2 : (P.step < 0.99f ? 1 : 0);
        snprintf(b, n, "%.*f%s%s", dec, P.val, sp, u);
    } else snprintf(b, n, "%.0f%s%s", P.val, sp, u);
}

static void buildFdSettings() {
    const ActiveWindow W_ = WIN_FD_SETTINGS;
    lv_obj_t* s = scr[W_] = mkScreen();
    fdBuildIndex();
    mkHeader(s, W_, nullptr);
    FS.title = mkLabel(s, 112, 12, F_MD, C_WHITE, "PARAMETERS", 146);
    lv_label_set_long_mode(FS.title, LV_LABEL_LONG_DOT);
    FS.undo = btnZ(W_, s, 262, 4, 92, 34, C_BTN, C_YELLOW, C_YELLOW, F_SM, "UNDO", 460, 20);   // whole tile back to last SAVE
    // REGEN tile: one button turns regen OFF (Brake + Max Brake 0 / 0) or back ON (2 taps, wheel stopped)
    FS.regen = btnZ(W_, s, 112, 4, 144, 34, C_BTN, C_GRAY, C_GRAY, F_SM, "REGEN --", 440, 40);
    btnZ(W_, s, 360, 4, 114, 34, C_LIME, C_LIME, C_INK, F_MD, "SAVE", 576, 110);

    // ---- category tiles: 5 x 3 (13 categories + READ FROM CONTROLLER + BACKUP TO SD) ----
    for (int c = 0; c < CAT_COUNT + 2; c++) {
        int x = 6 + (c % 5) * 94, y = 46 + (c / 5) * 90;
        static const char* const XN[2] = { "READ FROM\nCTRL", "BACKUP\nTO SD" };
        bool act = c >= CAT_COUNT;
        uint32_t col = act ? C_WHITE : FD_CAT_COLORS[c];
        FS.tiles[c] = mkBtn(s, x, y, FS_TILE_W, FS_TILE_H, act ? C_PANEL_TOP : C_BTN, col, col, F_SM,
                            act ? XN[c - CAT_COUNT] : FD_CAT_NAMES[c], 12);
        lv_obj_set_style_text_align(FS.tiles[c].lbl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(FS.tiles[c].lbl, LV_ALIGN_CENTER, 0, -8);
        FS.tileCount[c] = mkLabel(FS.tiles[c].box, 0, 60, F_SM, C_GRAY, "", FS_TILE_W - 4, LV_TEXT_ALIGN_CENTER);
    }

    // ---- cards (pooled, clipped to the content area) ----
    FS.cards = mkBox(s, 0, FS_VIEW_Y0, SW, FS_VIEW_H, 0, 0, 0, 0, LV_OPA_TRANSP);
    for (int k = 0; k < CARD_POOL; k++) {
        FdCard& C = FS.card[k];
        C.root = mkPanel(FS.cards, 6, 0, FS_CARD_W, FS_CARD_H, C_BORDER, 1, 12);
        C.name = mkLabel(C.root, 10, 5, F_SM, C_CYAN, "", 124);
        lv_label_set_long_mode(C.name, LV_LABEL_LONG_DOT); lv_obj_set_height(C.name, 34);
        C.val  = mkLabel(C.root, 10, 38, F_LG, C_WHITE, "", 134);
        C.badge = mkLabel(C.root, 136, 3, F_SM, C_GRAY, "", 90, LV_TEXT_ALIGN_RIGHT);
        lv_label_set_long_mode(C.badge, LV_LABEL_LONG_DOT);
        C.sub  = mkLabel(C.root, 10, 64, F_SM, C_GRAY, "", 140);
        C.minus = mkBtn(C.root, CD_MINUS_X, CD_BTN_Y + 2, CD_BTN_W, CD_BTN_H - 2, C_BTN, C_CYAN, C_CYAN, F_LG, "-");
        C.plus  = mkBtn(C.root, CD_PLUS_X,  CD_BTN_Y + 2, CD_BTN_W, CD_BTN_H - 2, C_BTN, C_CYAN, C_CYAN, F_LG, "+");
        C.track = mkBox(C.root, CD_TRACK_X, CD_TRACK_Y, CD_TRACK_W, 8, 4, C_TRACK);
        C.fill  = mkBox(C.root, CD_TRACK_X, CD_TRACK_Y, 10, 8, 4, C_CYAN);
        C.knob  = mkBox(C.root, CD_TRACK_X, CD_TRACK_Y - 5, 18, 18, LV_RADIUS_CIRCLE, C_WHITE, C_CYAN, 2);
        C.sw     = mkBox(C.root, 157, 26, 62, 32, 16, C_TRACK, C_BORDER, 2);
        C.swKnob = mkBox(C.sw, 3, 3, 22, 22, LV_RADIUS_CIRCLE, C_WHITE);
        setHidden(C.root, true);
        FS.cardParam[k] = -1;
    }
    FS.sbTrack = mkBox(s, 474, FS_VIEW_Y0 + 6, 4, FS_VIEW_H - 12, 2, C_TRACK);
    FS.sbThumb = mkBox(s, 474, FS_VIEW_Y0 + 6, 4, 20, 2, C_CYAN);

    // ---- curve page ----
    FS.chart = mkPanel(s, 6, 44, 468, 218, C_BORDER, 1, 12);
    FS.hint    = mkLabel(s, 16, 50, F_SM, C_GRAY, "DRAG A BAR UP OR DOWN");
    FS.readout = mkLabel(s, 214, 48, F_MD, C_WHITE, "", 250, LV_TEXT_ALIGN_RIGHT);
    FS.baseLine = mkBox(s, 10, CV_BOT, 460, 1, 0, C_BORDER);
    for (int i = 0; i < FD_CURVE_POINTS; i++)
        FS.bar[i] = mkBox(s, CV_X0 + i * CV_SLOT + 4, CV_BOT - 10, CV_BAR_W, 10, 3, C_ORANGE);
    for (int j = 0; j < FD_CURVE_POINTS / 2; j++) {
        char t[6]; snprintf(t, sizeof(t), "%dk", j + 1);
        FS.axis[j] = mkLabel(s, CV_X0 + (2 * j + 1) * CV_SLOT - 6, CV_BOT + 3, F_SM, C_GRAY, t, CV_SLOT + 12, LV_TEXT_ALIGN_CENTER);
    }
    FS.barLbl = mkLabel(s, 0, 0, F_SM, C_WHITE, "", 44, LV_TEXT_ALIGN_CENTER);
    static const char* const CVL[5] = { "-", "+", "SET", "ALL -5", "ALL +5" };
    static const int CVX[5] = { 6, 82, 158, 254, 364 }, CVW[5] = { 70, 70, 90, 104, 110 };
    for (int b = 0; b < 5; b++)
        FS.cvBtn[b] = mkBtn(s, CVX[b], 268, CVW[b], 46, C_BTN, b == 2 ? C_YELLOW : C_CYAN, b == 2 ? C_YELLOW : C_CYAN,
                            b < 2 ? F_LG : F_MD, CVL[b]);
}

// ---- geometry helpers shared by tap mapping, drags and drawing ----
static int fdCardAt(int x, int y, int& rx, int& ry) {     // -> parameter index under (x,y) on a card page
    int c = selectedFdCategory;
    if (c < 0 || fdCatIsCurve(c) || y < FS_VIEW_Y0) return -1;
    int col = x < 237 ? 0 : 1;
    int cx = col ? 243 : 6;
    int rel = y - FS_CARD_TOP + scrollOffsetY;
    if (rel < 0) return -1;
    int row = rel / FS_CARD_PITCH;
    ry = rel % FS_CARD_PITCH; rx = x - cx;
    if (ry >= FS_CARD_H || rx < 0 || rx >= FS_CARD_W) return -1;
    int n = row * 2 + col;
    if (n >= fdCatCount(c)) return -1;
    return fdCatFirst(c) + n;
}
static int fdBarAt(int x) {
    int b = (x - CV_X0) / CV_SLOT;
    return b < 0 ? 0 : (b >= FD_CURVE_POINTS ? FD_CURVE_POINTS - 1 : b);
}

static bool fdMapTap(int16_t x, int16_t y, int16_t& lx, int16_t& ly) {
    int c = selectedFdCategory;
    if (c < 0) {                                          // tile grid
        if (y < 44) return false;
        int col = (x - 6) / 94, row = (y - 46) / 90;
        if (col < 0 || col > 4 || row < 0 || row > 2) return false;
        int t = row * 5 + col;
        if (t >= CAT_COUNT + 2) return false;
        lx = FDA_TILE + t; ly = 0; return true;
    }
    if (fdCatIsCurve(c)) {                                // curve page buttons (bars use the drag path)
        if (y < 266) return false;
        static const int CVX[5] = { 6, 82, 158, 254, 364 }, CVW[5] = { 70, 70, 90, 104, 110 };
        static const int ACT[5] = { 1, 2, 3, 6, 7 };
        for (int b = 0; b < 5; b++)
            if (x >= CVX[b] - 2 && x < CVX[b] + CVW[b] + 2) { lx = FDA_CURVE + fdCurveSel; ly = ACT[b]; return true; }
        return false;
    }
    int rx, ry, i = fdCardAt(x, y, rx, ry);
    if (i < 0) return false;
    const FarDriverParam& P = fdParams[i];
    lx = FDA_CARD + i;
    if (ry < 22 && rx >= 136 && fdEdited(i)) { ly = 6; return true; }  // the UNDO badge
    if (P.type == PT_TOGGLE) { ly = 4; return true; }
    bool inBtns = ry >= CD_BTN_Y - 6 && ry < CD_BTN_Y + CD_BTN_H + 6;
    if (inBtns && rx >= CD_MINUS_X - 3 && rx < CD_MINUS_X + CD_BTN_W + 1) { ly = 1; return true; }
    if (inBtns && rx >= CD_PLUS_X - 1 && rx < CD_PLUS_X + CD_BTN_W + 4)   { ly = 2; return true; }
    if (P.type == PT_ENUM) { ly = 5; return true; }
    if (ry < 58 && rx < CD_MINUS_X - 4) { ly = 3; return true; }       // tap the number -> keypad
    return false;                                         // slider band: handled by the drag path
}
bool uiFdListArea(int16_t x, int16_t y) {
    return selectedFdCategory >= 0 && !fdCatIsCurve(selectedFdCategory) && y >= FS_VIEW_Y0;
}

// ---- drags: card sliders and curve bars ----
static int  dragParam = -1;      // slider being dragged
static bool dragCurve = false, dragMoved = false;
static int16_t dragY0 = 0;
static void fdSliderSet(int i, int rx) {
    const FarDriverParam& P = fdParams[i];
    float f = (float)(rx - CD_TRACK_X) / CD_TRACK_W; f = f < 0 ? 0 : (f > 1 ? 1 : f);
    fdSetVal(i, P.minVal + f * (P.maxVal - P.minVal));
    fdTouch(i);                                       // changed by hand
}
static void fdCurveSet(int16_t x, int16_t y) {
    int b = fdBarAt(x); fdCurveSel = b;
    int i = fdCatFirst(selectedFdCategory) + b;
    float f = (float)(CV_BOT - y) / CV_H; f = f < 0 ? 0 : (f > 1 ? 1 : f);
    fdSetVal(i, selectedFdCategory == CAT_REGEN_CURVE ? -f * 100.0f : f * 100.0f);
}
bool uiFdDragBegin(int16_t x, int16_t y) {
    dragParam = -1; dragCurve = false; dragMoved = false;
    int c = selectedFdCategory;
    if (c < 0) return false;
    if (fdCatIsCurve(c)) {
        if (y >= CV_TOP - 14 && y <= CV_BOT + 18 && x >= 8 && x <= 472) {
            dragCurve = true; dragY0 = y; fdCurveSel = fdBarAt(x); return true;
        }
        return false;
    }
    int rx, ry, i = fdCardAt(x, y, rx, ry);
    if (i < 0) return false;
    const FarDriverParam& P = fdParams[i];
    if ((P.type == PT_INT || P.type == PT_FLOAT) && ry >= 58) { dragParam = i; fdSliderSet(i, rx); return true; }
    return false;
}
void uiFdDragMove(int16_t x, int16_t y) {
    if (dragCurve) {
        if (!dragMoved && abs(y - dragY0) < 6) { fdCurveSel = fdBarAt(x); return; }
        dragMoved = true; fdCurveSet(x, y);
    } else if (dragParam >= 0) {
        int cx = (x < 237) ? 6 : 243;
        fdSliderSet(dragParam, x - cx);
    }
}
void uiFdDragEnd() { dragParam = -1; dragCurve = false; }

// ---- drawing ----
static void fdDrawCard(FdCard& C, int i) {
    const FarDriverParam& P = fdParams[i];
    char b[40];
    bool edited = fdEdited(i);
    setBorderCol(C.root, edited ? C_YELLOW : C_BORDER);
    if (edited) {   // changed since the last SAVE: the badge becomes this card's UNDO (tap it)
        if (P.type == PT_INT || P.type == PT_FLOAT) {
            int dec = P.type == PT_FLOAT ? (P.step < 0.099f ? 2 : (P.step < 0.99f ? 1 : 0)) : 0;
            char t[32]; snprintf(t, sizeof(t), "UNDO %.*f", dec, fdBase[i]); setText(C.badge, t);
        } else setText(C.badge, "UNDO");
        setTextCol(C.badge, C_ORANGE);
    } else
    {   // controller badge: what the controller says for this setting (stage 1, read-only)
        float cv;
        if (!fdIsMapped(i))             { setText(C.badge, "DASH ONLY"); setTextCol(C.badge, 0x3A4654); }
        else if (!fdCtrlValue(i, cv))   { setText(C.badge, "NOT READ");  setTextCol(C.badge, C_GRAY); }
        else if (fabsf(cv - P.val) < P.step * 0.5f + 0.001f) { setText(C.badge, "= CTRL"); setTextCol(C.badge, C_LIME); }
        else {
            char cb[32];
            if (P.type == PT_INT || P.type == PT_FLOAT) {        // number only, no unit: keeps the badge short
                int dec = P.type == PT_FLOAT ? (P.step < 0.099f ? 2 : (P.step < 0.99f ? 1 : 0)) : 0;
                snprintf(cb, sizeof(cb), "%.*f", dec, cv);
            } else { FarDriverParam tmp = P; tmp.val = cv; fdValText(tmp, cb, sizeof(cb)); }
            char t[40]; snprintf(t, sizeof(t), "CTRL %s", cb);
            setText(C.badge, t); setTextCol(C.badge, C_YELLOW);
        }
    }
    setText(C.name, P.name);
    fdValText(P, b, sizeof(b));
    bool num = P.type == PT_INT || P.type == PT_FLOAT, en = P.type == PT_ENUM, tg = P.type == PT_TOGGLE;
    setText(C.val, b);
    {   // option names are long: smaller type for them
        const lv_font_t* f = en ? F_MD : F_LG;
        if (lv_obj_get_style_text_font(C.val, 0) != f) { lv_obj_set_style_text_font(C.val, f, 0); lv_obj_set_y(C.val, en ? 42 : 38); }
    }
    setHidden(C.minus.box, tg); setHidden(C.plus.box, tg);
    setHidden(C.track, !num); setHidden(C.fill, !num); setHidden(C.knob, !num);
    setHidden(C.sw, !tg); setHidden(C.sub, !en);
    if (num) {
        styleBtn(C.minus, C_BTN, C_CYAN, C_CYAN, "-"); styleBtn(C.plus, C_BTN, C_CYAN, C_CYAN, "+");
        setTextCol(C.val, C_WHITE);
        float f = (P.maxVal > P.minVal) ? (P.val - P.minVal) / (P.maxVal - P.minVal) : 0;
        f = f < 0 ? 0 : (f > 1 ? 1 : f);
        int w = 8 + (int)(f * (CD_TRACK_W - 8));
        if (lv_obj_get_width(C.fill) != w) lv_obj_set_width(C.fill, w);
        int kx = CD_TRACK_X + (int)(f * (CD_TRACK_W - 18));
        if (lv_obj_get_x(C.knob) != kx) lv_obj_set_x(C.knob, kx);
    } else if (en) {
        styleBtn(C.minus, C_BTN, C_YELLOW, C_YELLOW, "<"); styleBtn(C.plus, C_BTN, C_YELLOW, C_YELLOW, ">");
        setTextCol(C.val, C_YELLOW);
        setTextF(C.sub, "%d / %d", (int)lroundf(P.val) + 1, (int)P.maxVal + 1);
    } else {
        bool on = P.val > 0.5f;
        setTextCol(C.val, on ? C_LIME : C_GRAY);
        setFill(C.sw, on ? C_LIME : C_TRACK); setBorderCol(C.sw, on ? C_LIME : C_BORDER);
        int kx = on ? 35 : 3;
        if (lv_obj_get_x(C.swKnob) != kx) lv_obj_set_x(C.swKnob, kx);
    }
}

static void updateFdSettings() {
    int c = selectedFdCategory;
    bool grid = c < 0, curve = !grid && fdCatIsCurve(c), cards = !grid && !curve;
    setText(FS.title, grid ? "PARAMETERS" : FD_CAT_TITLES[c]);
    {   bool rg = c == CAT_REGEN;
        setHidden(FS.title, rg); setHidden(FS.regen.box, !rg);
        if (rg) { int rs = fdRegenState();                         // what the CONTROLLER has now (0x30 / 0x31)
            if (rs > 0)       styleBtn(FS.regen, C_BTN, C_LIME, C_LIME, "REGEN: ON");
            else if (rs == 0) styleBtn(FS.regen, C_ORANGE, C_ORANGE, C_INK, "REGEN: OFF");
            else              styleBtn(FS.regen, C_BTN, C_GRAY, C_GRAY, "REGEN --"); } }
    {
        int ed = grid ? 0 : fdCatEdits(c);
        setHidden(FS.undo.box, grid || ed == 0);
        if (ed) { char t[16]; snprintf(t, sizeof(t), "UNDO %d", ed); styleBtn(FS.undo, C_BTN, C_YELLOW, C_YELLOW, t); }
    }

    for (int t = 0; t < CAT_COUNT + 2; t++) {
        setHidden(FS.tiles[t].box, !grid);
        if (!grid) continue;
        if (t < CAT_COUNT) {
            int ed = fdCatEdits(t);
            if (ed) { setTextF(FS.tileCount[t], "%d CHANGED", ed); setTextCol(FS.tileCount[t], C_YELLOW); }
            else { setTextF(FS.tileCount[t], fdCatIsCurve(t) ? "%d POINTS" : "%d SETTINGS", fdCatCount(t)); setTextCol(FS.tileCount[t], C_GRAY); }
        }
        else if (!fd.commsActive && fdMemSeenCount() == 0) { setText(FS.tileCount[t], "NO LINK"); setTextCol(FS.tileCount[t], C_RED); }
        else if (t == FD_TILE_READ) { setTextF(FS.tileCount[t], "%d/%d", fdMappedSeen(), fdMappedCount()); setTextCol(FS.tileCount[t], C_LIME); }
        else { setTextF(FS.tileCount[t], "%d WORDS", fdMemSeenCount()); setTextCol(FS.tileCount[t], C_LIME); }
    }

    // ---- cards ----
    setHidden(FS.cards, !cards);
    bool showSb = false;
    if (cards) {
        int n = fdCatCount(c), rows = (n + 1) / 2;
        int contentH = rows * FS_CARD_PITCH + 4, viewH = SH - FS_CARD_TOP;
        maxScrollOffset = contentH > viewH ? contentH - viewH : 0;
        if (scrollOffsetY > maxScrollOffset) scrollOffsetY = maxScrollOffset;
        if (scrollOffsetY < 0) scrollOffsetY = 0;
        int k = 0;
        for (int j = 0; j < n && k < CARD_POOL; j++) {
            int y = FS_CARD_TOP + (j / 2) * FS_CARD_PITCH - scrollOffsetY;
            if (y + FS_CARD_H < FS_VIEW_Y0 || y > SH) continue;
            FdCard& C = FS.card[k++];
            setHidden(C.root, false);
            int x = (j & 1) ? 243 : 6;
            if (lv_obj_get_x(C.root) != x) lv_obj_set_x(C.root, x);
            setY(C.root, y - FS_VIEW_Y0);
            fdDrawCard(C, fdCatFirst(c) + j);
        }
        for (; k < CARD_POOL; k++) setHidden(FS.card[k].root, true);
        showSb = maxScrollOffset > 0;
        if (showSb) {
            int trackH = FS_VIEW_H - 12, sbH = trackH * viewH / contentH; if (sbH < 20) sbH = 20;
            if (lv_obj_get_height(FS.sbThumb) != sbH) lv_obj_set_height(FS.sbThumb, sbH);
            setY(FS.sbThumb, FS_VIEW_Y0 + 6 + (trackH - sbH) * scrollOffsetY / maxScrollOffset);
        }
    }
    setHidden(FS.sbTrack, !showSb); setHidden(FS.sbThumb, !showSb);

    // ---- curve ----
    setHidden(FS.chart, !curve); setHidden(FS.hint, !curve); setHidden(FS.readout, !curve);
    setHidden(FS.baseLine, !curve); setHidden(FS.barLbl, !curve);
    for (int j = 0; j < FD_CURVE_POINTS / 2; j++) setHidden(FS.axis[j], !curve);
    for (int b = 0; b < 5; b++) setHidden(FS.cvBtn[b].box, !curve);
    for (int i = 0; i < FD_CURVE_POINTS; i++) setHidden(FS.bar[i], !curve);
    if (curve) {
        bool regen = c == CAT_REGEN_CURVE;
        int first = fdCatFirst(c);
        if (fdCurveSel < 0 || fdCurveSel >= FD_CURVE_POINTS) fdCurveSel = 8;
        for (int i = 0; i < FD_CURVE_POINTS; i++) {
            float v = fabsf(fdParams[first + i].val);
            int h = 4 + (int)(v / 100.0f * (CV_H - 4));
            lv_obj_t* br = FS.bar[i];
            if (lv_obj_get_height(br) != h) { lv_obj_set_height(br, h); lv_obj_set_y(br, CV_BOT - h); }
            uint32_t col = i == fdCurveSel ? C_WHITE : (regen ? C_LIME : C_ORANGE);
            lv_color_t n = HX(col);
            if (!lv_color_eq(lv_obj_get_style_bg_color(br, 0), n)) lv_obj_set_style_bg_color(br, n, 0);
        }
        const FarDriverParam& P = fdParams[first + fdCurveSel];
        setTextF(FS.readout, "%d RPM   %.0f %%", (fdCurveSel + 1) * 500, P.val);
        setTextF(FS.barLbl, "%.0f", P.val);
        int bh = lv_obj_get_height(FS.bar[fdCurveSel]);
        lv_obj_set_pos(FS.barLbl, CV_X0 + fdCurveSel * CV_SLOT + 4 + CV_BAR_W / 2 - 22, CV_BOT - bh - 18);
    }
}

// ============================================================================
// SCREENS: PHASE / LINE CURRENT TUNERS
// ============================================================================
struct Tuner { lv_obj_t* val; Btn presets[4]; const uint16_t* pv; uint32_t col; };
static const uint16_t PHASE_PRESETS[4] = { 150, 200, 250, 300 };
static const uint16_t LINE_PRESETS[4]  = { 60, 90, 120, 150 };
static Tuner TP, TL;

static void buildTuner(Tuner& T, ActiveWindow w, const char* title, uint32_t col, const uint16_t* presets) {
    lv_obj_t* s = scr[w] = mkScreen();
    T.pv = presets; T.col = col;
    mkModal(s, w, col, title, col);
    T.val = mkLabel(s, 24, 76, F_XL, C_WHITE, "");
    btnZ(w, s, 24, 148, 196, 46, C_BTN, C_YELLOW, C_YELLOW, F_MD, "TYPE VALUE", 90, 100);
    btnZ(w, s, 236, 70, 224, 62, C_LIME, C_LIME, C_INK, F_MD, "SAVE & APPLY", 517, 78);
    btnZ(w, s, 236, 148, 224, 46, C_BTN, C_BORDER, C_WHITE, F_SM, "DISCARD", 517, 126);
    mkLabel(s, 24, 210, F_SM, C_GRAY, "PRESETS");
    for (int i = 0; i < 4; i++) {
        char b[6]; snprintf(b, sizeof(b), "%d", presets[i]);
        T.presets[i] = btnZ(w, s, 24 + i * 110, 232, 100, 64, C_BTN, col, C_WHITE, F_LG, b, 175 + i * 60 + 27, 125);
    }
}

// ============================================================================
// SCREEN: MODE SELECT
// ============================================================================
static Btn MS[5];
static void buildModeSelect() {
    const ActiveWindow W_ = WIN_MODE_SELECT;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkModal(s, W_, C_LIME, "SELECT DRIVE MODE", C_WHITE);
    const char* modeNames[] = { "PARK", "ECO", "MID", "SPORT", "REV" };
    for (int i = 0; i < 5; i++) {
        int x = i < 3 ? 18 + i * 150 : 18 + (i - 3) * 225, w = i < 3 ? 144 : 219, y = i < 3 ? 70 : 190;
        MS[i] = btnZ(W_, s, x, y, w, 110, C_PANEL_TOP, C_BORDER, C_WHITE, F_LG, modeNames[i], 25 + i * 120 + 55, 100, 12);
    }
}

// ============================================================================
// SCREEN: TEMPERATURE LIMITS
// ============================================================================
static lv_obj_t *TT_ctrl, *TT_mtr;
static void buildTempTune() {
    const ActiveWindow W_ = WIN_TEMP_TUNE;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkModal(s, W_, C_YELLOW, "TEMPERATURE ALERTS", C_YELLOW);
    static const char* lbl[4] = { "-5", "-1", "+1", "+5" };
    mkLabel(s, 24, 74, F_MD, C_CYAN, "CONTROLLER");
    TT_ctrl = mkLabel(s, 24, 98, F_LG, C_CYAN, "");
    for (int k = 0; k < 4; k++) btnZ(W_, s, 168 + k * 74, 72, 66, 58, C_BTN, C_CYAN, C_CYAN, F_MD, lbl[k], 240 + k * 54 + 24, 74);
    mkLabel(s, 24, 152, F_MD, C_LIME, "MOTOR");
    TT_mtr = mkLabel(s, 24, 176, F_LG, C_LIME, "");
    for (int k = 0; k < 4; k++) btnZ(W_, s, 168 + k * 74, 150, 66, 58, C_BTN, C_LIME, C_LIME, F_MD, lbl[k], 240 + k * 54 + 24, 128);
    btnZ(W_, s, 22, 228, 436, 70, C_LIME, C_LIME, C_INK, F_LG, "SAVE", 540, 100, 12);
}

// ============================================================================
// SCREEN: WHEELIE GOVERNOR SETUP (pitch tune)
// ============================================================================
static struct { lv_obj_t *modal, *title, *val, *live, *mode, *liveLbl, *lean, *guideBox, *guideT, *guideB; Btn gov, cal, minus, plus, type, zero; } PT;
int frameLinkText(char* buf, int n);
int angleSourceState();      // main.cpp: 0 no frame sensor, 2 frame not calibrated, 3 frame ready, 4 frame no signal
extern uint32_t calDoneAt;
int calLive(float& tilt, float& lean);
float relPitchNow();
bool standAutoRunning(); uint8_t standAutoRun(); const char* standAutoPhase(); uint8_t standAutoGround(); uint8_t standSelGet(); uint16_t standSelRpmGet(); uint8_t standSelGndMphGet();
extern volatile bool extSeen;
extern bool extCalibrated;
static void buildPitchTune() {
    const ActiveWindow W_ = WIN_PITCH_TUNE;
    lv_obj_t* s = scr[W_] = mkScreen();
    PT.modal = mkModal(s, W_, C_BORDER, "GOVERNOR SETUP", C_GRAY, &PT.title);
    PT.gov = btnZ(W_, s, 18, 70, 116, 58, C_BTN, C_RED, C_RED, F_MD, "GOV: OFF", 75, 74);
    PT.minus = btnZ(W_, s, 142, 70, 52, 58, C_BTN, C_CYAN, C_CYAN, F_LG, "-", 162, 74);
    PT.val = mkLabel(s, 194, 86, F_LG, C_WHITE, "", 96, LV_TEXT_ALIGN_CENTER);
    PT.plus = btnZ(W_, s, 290, 70, 52, 58, C_BTN, C_CYAN, C_CYAN, F_LG, "+", 300, 74);
    PT.type = btnZ(W_, s, 350, 70, 110, 58, C_BTN, C_YELLOW, C_YELLOW, F_MD, "TYPE", 361, 74);
    PT.cal  = btnZ(W_, s, 18, 140, 208, 58, C_BTN, C_ORANGE, C_ORANGE, F_MD, "CALIBRATE", 115, 130);
    PT.zero = btnZ(W_, s, 234, 140, 104, 58, C_BTN, C_LIME, C_LIME, F_MD, "ZERO", 265, 130);
    PT.liveLbl = mkLabel(s, 24, 214, F_MD, C_WHITE, "LIVE PITCH");
    PT.live = mkLabel(s, 24, 236, F_XL, C_WHITE, "");
    PT.lean = mkLabel(s, 24, 284, F_MD, C_GRAY, "");
    PT.mode = mkLabel(s, 18, 47, F_SM, C_GRAY, "", 442, LV_TEXT_ALIGN_CENTER);  // angle sensor status, strip under the header
    // step-by-step calibration guide: covers the top row while calibrating (and 8 s after it is saved)
    PT.guideBox = mkBox(s, 18, 66, 442, 66, 8, C_PANEL_TOP, C_YELLOW, 2);
    PT.guideT = mkLabel(PT.guideBox, 10, 4, F_MD, C_YELLOW, "");
    PT.guideB = mkLabel(PT.guideBox, 10, 28, F_SM, C_WHITE, "");
    lv_label_set_long_mode(PT.guideB, LV_LABEL_LONG_WRAP); lv_obj_set_width(PT.guideB, 420);
    setHidden(PT.guideBox, true);
    btnZ(W_, s, 234, 210, 226, 90, C_LIME, C_LIME, C_INK, F_LG, "SAVE & APPLY", 505, 74, 12);
}

// ============================================================================
// SCREEN: NUMERIC KEYPAD
// ============================================================================
static lv_obj_t *KP_title, *KP_entry, *KP_range;
static void buildKeypad() {
    const ActiveWindow W_ = WIN_KEYPAD;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkModal(s, W_, C_YELLOW, "", C_YELLOW, &KP_title, F_MD);
    lv_label_set_long_mode(KP_title, LV_LABEL_LONG_CLIP); lv_obj_set_width(KP_title, 340);
    KP_range = mkLabel(s, 124, 40, F_SM, C_YELLOW, "");
    KP_entry = mkLabel(s, 22, 64, F_XL, C_WHITE, "_", 360);
    // keys in a 4x3 grid: 1 2 3 4 / 5 6 7 8 / 9 0 . DEL  (legacy layout was 6x2)
    for (int i = 0; i < 12; i++) {
        int col = i % 4, row = i / 4;
        char l[2] = { KEYPAD_KEYS[i], 0 };
        int lx = 20 + (i % 6) * 86 + 40, ly = 58 + (i / 6) * 54 + 24;
        if (l[0] == '<') btnZ(W_, s, 16 + col * 92, 114 + row * 66, 86, 60, C_BTN, C_RED, C_RED, F_MD, "DEL", lx, ly);
        else             btnZ(W_, s, 16 + col * 92, 114 + row * 66, 86, 60, C_BTN, C_CYAN, C_WHITE, F_LG, l, lx, ly);
    }
    btnZ(W_, s, 386, 114, 80, 192, C_LIME, C_LIME, C_INK, F_LG, "OK", 580, 109, 12);
}

// ============================================================================
// TOP LAYER: touch ring + toast (shown above every screen)
// ============================================================================
static lv_obj_t *OV_ring, *OV_dot, *OV_toast, *OV_toastLbl;
static void buildOverlay() {
    lv_obj_t* top = lv_layer_top();
    OV_ring = mkBox(top, 0, 0, 26, 26, LV_RADIUS_CIRCLE, 0, C_YELLOW, 2, LV_OPA_TRANSP);
    OV_dot  = mkBox(top, 0, 0, 10, 10, LV_RADIUS_CIRCLE, 0, C_WHITE, 2, LV_OPA_TRANSP);
    OV_toast = mkBox(top, 0, 0, 10, 42, 12, C_LIME, C_WHITE, 2);
    setGrad(OV_toast, HX(C_LIME), lv_color_darken(HX(C_LIME), 50));
    lv_obj_set_width(OV_toast, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_hor(OV_toast, 16, 0);
    lv_obj_set_style_shadow_width(OV_toast, 18, 0);
    lv_obj_set_style_shadow_color(OV_toast, HX(C_LIME), 0);
    lv_obj_set_style_shadow_opa(OV_toast, LV_OPA_30, 0);
    lv_obj_set_height(OV_toast, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_ver(OV_toast, 9, 0);
    OV_toastLbl = lv_label_create(OV_toast);
    lv_obj_set_style_max_width(OV_toastLbl, 430, 0);
    lv_label_set_long_mode(OV_toastLbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(OV_toastLbl, F_MD, 0);
    lv_obj_set_style_text_color(OV_toastLbl, HX(C_INK), 0);
    lv_label_set_text(OV_toastLbl, "");
    lv_obj_align(OV_toastLbl, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_align(OV_toast, LV_ALIGN_BOTTOM_MID, 0, -12);
    setHidden(OV_ring, true); setHidden(OV_dot, true); setHidden(OV_toast, true);
}
static void updateOverlay() {
    bool ring = (lastTouchX >= 0 && millis() - touchFeedbackTimer < 350);
    setHidden(OV_ring, !ring); setHidden(OV_dot, !ring);
    if (ring) {
        lv_obj_set_pos(OV_ring, lastTouchX - 13, lastTouchY - 13);
        lv_obj_set_pos(OV_dot, lastTouchX - 5, lastTouchY - 5);
    }
    if (showSaveToast) {
        uint32_t dur = (toastMessage && strlen(toastMessage) > 30) ? 5000 : 1600;   // long messages stay up to be read
        if (millis() - toastTimer < dur) { setText(OV_toastLbl, toastMessage); setHidden(OV_toast, false); }
        else { showSaveToast = false; setHidden(OV_toast, true); }
    } else setHidden(OV_toast, true);
}

// ============================================================================
// SCREEN: MUSIC (WIN_MUSIC) — now playing + phone remote
// ============================================================================
static struct {
    lv_obj_t *disc, *ring, *src, *title, *artist, *state;
    Btn prev, play, next, vdn, vup;
} MU;

static void buildMusic() {
    const ActiveWindow W_ = WIN_MUSIC;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "MUSIC");
    mkPanel(s, 6, 42, 468, 128);
    mkLabel(s, 20, 48, F_SM, C_CYAN, "NOW PLAYING");
    MU.src = mkLabel(s, 260, 48, F_SM, C_GRAY, "", 200, LV_TEXT_ALIGN_RIGHT);

    // "vinyl" art: dark disc + accent ring that lights while playing
    MU.disc = mkBox(s, 24, 72, 88, 88, LV_RADIUS_CIRCLE, 0x1A222C, C_BORDER, 1);
    setGrad(MU.disc, HX(0x26313E), HX(0x0A0E13));
    mkBox(s, 49, 97, 38, 38, LV_RADIUS_CIRCLE, C_PANEL_BOT, C_BORDER, 1);
    mkLabel(s, 24, 105, F_ICON_S, C_GRAY, LV_SYMBOL_AUDIO, 88, LV_TEXT_ALIGN_CENTER);
    MU.ring = mkBox(s, 17, 65, 102, 102, LV_RADIUS_CIRCLE, 0, C_GRAY, 2, LV_OPA_TRANSP);

    MU.title  = mkLabel(s, 134, 74, F_LG, C_WHITE, "", 330);
    lv_label_set_long_mode(MU.title, LV_LABEL_LONG_DOT);
    MU.artist = mkLabel(s, 134, 106, F_MD, C_GRAY, "", 330);
    lv_label_set_long_mode(MU.artist, LV_LABEL_LONG_DOT);
    MU.state  = mkLabel(s, 134, 136, F_SM, C_GRAY, "");

    MU.prev = btnZ(W_, s, 6,   178, 112, 64, C_BTN, C_CYAN, C_CYAN, F_ICON, LV_SYMBOL_PREV, 450, 40, 12);
    MU.play = btnZ(W_, s, 124, 178, 232, 64, C_LIME, C_LIME, C_INK, F_ICON, LV_SYMBOL_PLAY, 527, 40, 12);
    MU.next = btnZ(W_, s, 362, 178, 112, 64, C_BTN, C_CYAN, C_CYAN, F_ICON, LV_SYMBOL_NEXT, 600, 40, 12);
    MU.vdn  = btnZ(W_, s, 6,   250, 231, 62, C_BTN, C_BORDER, C_WHITE, F_ICON_S, LV_SYMBOL_VOLUME_MID "  -", 470, 117, 12);
    MU.vup  = btnZ(W_, s, 243, 250, 231, 62, C_BTN, C_BORDER, C_WHITE, F_ICON_S, LV_SYMBOL_VOLUME_MAX "  +", 580, 117, 12);
}

// ============================================================================
// SCREEN: LINK (WIN_LINK) — Bluetooth phone connection
// ============================================================================
#define LINK_ROWS 2
static struct {
    lv_obj_t *iconBox, *icon, *status, *detail, *detail2;
    Btn bt, pair, forget, hold, ctrlBt, ctrlForget;
    lv_obj_t *ctrlHdr, *ctrlStatus, *ctrlDetail;
    lv_obj_t *recentHdr, *rowApp[LINK_ROWS], *rowTitle[LINK_ROWS], *rowMsg[LINK_ROWS], *empty, *help;
} LK;

static void buildLink() {
    const ActiveWindow W_ = WIN_LINK;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "PHONE LINK");
    mkPanel(s, 6, 42, 196, 274);
    LK.iconBox = mkBox(s, 18, 50, 48, 48, LV_RADIUS_CIRCLE, C_BTN, C_GRAY, 2);
    LK.icon = lv_label_create(LK.iconBox);
    lv_obj_set_style_text_font(LK.icon, F_ICON, 0);
    lv_label_set_text(LK.icon, LV_SYMBOL_BLUETOOTH); lv_obj_center(LK.icon);
    mkLabel(s, 76, 56, F_SM, C_GRAY, "VISIBLE AS");
    mkLabel(s, 76, 74, F_SM, C_CYAN, PHONE_DEVICE_NAME);
    LK.status  = mkLabel(s, 16, 104, F_MD, C_WHITE, "", 180);
    LK.detail  = mkLabel(s, 16, 128, F_SM, C_GRAY, "", 180);
    LK.detail2 = mkLabel(s, 16, 144, F_SM, C_GRAY, "", 180);
    LK.bt     = btnZ(W_, s, 14, 166, 180, 44, C_BTN, C_LIME, C_LIME, F_MD, "BT: ON", 60, 128);
    LK.pair   = btnZ(W_, s, 14, 216, 180, 44, C_BTN, C_CYAN, C_CYAN, F_MD, "PAIR", 157, 128);
    LK.forget = btnZ(W_, s, 14, 266, 180, 44, C_BTN, C_RED, C_RED, F_MD, "FORGET", 255, 128);

    mkPanel(s, 208, 42, 266, 274);
    LK.recentHdr = mkLabel(s, 220, 48, F_SM, C_CYAN, "RECENT NOTIFICATIONS");
    for (int i = 0; i < LINK_ROWS; i++) {
        int y = 68 + i * 56;
        LK.rowApp[i]   = mkLabel(s, 220, y, F_SM, C_CYAN, "", 244);
        LK.rowTitle[i] = mkLabel(s, 220, y + 16, F_MD, C_WHITE, "", 244);
        LK.rowMsg[i]   = mkLabel(s, 220, y + 38, F_SM, C_GRAY, "", 244);
        lv_label_set_long_mode(LK.rowTitle[i], LV_LABEL_LONG_DOT); lv_obj_set_height(LK.rowTitle[i], 22);
        lv_label_set_long_mode(LK.rowMsg[i], LV_LABEL_LONG_DOT);   lv_obj_set_height(LK.rowMsg[i], 16);
    }
    LK.empty = mkLabel(s, 220, 140, F_SM, C_GRAY, "No notifications yet", 244, LV_TEXT_ALIGN_CENTER);
    LK.help = mkLabel(s, 220, 68, F_SM, C_WHITE,
        "iPHONE: Settings > Bluetooth > " PHONE_DEVICE_NAME " > Pair, then tap Allow for notifications.\n\n"
        "ANDROID: install Chronos (Play Store) > Watches > Pair new watch > " PHONE_DEVICE_NAME
        ", then allow notification access.", 244);
    lv_label_set_long_mode(LK.help, LV_LABEL_LONG_WRAP);
    LK.hold = btnZ(W_, s, 216, 184, 250, 32, C_BTN, C_YELLOW, C_YELLOW, F_SM, "HOLD POP-UPS WHILE RIDING: ON", 470, 140);

    // ---- FarDriver controller over Bluetooth (read-only) ----
    mkBox(s, 216, 222, 250, 1, 0, C_BORDER, C_BORDER, 0);
    LK.ctrlHdr    = mkLabel(s, 220, 226, F_SM, C_CYAN, "CONTROLLER BLUETOOTH", 244);
    LK.ctrlStatus = mkLabel(s, 220, 242, F_SM, C_WHITE, "", 244);
    LK.ctrlDetail = mkLabel(s, 340, 226, F_SM, C_GRAY, "", 124, LV_TEXT_ALIGN_RIGHT);
    LK.ctrlBt     = btnZ(W_, s, 216, 264, 122, 46, C_BTN, C_LIME, C_LIME, F_SM, "CTRL BT: ON", 690, 10);
    LK.ctrlForget = btnZ(W_, s, 344, 264, 122, 46, C_BTN, C_RED, C_RED, F_SM, "FORGET CTRL", 690, 30);
}

// ============================================================================
// TOP LAYER: notification / incoming-call pop-up
// ============================================================================
#define POP_X 16                  // 480x320 position
#define POP_Y 10
#define POP_W 448
#define POP_H 132
#define POP_LX 60                 // legacy hit box handleTap() checks first
#define POP_LY 10
#define POP_LW 520
#define POP_LH 100
static struct {
    lv_obj_t *root, *panel, *iconBox, *icon, *app, *hint, *title, *msg;
    uint32_t until = 0; bool isCall = false; bool callDismissed = false;
} PU;

static void buildPopup() {
    lv_obj_t* top = lv_layer_top();
    PU.root = mkBox(top, POP_X, POP_Y, POP_W, POP_H, 0, 0, 0, 0, LV_OPA_TRANSP);
    PU.panel = mkPanel(PU.root, 0, 0, POP_W, POP_H, C_CYAN, 2, 16);
    lv_obj_set_style_shadow_width(PU.panel, 24, 0);
    lv_obj_set_style_shadow_opa(PU.panel, LV_OPA_50, 0);
    lv_obj_set_style_shadow_color(PU.panel, HX(0x000000), 0);
    PU.iconBox = mkBox(PU.root, 14, 14, 46, 46, LV_RADIUS_CIRCLE, C_CYAN);
    setGrad(PU.iconBox, HX(C_CYAN), lv_color_darken(HX(C_CYAN), 70));
    PU.icon = lv_label_create(PU.iconBox);
    lv_obj_set_style_text_font(PU.icon, F_ICON_S, 0);
    lv_obj_set_style_text_color(PU.icon, HX(C_INK), 0);
    lv_label_set_text(PU.icon, LV_SYMBOL_ENVELOPE); lv_obj_center(PU.icon);
    PU.app   = mkLabel(PU.root, 72, 10, F_SM, C_CYAN, "", 220);
    PU.hint  = mkLabel(PU.root, 290, 10, F_SM, C_GRAY, "TAP TO DISMISS", 146, LV_TEXT_ALIGN_RIGHT);
    PU.title = mkLabel(PU.root, 72, 30, F_MD, C_WHITE, "", 364);
    lv_label_set_long_mode(PU.title, LV_LABEL_LONG_DOT);
    PU.msg   = mkLabel(PU.root, 72, 56, F_SM, 0xC9D3DD, "", 364);
    lv_label_set_long_mode(PU.msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_height(PU.msg, 66);              // ~4 lines, clipped
    setHidden(PU.root, true);
}

static void popupStyle(bool call) {
    uint32_t c = call ? C_RED : C_CYAN;
    setBorderCol(PU.panel, c); setTextCol(PU.app, c);
    setGrad(PU.iconBox, HX(c), lv_color_darken(HX(c), 70));
    setText(PU.icon, call ? LV_SYMBOL_CALL : LV_SYMBOL_ENVELOPE);
}

void uiShowNotif(const PhoneNotif& n) {
    if (PU.isCall) return;                       // never cover an incoming call
    popupStyle(false);
    setText(PU.app, n.app);
    setText(PU.title, n.title[0] ? n.title : n.app);
    setText(PU.msg, n.msg);
    setText(PU.hint, "TAP TO DISMISS");
    PU.until = millis() + 6000;
    setHidden(PU.root, false);
}
bool uiPopupActive() { return !lv_obj_has_flag(PU.root, LV_OBJ_FLAG_HIDDEN); }
bool uiPopupHit(int16_t x, int16_t y) {
    return uiPopupActive() && x >= POP_LX && x <= POP_LX + POP_LW && y >= POP_LY && y <= POP_LY + POP_LH;
}
void uiDismissPopup() {
    if (PU.isCall) PU.callDismissed = true;
    PU.isCall = false; PU.until = 0;
    setHidden(PU.root, true);
}

// ============================================================================
// Wheelie trainer band bar widget
// ============================================================================
static const uint32_t ZONE_COL[4] = { C_CYAN, C_LIME, C_YELLOW, C_RED };

// Horizontal angle bar: track, live fill, sweet-spot band, cutoff line, marker
struct BandBar {
    lv_obj_t* obj = nullptr;
    float maxDeg = 40, cur = 0, lo = 15, hi = 25, cut = 26;
    bool  gov = false; uint8_t zone = 0;
    uint32_t key = 0;
};
static BandBar TB;

static int bandX(const BandBar& b, const lv_area_t& a, float deg) {
    float f = clampf(deg / b.maxDeg, 0.0f, 1.0f);
    return a.x1 + (int)lroundf(f * (lv_area_get_width(&a) - 1));
}

static void bandBarDraw(lv_event_t* e) {
    BandBar* b = (BandBar*)lv_event_get_user_data(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    lv_area_t a; lv_obj_get_coords(b->obj, &a);
    const int cy = (a.y1 + a.y2) / 2;
    lv_draw_rect_dsc_t r; lv_draw_rect_dsc_init(&r);
    r.bg_opa = LV_OPA_COVER;

    lv_area_t trk = { a.x1, cy - 8, a.x2, cy + 8 };                     // track
    r.radius = 8; r.bg_color = HX(C_TRACK); lv_draw_rect(layer, &r, &trk);

    lv_area_t band = { bandX(*b, a, b->lo), cy - 13, bandX(*b, a, b->hi), cy + 13 };   // sweet spot
    r.radius = 6; r.bg_color = HX(C_LIME); r.bg_opa = LV_OPA_20;
    r.border_color = HX(C_LIME); r.border_width = 2; r.border_opa = LV_OPA_COVER;
    lv_draw_rect(layer, &r, &band);
    r.border_width = 0; r.bg_opa = LV_OPA_COVER;

    if (b->cur > 0.2f) {                                                  // live fill
        lv_area_t fill = { a.x1, cy - 5, bandX(*b, a, b->cur), cy + 5 };
        r.radius = 5; r.bg_color = HX(ZONE_COL[b->zone]); lv_draw_rect(layer, &r, &fill);
    }
    if (b->gov) {                                                         // governor cutoff
        int x = bandX(*b, a, b->cut);
        lv_area_t c = { x - 1, a.y1, x + 1, a.y2 };
        r.radius = 1; r.bg_color = HX(C_RED); lv_draw_rect(layer, &r, &c);
    }
    int mx = bandX(*b, a, b->cur);                                        // live marker
    lv_area_t m = { mx - 3, cy - 15, mx + 3, cy + 15 };
    r.radius = 3; r.bg_color = HX(C_WHITE); lv_draw_rect(layer, &r, &m);
}


// ============================================================================
// SCREEN: WHEELIE TRAINER (WIN_TRAINER)
// ============================================================================
static struct {
    lv_obj_t *angle, *status, *loLbl, *hiLbl, *cutLbl, *loVal, *hiVal;
    lv_obj_t *timer, *best, *newBest, *count, *zoneT, *lastT;
} TR;

static void buildTrainer() {
    const ActiveWindow W_ = WIN_TRAINER;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, nullptr, WIN_WHEELIE, "GOVERNOR", WIN_TRAINER, "TRAINER");
    TR.angle  = mkLabel(s, 360, 8, F_LG, C_WHITE, "", 110, LV_TEXT_ALIGN_RIGHT);
    mkPanel(s, 6, 42, 468, 94);
    TR.status = mkLabel(s, 18, 48, F_MD, C_GRAY, "");

    TB.obj = lv_obj_create(s); bare(TB.obj);
    lv_obj_set_pos(TB.obj, 20, 74); lv_obj_set_size(TB.obj, 440, 32);
    lv_obj_add_event_cb(TB.obj, bandBarDraw, LV_EVENT_DRAW_MAIN, &TB);
    mkLabel(s, 16, 112, F_SM, C_GRAY, "0" DEG);
    TR.loLbl  = mkLabel(s, 0, 112, F_SM, C_LIME, "", 40, LV_TEXT_ALIGN_CENTER);
    TR.hiLbl  = mkLabel(s, 0, 112, F_SM, C_LIME, "", 40, LV_TEXT_ALIGN_CENTER);
    TR.cutLbl = mkLabel(s, 0, 112, F_SM, C_RED, "", 40, LV_TEXT_ALIGN_CENTER);

    // sweet-spot band editor
    const int Y = 142;   // bottom row top
    mkPanel(s, 6, Y, 170, 174);
    mkLabel(s, 16, Y + 6, F_SM, C_GRAY, "SWEET SPOT");
    btnZ(W_, s, 14, Y + 26, 46, 60, C_BTN, C_LIME, C_LIME, F_LG, "-", 37, 130);
    mkLabel(s, 62, Y + 30, F_SM, C_GRAY, "LOW", 52, LV_TEXT_ALIGN_CENTER);
    TR.loVal = mkLabel(s, 62, Y + 50, F_LG, C_WHITE, "", 52, LV_TEXT_ALIGN_CENTER);
    btnZ(W_, s, 120, Y + 26, 46, 60, C_BTN, C_LIME, C_LIME, F_LG, "+", 130, 130);
    btnZ(W_, s, 14, Y + 102, 46, 60, C_BTN, C_YELLOW, C_YELLOW, F_LG, "-", 180, 130);
    mkLabel(s, 62, Y + 106, F_SM, C_GRAY, "HIGH", 52, LV_TEXT_ALIGN_CENTER);
    TR.hiVal = mkLabel(s, 62, Y + 126, F_LG, C_WHITE, "", 52, LV_TEXT_ALIGN_CENTER);
    btnZ(W_, s, 120, Y + 102, 46, 60, C_BTN, C_YELLOW, C_YELLOW, F_LG, "+", 274, 130);

    mkPanel(s, 182, Y, 170, 174);
    mkLabel(s, 192, Y + 6, F_SM, C_GRAY, "WHEELIE TIME");
    TR.timer = mkLabel(s, 186, Y + 26, F_N56, C_WHITE, "0.00", 142, LV_TEXT_ALIGN_RIGHT);
    mkLabel(s, 332, Y + 50, F_MD, C_GRAY, "s");
    TR.best    = mkLabel(s, 192, Y + 92, F_MD, C_WHITE, "");
    TR.lastT   = mkLabel(s, 192, Y + 116, F_SM, C_GRAY, "");
    TR.newBest = mkLabel(s, 192, Y + 140, F_MD, C_YELLOW, "NEW BEST!");

    mkPanel(s, 358, Y, 116, 174);
    mkLabel(s, 368, Y + 6, F_SM, C_CYAN, "SESSION");
    mkLabel(s, 368, Y + 26, F_SM, C_GRAY, "WHEELIES");
    TR.count = mkLabel(s, 368, Y + 40, F_LG, C_WHITE, "0");
    mkLabel(s, 368, Y + 70, F_SM, C_GRAY, "IN THE ZONE");
    TR.zoneT = mkLabel(s, 368, Y + 84, F_LG, C_LIME, "0.0s");
    btnZ(W_, s, 364, Y + 120, 104, 46, C_BTN, C_BORDER, C_WHITE, F_SM, "RESET", 560, 130);
}

// ============================================================================
// SCREEN: ENERGY & RANGE (WIN_ENERGY)
// ============================================================================
static struct {
    lv_obj_t *kw, *whUsed, *whLive, *range, *rangeUnit, *socLbl, *avg, *rest, *sag, *chart;
    lv_chart_series_t* ser;
    SegBar pwr, soc;
    Btn packBtn;
} EN;

static void buildEnergy() {
    const ActiveWindow W_ = WIN_ENERGY;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, nullptr, WIN_ENERGY, "ENERGY", WIN_TRIP, "TRIP");
    mkPanel(s, 6, 42, 231, 130);
    mkLabel(s, 16, 46, F_SM, C_ORANGE, "POWER");
    EN.kw = mkLabel(s, 12, 58, F_N56, C_WHITE, "0.0", 160, LV_TEXT_ALIGN_RIGHT);
    mkLabel(s, 178, 84, F_MD, C_GRAY, "kW");
    mkSegBar(EN.pwr, s, 16, 116, 210, 8, 18, 2, 2);
    mkLabel(s, 16, 128, F_SM, C_GRAY, "TRIP USED");
    EN.whUsed = mkLabel(s, 16, 142, F_LG, C_WHITE, "");
    mkLabel(s, 128, 128, F_SM, C_GRAY, "LIVE Wh/mi");
    EN.whLive = mkLabel(s, 128, 142, F_LG, C_WHITE, "");

    mkPanel(s, 243, 42, 231, 130);
    mkLabel(s, 253, 46, F_SM, C_LIME, "EST. RANGE");
    EN.range = mkLabel(s, 249, 58, F_N56, C_WHITE, "--", 156, LV_TEXT_ALIGN_RIGHT);
    EN.rangeUnit = mkLabel(s, 412, 84, F_MD, C_GRAY, "mi");
    EN.socLbl = mkLabel(s, 253, 114, F_SM, C_GRAY, "");
    mkSegBar(EN.soc, s, 253, 132, 210, 8, 10, 3, 2);
    EN.avg = mkLabel(s, 253, 148, F_SM, C_GRAY, "");

    mkPanel(s, 6, 178, 300, 138);
    mkLabel(s, 16, 184, F_SM, C_CYAN, "VOLTAGE  (60 s)");
    EN.chart = lv_chart_create(s);
    lv_obj_remove_style_all(EN.chart);
    lv_obj_set_pos(EN.chart, 14, 202); lv_obj_set_size(EN.chart, 284, 64);
    lv_obj_remove_flag(EN.chart, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_line_color(EN.chart, HX(0x1E2833), LV_PART_MAIN);
    lv_obj_set_style_line_width(EN.chart, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(EN.chart, HX(C_BORDER), LV_PART_MAIN);
    lv_obj_set_style_border_width(EN.chart, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(EN.chart, 6, LV_PART_MAIN);
    lv_obj_set_style_line_width(EN.chart, 2, LV_PART_ITEMS);
    lv_obj_set_style_width(EN.chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(EN.chart, 0, LV_PART_INDICATOR);
    lv_chart_set_type(EN.chart, LV_CHART_TYPE_LINE);
    lv_chart_set_div_line_count(EN.chart, 4, 0);
    lv_chart_set_point_count(EN.chart, VHIST_N);
    lv_chart_set_update_mode(EN.chart, LV_CHART_UPDATE_MODE_SHIFT);
    EN.ser = lv_chart_add_series(EN.chart, HX(C_CYAN), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_value(EN.chart, EN.ser, LV_CHART_POINT_NONE);
    EN.rest = mkLabel(s, 16, 272, F_SM, C_GRAY, "", 284);
    EN.sag  = mkLabel(s, 16, 290, F_MD, C_WHITE, "");

    EN.packBtn = btnZ(W_, s, 312, 178, 162, 138, C_BTN, C_YELLOW, C_YELLOW, F_MD, "PACK", 322, 140, 12);
    lv_obj_set_width(EN.packBtn.lbl, 146);
    lv_obj_set_style_text_align(EN.packBtn.lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(EN.packBtn.lbl, LV_LABEL_LONG_WRAP);
    lv_obj_center(EN.packBtn.lbl);
}

// ---- PACK editor modal ----
static lv_obj_t *PK_s, *PK_ah, *PK_info;
static void buildPack() {
    const ActiveWindow W_ = WIN_PACK;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkModal(s, W_, C_YELLOW, "BATTERY PACK", C_YELLOW);
    mkLabel(s, 24, 74, F_MD, C_CYAN, "SERIES CELLS");
    PK_s = mkLabel(s, 24, 98, F_LG, C_WHITE, "");
    btnZ(W_, s, 168, 70, 66, 58, C_BTN, C_CYAN, C_CYAN, F_LG, "-", 283, 74);
    btnZ(W_, s, 242, 70, 66, 58, C_BTN, C_CYAN, C_CYAN, F_LG, "+", 339, 74);
    mkLabel(s, 24, 146, F_MD, C_LIME, "CAPACITY");
    PK_ah = mkLabel(s, 24, 170, F_LG, C_WHITE, "");
    btnZ(W_, s, 168, 142, 66, 58, C_BTN, C_LIME, C_LIME, F_LG, "-", 283, 128);
    btnZ(W_, s, 242, 142, 66, 58, C_BTN, C_LIME, C_LIME, F_LG, "+", 339, 128);
    PK_info = mkLabel(s, 24, 214, F_SM, C_GRAY, "", 280);
    btnZ(W_, s, 324, 70, 136, 228, C_LIME, C_LIME, C_INK, F_LG, "SAVE", 580, 100, 12);
}

// ============================================================================
// SCREEN: TRIP SUMMARY + RIDE LOG (WIN_TRIP)
// ============================================================================
static struct { lv_obj_t* v[9]; lv_obj_t *sd, *file, *rows; Btn rec, autoB, reset; } TP2;

static void buildTrip() {
    const ActiveWindow W_ = WIN_TRIP;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, nullptr, WIN_ENERGY, "ENERGY", WIN_TRIP, "TRIP");
    mkPanel(s, 6, 42, 468, 162);
    static const char* const L[9] = { "RIDE TIME", "DISTANCE", "ODOMETER",
                                      "TOP SPEED", "AVG SPEED", "MAX PHASE",
                                      "LONGEST WHEELIE", "MAX ANGLE", "ENERGY USED" };
    for (int i = 0; i < 9; i++) {
        int x = 18 + (i % 3) * 152, y = 48 + (i / 3) * 52;
        mkLabel(s, x, y, F_SM, C_GRAY, L[i]);
        TP2.v[i] = mkLabel(s, x, y + 17, F_LG, C_WHITE, "", 148);
    }
    mkPanel(s, 6, 210, 468, 106);
    mkLabel(s, 16, 216, F_SM, C_CYAN, "RIDE LOG");
    TP2.sd = mkLabel(s, 330, 216, F_SM, C_GRAY, "", 134, LV_TEXT_ALIGN_RIGHT);
    TP2.rec = btnZ(W_, s, 14, 236, 170, 72, C_BTN, C_RED, C_RED, F_MD, "START LOG", 530, 50);
    TP2.file = mkLabel(s, 196, 236, F_SM, C_WHITE, "", 268);
    TP2.rows = mkLabel(s, 196, 252, F_SM, C_GRAY, "", 268);
    TP2.autoB = btnZ(W_, s, 194, 272, 132, 36, C_BTN, C_CYAN, C_CYAN, F_SM, "AUTO: OFF", 480, 135);
    TP2.reset = btnZ(W_, s, 334, 272, 132, 36, C_BTN, C_BORDER, C_WHITE, F_SM, "RESET TRIP", 580, 135);
}

// ============================================================================
// SCREEN: SOUND (WIN_SOUND)
// ============================================================================
static struct { lv_obj_t *vol, *codec; SegBar bar; Btn tog[6]; } SD2;
static const char* const SND_NAMES[6] = { "GOV CUTOFF", "TRAINER BEEPS", "OVERHEAT", "LOW BATTERY", "NOTIFICATIONS", "TOUCH CLICK" };

static void buildSound() {
    const ActiveWindow W_ = WIN_SOUND;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "SOUND");
    mkPanel(s, 6, 42, 468, 102);
    mkLabel(s, 16, 48, F_SM, C_CYAN, "SPEAKER VOLUME");
    SD2.codec = mkLabel(s, 130, 48, F_SM, C_GRAY, "", 100, LV_TEXT_ALIGN_RIGHT);
    SD2.vol = mkLabel(s, 16, 66, F_XL, C_WHITE, "");
    mkSegBar(SD2.bar, s, 16, 118, 214, 14, 10, 4, 3);
    btnZ(W_, s, 240, 52, 70, 84, C_BTN, C_CYAN, C_CYAN, F_LG, "-", 40, 130);
    btnZ(W_, s, 316, 52, 82, 84, C_BTN, C_YELLOW, C_YELLOW, F_MD, "TEST", 130, 130);
    btnZ(W_, s, 404, 52, 64, 84, C_BTN, C_CYAN, C_CYAN, F_LG, "+", 210, 130);

    mkPanel(s, 6, 150, 468, 166);
    mkLabel(s, 16, 156, F_SM, C_CYAN, "ALERTS & BEEPS");
    for (int i = 0; i < 6; i++) {
        int c = i % 2, r = i / 2;
        SD2.tog[i] = btnZ(W_, s, 14 + c * 230, 176 + r * 46, 222, 40, C_BTN, C_BORDER, C_WHITE, F_SM, SND_NAMES[i],
                          c ? 540 : 350, 30 + r * 42 + 20);
    }
}

// ============================================================================
// SCREEN: SETTINGS HUB (WIN_SETTINGS) — v1.3, replaces the extra swipe pages
// ============================================================================
static Btn ST_tile[9], ST_screen;
static void buildSettings() {
    const ActiveWindow W_ = WIN_SETTINGS;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "SETTINGS");
    ST_screen = btnZ(W_, s, 300, 4, 174, 34, C_BTN, C_CYAN, C_CYAN, F_SM, "SCREEN: AUTO", 560, 20);
    mkLabel(s, 394, 304, F_SM, C_GRAY, "FW " FW_VERSION, 80, LV_TEXT_ALIGN_RIGHT);
    static const char* const T[9] = { "FARDRIVER\nPARAMETERS", "PROFILES", "TILT\nCALIBRATION", "BATTERY\nPACK",
                                      "SOUND", "PHONE\nLINK", "RIDE LOG\n& TRIP", "SD CARD", "RIDERS" };
    static const ActiveWindow GO[9] = { WIN_FD_SETTINGS, WIN_PROFILES, WIN_PITCH_TUNE, WIN_PACK, WIN_SOUND, WIN_LINK, WIN_TRIP, WIN_SDCARD, WIN_RIDERS };
    static const uint32_t COL[9] = { C_YELLOW, C_YELLOW, C_ORANGE, C_LIME, C_CYAN, C_CYAN, C_RED, C_WHITE, C_LIME };
    for (int i = 0; i < 9; i++) {
        int c = i % 3, r = i / 3;
        ST_tile[i] = btnZ(W_, s, 6 + c * 158, 46 + r * 90, 152, 84, C_BTN, COL[i], COL[i], F_MD, T[i], NAV_TO(GO[i]), 0, 12);
        lv_obj_set_style_text_align(ST_tile[i].lbl, LV_TEXT_ALIGN_CENTER, 0);
    }
}
// ============================================================================
// SCREEN: SD CARD (WIN_SDCARD) — v1.3
// ============================================================================
extern SdInfo  sdInfo;        // refreshed by main.cpp when the screen opens and after each job
extern uint8_t sdConfirm;     // 0 none, 1 delete ride logs, 2 format
extern uint8_t sdHoldPct;     // 0..100 while FORMAT is held
extern char    sdMsg[48];     // result of the last job
static struct {
    lv_obj_t *state, *size, *logs, *backups, *msg, *holdFill, *ovl, *ovlTitle, *ovlText;
    Btn del, backup, fmt, cancel, confirm;
} SDS;
#define SD_FMT_X 6
#define SD_FMT_Y 232
#define SD_FMT_W 468
#define SD_FMT_H 80
static void buildSdCard() {
    const ActiveWindow W_ = WIN_SDCARD;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "SD CARD");
    mkPanel(s, 6, 42, 468, 112);
    SDS.state   = mkLabel(s, 16, 48, F_MD, C_WHITE, "", 300);
    SDS.size    = mkLabel(s, 16, 74, F_SM, C_GRAY, "", 300);
    SDS.logs    = mkLabel(s, 16, 94, F_SM, C_WHITE, "", 300);
    SDS.backups = mkLabel(s, 16, 112, F_SM, C_WHITE, "", 300);
    SDS.msg     = mkLabel(s, 16, 132, F_SM, C_YELLOW, "", 448);
    mkLabel(s, 300, 48, F_SM, C_GRAY, "FAT32, any size.\nFORMAT fixes exFAT\ncards over 32 GB.", 166, LV_TEXT_ALIGN_RIGHT);
    SDS.del    = mkBtn(s, 6, 160, 231, 64, C_BTN, C_CYAN, C_CYAN, F_MD, "DELETE RIDE LOGS", 10);
    SDS.backup = mkBtn(s, 243, 160, 231, 64, C_BTN, C_YELLOW, C_YELLOW, F_MD, "BACKUP CONTROLLER", 10);
    SDS.fmt    = mkBtn(s, SD_FMT_X, SD_FMT_Y, SD_FMT_W, SD_FMT_H, C_BTN, C_RED, C_RED, F_MD, "FORMAT CARD  (HOLD 3 s)", 12);
    SDS.holdFill = mkBox(SDS.fmt.box, 0, 0, 0, SD_FMT_H - 4, 10, C_RED, 0, 0, LV_OPA_50);
    lv_obj_move_background(SDS.holdFill);
    // confirm overlay
    SDS.ovl = mkPanel(s, 30, 52, 420, 240, C_RED, 2, 14);
    SDS.ovlTitle = mkLabel(SDS.ovl, 0, 14, F_LG, C_RED, "", 416, LV_TEXT_ALIGN_CENTER);
    SDS.ovlText  = mkLabel(SDS.ovl, 20, 52, F_SM, C_WHITE, "", 376, LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(SDS.ovlText, LV_LABEL_LONG_WRAP);
    lv_obj_set_height(SDS.ovlText, LV_SIZE_CONTENT);
    SDS.cancel  = mkBtn(SDS.ovl, 18, 160, 180, 60, C_BTN, C_CYAN, C_CYAN, F_MD, "CANCEL", 10);
    SDS.confirm = mkBtn(SDS.ovl, 218, 160, 180, 60, C_RED, C_RED, C_WHITE, F_MD, "ERASE", 10);
    setHidden(SDS.ovl, true);
}
static void updateSdCard() {
    const SdInfo& i = sdInfo;
    setText(SDS.state, i.ok ? "CARD READY" : "NO CARD");
    setTextCol(SDS.state, i.ok ? C_LIME : C_RED);
    if (i.ok) {
        setTextF(SDS.size, "%.1f GB card, %.1f GB free", i.totalGB, i.freeGB);
        setTextF(SDS.logs, "Ride logs: %u", i.rideLogs);
        setTextF(SDS.backups, "Controller backups: %u   Profiles: %u", i.backups, i.profiles);
    } else {
        setText(SDS.size, "Insert a microSD card"); setText(SDS.logs, ""); setText(SDS.backups, "");
    }
    setText(SDS.msg, sdMsg);
    int w = (SD_FMT_W - 4) * sdHoldPct / 100;
    if (lv_obj_get_width(SDS.holdFill) != w) lv_obj_set_width(SDS.holdFill, w);
    styleBtn(SDS.fmt, C_BTN, C_RED, C_RED, sdHoldPct ? "KEEP HOLDING..." : "FORMAT CARD  (HOLD 3 s)");
    setHidden(SDS.ovl, sdConfirm == 0);
    if (sdConfirm == 1) {
        setText(SDS.ovlTitle, "DELETE RIDE LOGS?");
        char t[128]; snprintf(t, sizeof(t), "Removes all %u ride log files.\nController backups are kept.", i.rideLogs);
        setText(SDS.ovlText, t); setTextCol(SDS.ovlText, C_WHITE);
        styleBtn(SDS.confirm, C_RED, C_RED, C_WHITE, "DELETE");
    } else if (sdConfirm == 2) {
        setText(SDS.ovlTitle, "ERASE EVERYTHING?");
        char t[160];
        if (i.backups || i.profiles) snprintf(t, sizeof(t), "This deletes %u controller backup%s, %u profile%s (with ORIGINAL) "
                                "and %u ride logs. It cannot be undone.", i.backups, i.backups == 1 ? "" : "s",
                                i.profiles, i.profiles == 1 ? "" : "s", i.rideLogs);
        else snprintf(t, sizeof(t), "Erases the whole card (%u ride logs) and sets it up as FAT32. It cannot be undone.", i.rideLogs);
        setText(SDS.ovlText, t);
        setTextCol(SDS.ovlText, (i.backups || i.profiles) ? C_RED : C_WHITE);
        styleBtn(SDS.confirm, C_RED, C_RED, C_WHITE, "ERASE");
    }
}
// legacy codes for the SD screen: x = 100, y = action
static bool sdMapTap(int16_t x, int16_t y, int16_t& lx, int16_t& ly) {
    lx = 100;
    if (sdConfirm) {
        if (y >= 52 + 160 && y < 52 + 222) {
            if (x >= 48 && x < 48 + 180) { ly = 10; return true; }      // CANCEL
            if (x >= 248 && x < 248 + 180) { ly = 11; return true; }    // DELETE / ERASE
        }
        ly = 0; return true;                                           // swallow taps behind the box
    }
    if (y >= 157 && y < 227) { ly = x < 240 ? 1 : 2; return true; }
    if (y >= SD_FMT_Y) { ly = 3; return true; }                         // a short tap on FORMAT
    return false;
}
bool uiSdFormatHit(int16_t x, int16_t y) {
    return sdConfirm == 0 && x >= SD_FMT_X && x < SD_FMT_X + SD_FMT_W && y >= SD_FMT_Y && y < SD_FMT_Y + SD_FMT_H;
}

// ============================================================================
// SCREEN: PROFILES (WIN_PROFILES) — v1.3
// ============================================================================
extern uint8_t profConfirm;   // 0 none, 1 load, 2 delete
extern int     profSel;       // row the confirm box is about
#define PR_TOP   46
#define PR_PITCH 60
#define PR_H     54
#define PR_POOL  6
static struct {
    lv_obj_t* list;
    struct { lv_obj_t *root, *name, *info, *lock; Btn load, ren, del; } row[PR_POOL];
    lv_obj_t *empty, *ovl, *ovlTitle, *ovlText;
    Btn cancel, confirm;
} PR;
static void buildProfiles() {
    const ActiveWindow W_ = WIN_PROFILES;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "PROFILES");
    btnZ(W_, s, 330, 4, 144, 34, C_LIME, C_LIME, C_INK, F_MD, "SAVE AS...", 600, 20);
    PR.list = mkBox(s, 0, 42, SW, SH - 42, 0, 0, 0, 0, LV_OPA_TRANSP);
    for (int k = 0; k < PR_POOL; k++) {
        auto& R = PR.row[k];
        R.root = mkPanel(PR.list, 6, 0, 468, PR_H, C_BORDER, 1, 10);
        R.name = mkLabel(R.root, 12, 6, F_MD, C_WHITE, "", 210);
        R.info = mkLabel(R.root, 12, 30, F_SM, C_GRAY, "", 210);
        R.lock = mkLabel(R.root, 318, 18, F_SM, C_GRAY, "LOCKED", 140, LV_TEXT_ALIGN_CENTER);
        R.load = mkBtn(R.root, 230, 6, 82, 42, C_BTN, C_CYAN, C_CYAN, F_SM, "LOAD");
        R.ren  = mkBtn(R.root, 318, 6, 76, 42, C_BTN, C_BORDER, C_WHITE, F_SM, "RENAME");
        R.del  = mkBtn(R.root, 400, 6, 62, 42, C_BTN, C_RED, C_RED, F_SM, "DELETE");
        setHidden(R.root, true);
    }
    PR.empty = mkLabel(s, 6, 0, F_SM, C_GRAY, "No saved profiles yet. Tap SAVE AS to save the current settings.", 468, LV_TEXT_ALIGN_CENTER);
    PR.ovl = mkPanel(s, 30, 52, 420, 240, C_YELLOW, 2, 14);
    PR.ovlTitle = mkLabel(PR.ovl, 0, 14, F_LG, C_YELLOW, "", 416, LV_TEXT_ALIGN_CENTER);
    PR.ovlText  = mkLabel(PR.ovl, 20, 52, F_SM, C_WHITE, "", 376, LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(PR.ovlText, LV_LABEL_LONG_WRAP); lv_obj_set_height(PR.ovlText, LV_SIZE_CONTENT);
    PR.cancel  = mkBtn(PR.ovl, 18, 160, 180, 60, C_BTN, C_CYAN, C_CYAN, F_MD, "CANCEL", 10);
    PR.confirm = mkBtn(PR.ovl, 218, 160, 180, 60, C_LIME, C_LIME, C_INK, F_MD, "LOAD", 10);
    setHidden(PR.ovl, true);
}
static void updateProfiles() {
    int contentH = profCount * PR_PITCH + 40, viewH = SH - PR_TOP;
    maxScrollOffset = contentH > viewH ? contentH - viewH : 0;
    if (scrollOffsetY > maxScrollOffset) scrollOffsetY = maxScrollOffset;
    if (scrollOffsetY < 0) scrollOffsetY = 0;
    int k = 0;
    for (int j = 0; j < profCount && k < PR_POOL; j++) {
        int y = PR_TOP + j * PR_PITCH - scrollOffsetY;
        if (y + PR_H < 42 || y > SH) continue;
        auto& R = PR.row[k++];
        const ProfEntry& e = profList[j];
        setHidden(R.root, false); setY(R.root, y - 42);
        setText(R.name, e.name); setText(R.info, e.info);
        setTextCol(R.name, e.locked ? (e.builtin ? C_CYAN : C_YELLOW) : C_WHITE);
        setHidden(R.ren.box, e.locked); setHidden(R.del.box, e.locked); setHidden(R.lock, !e.locked);
        setText(R.lock, e.builtin ? "BUILT IN" : "LOCKED");
    }
    for (; k < PR_POOL; k++) setHidden(PR.row[k].root, true);
    bool none = true; for (int j = 0; j < profCount; j++) if (!profList[j].locked) none = false;
    setHidden(PR.empty, !none);
    if (none) setY(PR.empty, PR_TOP + profCount * PR_PITCH + 6 - scrollOffsetY);
    setHidden(PR.ovl, profConfirm == 0);
    if (profConfirm && profSel >= 0 && profSel < profCount) {
        const ProfEntry& e = profList[profSel];
        char t[200];
        if (profConfirm == 1) {
            snprintf(t, sizeof(t), "LOAD %s?", e.name); setText(PR.ovlTitle, t);
            setText(PR.ovlText, "Puts its values on the parameter cards. Nothing is saved yet: open FarDriver "
                                "Parameters to check, then SAVE to keep or UNDO to go back.");
            styleBtn(PR.confirm, C_LIME, C_LIME, C_INK, "LOAD");
        } else {
            snprintf(t, sizeof(t), "DELETE %s?", e.name); setText(PR.ovlTitle, t);
            setText(PR.ovlText, "Removes this profile from the SD card. It cannot be undone.");
            styleBtn(PR.confirm, C_RED, C_RED, C_WHITE, "DELETE");
        }
    }
}
// legacy codes: x = 200 + row, y = 1 load / 2 rename / 3 delete;  x = 100 overlay (10 cancel, 11 confirm)
static bool profMapTap(int16_t x, int16_t y, int16_t& lx, int16_t& ly) {
    if (profConfirm) {
        lx = 100; ly = 0;
        if (y >= 52 + 160 && y < 52 + 222) {
            if (x >= 48 && x < 228) ly = 10;
            else if (x >= 248 && x < 428) ly = 11;
        }
        return true;
    }
    if (y < 44) return false;
    int rel = y - PR_TOP + scrollOffsetY;
    if (rel < 0) return false;
    int j = rel / PR_PITCH, ry = rel % PR_PITCH;
    if (j >= profCount || ry >= PR_H) return false;
    const ProfEntry& e = profList[j];
    int rx = x - 6;
    lx = 200 + j;
    if (rx >= 227 && rx < 315) { ly = 1; return true; }
    if (!e.locked && rx >= 315 && rx < 397) { ly = 2; return true; }
    if (!e.locked && rx >= 397) { ly = 3; return true; }
    return false;
}
bool uiProfListArea(int16_t x, int16_t y) { (void)x; return profConfirm == 0 && y >= 44; }

// ============================================================================
// MODAL: ON-SCREEN KEYBOARD (WIN_KEYBOARD) — profile names, A-Z 0-9 - _
// ============================================================================
extern char    kbBuf[PROF_NAME_LEN];
extern uint8_t kbMode;        // 1 save as, 2 rename
static lv_obj_t *KB_title, *KB_field, *KB_hint;
static void buildKeyboard() {
    const ActiveWindow W_ = WIN_KEYBOARD;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkModal(s, W_, C_CYAN, "", C_CYAN, &KB_title, F_MD);
    lv_obj_t* fld = mkBox(s, 16, 64, 340, 46, 8, C_PANEL_BOT, C_CYAN, 2);
    (void)fld;
    KB_field = mkLabel(s, 28, 74, F_LG, C_WHITE, "_", 320);
    KB_hint  = mkLabel(s, 124, 40, F_SM, C_GRAY, "", 330);
    btnZ(W_, s, 364, 62, 98, 50, C_LIME, C_LIME, C_INK, F_MD, "OK", 13, 900);
    static const char* const ROWS[4] = { "1234567890", "QWERTYUIOP", "ASDFGHJKL-", "ZXCVBNM_" };
    for (int r = 0; r < 4; r++) {
        int n = strlen(ROWS[r]);
        for (int k = 0; k < n; k++) {
            char l[2] = { ROWS[r][k], 0 };
            btnZ(W_, s, 16 + k * 45, 120 + r * 48, 42, 44, C_BTN, C_BORDER, C_WHITE, F_MD, l, ROWS[r][k], 900);
        }
    }
    btnZ(W_, s, 16 + 8 * 45, 120 + 3 * 48, 87, 44, C_BTN, C_RED, C_RED, F_MD, "DEL", 8, 900);
}
static void updateKeyboard() {
    setText(KB_title, kbMode == 3 ? "RIDER NAME" : (kbMode == 2 ? "RENAME PROFILE" : "NAME THIS PROFILE"));
    char t[24]; snprintf(t, sizeof(t), "%s_", kbBuf); setText(KB_field, t);
    setText(KB_hint, "Up to 16: letters, numbers, - and _");
}

// ============================================================================
// SCREEN: RIDERS (WIN_RIDERS) — tap a name to ride as them; each has a max power + own governor settings
// ============================================================================
static struct { Btn sel[RIDER_N], nw[RIDER_N], ren[RIDER_N], minus[RIDER_N], plus[RIDER_N]; lv_obj_t *pct[RIDER_N], *gov[RIDER_N]; } RD;
static void buildRiders() {
    const ActiveWindow W_ = WIN_RIDERS;
    lv_obj_t* s = scr[W_] = mkScreen();
    mkHeader(s, W_, "RIDERS");
    mkLabel(s, 250, 6, F_SM, C_GRAY, "TAP A NAME TO RIDE AS THEM\nPOWER = MAX THROTTLE", 224, LV_TEXT_ALIGN_RIGHT);
    for (int i = 0; i < RIDER_N; i++) {
        int y = 46 + i * 68;
        RD.sel[i]   = btnZ(W_, s, 6, y, 172, 62, C_BTN, C_BORDER, C_WHITE, F_MD, "", 200 + i, 1, 10);
        lv_obj_align(RD.sel[i].lbl, LV_ALIGN_TOP_MID, 0, 6);                       // name on top, governor settings under it
        RD.gov[i]   = mkLabel(RD.sel[i].box, 0, 36, F_SM, C_GRAY, "", 168, LV_TEXT_ALIGN_CENTER);
        RD.nw[i]    = btnZ(W_, s, 184, y + 8, 56, 46, C_BTN, C_ORANGE, C_ORANGE, F_SM, "NEW", 200 + i, 5);
        RD.ren[i]   = btnZ(W_, s, 246, y + 8, 72, 46, C_BTN, C_CYAN, C_CYAN, F_SM, "RENAME", 200 + i, 2);
        RD.minus[i] = btnZ(W_, s, 324, y + 8, 44, 46, C_BTN, C_CYAN, C_CYAN, F_LG, "-", 200 + i, 3);
        RD.pct[i]   = mkLabel(s, 368, y + 18, F_LG, C_WHITE, "", 52, LV_TEXT_ALIGN_CENTER);
        RD.plus[i]  = btnZ(W_, s, 422, y + 8, 52, 46, C_BTN, C_CYAN, C_CYAN, F_LG, "+", 200 + i, 4);
    }
}
static void updateRiders() {
    for (int i = 0; i < RIDER_N; i++) {
        bool on = i == riderCur;
        char t[RIDER_NAME_LEN + 4]; snprintf(t, sizeof(t), on ? "> %s <" : "%s", riderName[i]);
        styleBtn(RD.sel[i], on ? C_LIME : C_BTN, on ? C_LIME : C_BORDER, on ? C_INK : C_WHITE, t);
        char g[24]; riderGovSummary(i, g, sizeof(g)); setText(RD.gov[i], g); setTextCol(RD.gov[i], on ? C_INK : C_GRAY);
        setTextF(RD.pct[i], "%u%%", (unsigned)riderPct[i]);
        setTextCol(RD.pct[i], riderPct[i] < 100 ? C_YELLOW : C_WHITE);
    }
}

static void updateSettings() {
    static const char* const M[3] = { "SCREEN: AUTO", "SCREEN: NORMAL", "SCREEN: FLIPPED" };
    styleBtn(ST_screen, C_BTN, screenMode == SCR_AUTO ? C_CYAN : C_YELLOW, screenMode == SCR_AUTO ? C_CYAN : C_YELLOW,
             M[screenMode % SCR_MODE_COUNT]);
}

// ============================================================================
// LIVE UPDATES (pushed ~20x per second for the visible screen only)
// ============================================================================
static PhoneStatus phoneSt;   // snapshot refreshed every uiUpdate()

static void updateDashboard(float pitch, bool isZeroing) {
    // ---- status strip: gray = off, colour = live ----
    setText(D.clock, clockStr);
    {
        uint32_t c = !phoneSt.enabled ? C_GRAY : (phoneSt.connected ? C_LIME : C_CYAN);
        styleBtn(D.ic[IC_BT], C_BTN, phoneSt.connected ? C_LIME : C_BORDER, c);
        bool play = phoneSt.connected && phoneSt.hasMusic && phoneSt.playing;
        styleBtn(D.ic[IC_MUSIC], C_BTN, play ? C_LIME : C_BORDER, play ? C_LIME : (phoneSt.connected ? C_WHITE : C_GRAY));
        // bell: red dot when a notification arrived since the Phone Link screen was last open
        static uint32_t seenMs = 0;
        PhoneNotif h[1]; int n = phoneGetHistory(h, 1);
        bool unread = n > 0 && h[0].rxMs != seenMs;
        if (currentWindow == WIN_LINK && n > 0) seenMs = h[0].rxMs;
        setHidden(D.bellDot, !unread);
        styleBtn(D.ic[IC_BELL], C_BTN, unread ? C_RED : C_BORDER, phoneSt.connected ? C_WHITE : C_GRAY);
        LogStatus ls; logGetStatus(ls);
        bool rec = ls.active, blink = (millis() / 500) & 1;
        styleBtn(D.ic[IC_REC], rec && blink ? C_RED : C_BTN, rec ? C_RED : C_BORDER, rec ? C_WHITE : C_GRAY);
        styleBtn(D.ic[IC_SOUND], C_BTN, C_BORDER, sndCfg.volume ? C_WHITE : C_GRAY,
                 sndCfg.volume ? LV_SYMBOL_VOLUME_MAX : LV_SYMBOL_MUTE);
        styleBtn(D.ic[IC_SET], C_BTN, C_BORDER, C_WHITE);
    }

    float soc = packSoc(fd.batteryVoltage);
    int numBars = (int)(soc * 7.0f);
    segBarSet(D.batt, numBars + 1 > 7 ? 7 : numBars + 1, soc < 0.2f ? C_RED : C_LIME);
    setTextF(D.volt, "%.1f", fd.batteryVoltage);
    if (energy.rangeMi >= 0) setTextF(D.range, "%.0f mi", energy.rangeMi); else setText(D.range, "");
    setTextCol(D.govA, wheelieGovEnabled ? C_LIME : C_GRAY);
    setTextCol(D.govB, (wheelieGovEnabled && !govOffline) ? C_LIME : C_RED);
    setText(D.govB, govOffline ? "[OFFLINE]" : throttleBypass ? "[BYP]" : wheelieGovEnabled ? "[ON]" : "[OFF]");

    float scaleMax = targetPitchCut / 0.8f;
    pitchArcColors(D.pitchG.th, D.pitchG.cols);
    gaugeSet(D.pitchG, pitch > 0.0f ? pitch / scaleMax : 0.0f, (wheelieGovEnabled ? 1u : 0u) | ((uint32_t)(targetPitchCut * 10) << 1));

    setHidden(D.tare, !isZeroing);
    setHidden(D.pitchVal, isZeroing); setHidden(D.pitchStat, isZeroing); setHidden(D.pitchSet, isZeroing);
    if (!isZeroing) {
        bool over = wheelieGovEnabled && pitch >= targetPitchCut;
        bool near = wheelieGovEnabled && pitch >= targetPitchCut - 10.0f;
        uint32_t pCol = !wheelieGovEnabled ? C_GRAY : (over ? C_RED : (near ? C_YELLOW : C_LIME));
        setTextF(D.pitchVal, "%.1f" DEG, pitch); setTextCol(D.pitchVal, pCol);
        setText(D.pitchStat, !wheelieGovEnabled ? "GOV OFF [TAP]" : (over ? "! CUTOFF !" : (near ? "FEATHER" : "BALANCED")));
        setTextCol(D.pitchStat, pCol);
        char cb[10]; fmtAngle(cb, sizeof(cb), targetPitchCut);
        setTextF(D.pitchSet, "SET %s" DEG, cb);
    }

    const char* gearStr = (fd.modeCode == 1) ? "1" : (fd.modeCode == 2 ? "2" : (fd.modeCode == 3 ? "S" : (fd.modeCode == 4 ? "R" : "P")));
    uint32_t gearCol = (fd.modeCode == 3) ? C_RED : (fd.modeCode == 1 ? C_CYAN : C_LIME);
    setText(D.gearLbl, gearStr); setTextCol(D.gearLbl, gearCol);
    setBorderCol(D.gearBox, gearCol); setTextCol(D.modeLbl, gearCol);

    gaugeSet(D.rpmG, (float)fd.motorRPM / RPM_GAUGE_MAX);
    int speedVal = (int)(fd.vehicleSpeed + 0.5f);
    if (speedVal < 0) speedVal = 0;
    if (speedVal > 199) speedVal = 199;
    setTextF(D.speed, "%d", speedVal);
    setTextF(D.rpm, "%u", fd.motorRPM);

    uint32_t phCol = (fd.phaseAmps > (float)targetPhaseAmps * 0.85f) ? C_RED : C_ORANGE;
    setTextF(D.phVal, "%.0f", fd.phaseAmps); setTextCol(D.phVal, phCol); setTextCol(D.phA, phCol);
    setTextF(D.phMax, "MAX %d", targetPhaseAmps);
    uint32_t lnCol = (fd.lineAmps > (float)targetLineAmps * 0.85f) ? C_RED : C_CYAN;
    setTextF(D.lnVal, "%.0f", fd.lineAmps); setTextCol(D.lnVal, lnCol); setTextCol(D.lnA, lnCol);
    setTextF(D.lnMax, "MAX %d", targetLineAmps);

    int cF = cToF(fd.controllerTemp), mF = cToF(fd.motorTemp);
    setTextF(D.ctrlT, "%d" DEG "F", cF); setTextCol(D.ctrlT, cF >= (int)targetCtrlTemp - 9 ? C_RED : C_CYAN);
    setTextF(D.mtrT, "%d" DEG "F", mF);  setTextCol(D.mtrT, mF >= (int)targetMtrTemp - 18 ? C_RED : C_LIME);
}

static void updateSimple() {
    gaugeSet(S.rpmG, (float)fd.motorRPM / RPM_GAUGE_MAX);
    setTextF(S.rpm, "%u", fd.motorRPM);
    int speedVal = (int)(fd.vehicleSpeed + 0.5f);
    if (speedVal < 0) speedVal = 0;
    if (speedVal > 199) speedVal = 199;
    setTextF(S.speed, "%d", speedVal);

    static const char* const MODE_NAMES[5] = { "PARK", "ECO", "MID", "SPORT", "REV" };
    static const uint32_t MODE_COLS[5] = { C_GRAY, C_CYAN, C_LIME, C_RED, C_ORANGE };
    uint8_t m = fd.modeCode > 4 ? 0 : fd.modeCode;
    setText(S.modeLbl, MODE_NAMES[m]); setTextCol(S.modeLbl, MODE_COLS[m]); setBorderCol(S.modeBox, MODE_COLS[m]);

    float soc = packSoc(fd.batteryVoltage);
    segBarSet(S.batt, (int)(soc * 10), soc < 0.2f ? C_RED : C_LIME);
    setTextF(S.battLbl, "BATT %d%%", (int)(soc * 100.0f + 0.5f));
    setText(S.clock, clockStr);
}

static void updateWheelie(float pitch, bool isZeroing) {
    float scaleMax = targetPitchCut / 0.8f;
    pitchArcColors(W.g.th, W.g.cols);
    gaugeSet(W.g, pitch > 0.0f ? pitch / scaleMax : 0.0f, (wheelieGovEnabled ? 1u : 0u) | ((uint32_t)(targetPitchCut * 10) << 1));

    char cb[10]; fmtAngle(cb, sizeof(cb), targetPitchCut);
    setText(W.cutNear, cb);
    setText(W.setVal, cb);

    bool over = wheelieGovEnabled && pitch >= targetPitchCut;
    bool near = wheelieGovEnabled && pitch >= targetPitchCut - 10.0f;
    uint32_t pCol = !wheelieGovEnabled ? C_GRAY : (over ? C_RED : (near ? C_YELLOW : C_LIME));
    setTextF(W.pitch, "%.1f", pitch); setTextCol(W.pitch, pCol);
    {   // road speed from the controller; "--" while it isn't talking
        static int lastMph = -2;
        int m = fd.commsActive ? (int)lroundf(constrain(fd.vehicleSpeed, 0.0f, 199.0f)) : -1;
        if (m != lastMph) { lastMph = m; if (m < 0) setText(W.mph, "-- MPH"); else setTextF(W.mph, "%d MPH", m); }
    }
    {   static char rb[40]; static uint8_t lastCur = 255, lastPct = 0;
        if (riderCur != lastCur || riderPowerPct != lastPct) {
            lastCur = riderCur; lastPct = riderPowerPct;
            if (riderPowerPct < 100) snprintf(rb, sizeof(rb), "RIDER %s  %u%% POWER", riderName[riderCur], (unsigned)riderPowerPct);
            else snprintf(rb, sizeof(rb), "RIDER %s", riderName[riderCur]);
            setText(W.rider, rb); setTextCol(W.rider, riderPowerPct < 100 ? C_YELLOW : C_GRAY);
        } }
    bool hold = govMode == GOV_MODE_HOLD; bool obs = false;
    styleBtn(W.mode, hold ? C_CYAN : C_BTN, C_CYAN, hold ? C_INK : C_CYAN, hold ? "HOLD" : "LIMIT");
    {   char hb[10]; fmtAngle(hb, sizeof(hb), holdTargetDeg); setText(W.holdVal, hb); }
    setHidden(W.holdLbl, !hold); setHidden(W.holdVal, !hold); setHidden(W.hMinus.box, !hold); setHidden(W.hPlus.box, !hold);
    (void)obs;
    setHidden(W.lift.box, !hold);
    styleBtn(W.lift, liftOn ? C_LIME : C_BTN, C_LIME, liftOn ? C_INK : C_LIME, liftOn ? "LIFT\nON" : "LIFT\nOFF");
    if (govOffline) { setText(W.stat, "GOV OFFLINE!"); setTextCol(W.stat, C_RED); }
    else if (standAutoRunning() && standAutoGround() == 3) { setTextF(W.stat, "ANGLE %s", standAutoPhase()); setTextCol(W.stat, C_ORANGE); }
    else if (standAutoRunning() && standAutoGround()) { setTextF(W.stat, "GND %s %s", standAutoGround() == 2 ? "EASE" : "REGEN", standAutoPhase()); setTextCol(W.stat, C_ORANGE); }
    else if (standAutoRunning()) { setTextF(W.stat, "AUTO %u/8 %s", (unsigned)standAutoRun(), standAutoPhase()); setTextCol(W.stat, C_ORANGE); }
    else if (ceilingCut) { setText(W.stat, "CEILING!"); setTextCol(W.stat, C_RED); }
    else if (wheelieGovEnabled && hold && liftClimbing) { setText(W.stat, "LIFTING"); setTextCol(W.stat, C_LIME); }
    else if (wheelieGovEnabled && hold && holdActive && !over) { setText(W.stat, "HOLDING"); setTextCol(W.stat, C_CYAN); }
    else setText(W.stat, throttleBypass ? "BYPASS" : !wheelieGovEnabled ? "GOV OFF" : (over ? "CUT OFF!" : (near ? "FEATHER" : "BALANCED")));
    if (!ceilingCut && !(wheelieGovEnabled && hold && (holdActive || liftClimbing) && !over)) setTextCol(W.stat, pCol);
    setHidden(W.tare, !isZeroing);
    if (throttleBypass) styleBtn(W.gov, C_ORANGE, C_ORANGE, C_INK, "BYPASS");
    else styleBtn(W.gov, wheelieGovEnabled ? C_LIME : C_BTN, wheelieGovEnabled ? C_LIME : C_RED,
             wheelieGovEnabled ? C_INK : C_RED, wheelieGovEnabled ? "GOV: ON" : "GOV: OFF");
    {   // throttle readout: only while the governor is on; voltage only
        //   white = passing through, yellow = governor trimming, red = cut to idle
        bool show = wheelieGovEnabled && dacOk;
        setHidden(W.thrLbl, true);
        setHidden(W.thrIn, true);
        setHidden(W.thrOut, !show);
        static int lastOut = -1, lastCol = -1;
        if (show) {
            int o = (int)lroundf(lastDacV * 100);
            float trim = lastReqV - lastDacV;
            int col = trim > 0.05f ? (over ? 2 : 1) : 0;
            if (o != lastOut) { lastOut = o; setTextF(W.thrOut, "%.2fV", lastDacV); }
            if (col != lastCol) {
                lastCol = col;
                static const uint32_t cols[3] = { C_WHITE, C_YELLOW, C_RED };
                setTextCol(W.thrOut, cols[col]);
            }
        } else { lastOut = -1; lastCol = -1; }
    }
}

static void updateTuner(Tuner& T, uint16_t v) {
    setTextF(T.val, "%d A", v);
    for (int i = 0; i < 4; i++) {
        bool a = (v == T.pv[i]);
        styleBtn(T.presets[i], a ? T.col : C_BTN, T.col, a ? C_INK : C_WHITE);
    }
}

static void updateModeSelect() {
    for (int i = 0; i < 5; i++) {
        bool a = (fd.modeCode == i);
        styleBtn(MS[i], a ? C_BTN : C_PANEL_TOP, a ? C_LIME : C_BORDER, a ? C_LIME : C_WHITE);
    }
}

static void updateTempTune() {
    setTextF(TT_ctrl, "%d" DEG "F", editCtrlTemp);
    setTextF(TT_mtr, "%d" DEG "F", editMtrTemp);
}

static void updatePitchTune() {
    setBorderCol(PT.modal, editGovEnabled ? C_YELLOW : C_BORDER);
    setTextCol(PT.title, editGovEnabled ? C_YELLOW : C_GRAY);
    styleBtn(PT.gov, editGovEnabled ? C_LIME : C_BTN, editGovEnabled ? C_LIME : C_RED,
             editGovEnabled ? C_INK : C_RED, editGovEnabled ? "GOV: ON" : "GOV: OFF");
    setTextF(PT.val, "%.1f" DEG, editPitchCut);
    int src = angleSourceState();
    if (src < 0 || src > 4) src = 0;
    bool calibrated = (src == 3);
    const char* calLabel = calStep == 0 ? (calibrated ? "RE-CALIBRATE" : "CALIBRATE")
                         : (calStep == 1 ? "1. LEVEL > TAP" : "2. WHEELIE > TAP");
    styleBtn(PT.cal, calStep ? C_YELLOW : C_BTN, C_ORANGE, calStep ? C_INK : C_ORANGE, calLabel);
    styleBtn(PT.zero, C_BTN, calStep ? C_RED : C_LIME, calStep ? C_RED : C_LIME, calStep ? "CANCEL" : "ZERO");

    // ---- calibration guide (replaces the top row while calibrating, and briefly after) ----
    bool justDone = calStep == 0 && calDoneAt && millis() - calDoneAt < 8000;
    bool guide = calStep != 0 || justDone;
    setHidden(PT.guideBox, !guide);
    setHidden(PT.gov.box, guide); setHidden(PT.minus.box, guide); setHidden(PT.val, guide);
    setHidden(PT.plus.box, guide); setHidden(PT.type.box, guide);
    if (calStep == 1) {
        setText(PT.guideT, "STEP 1 OF 2: BIKE LEVEL"); setTextCol(PT.guideT, C_YELLOW);
        setText(PT.guideB, "Flat ground, bike upright, bars straight. Keep LEAN green, hold still, then tap 1. LEVEL.");
    } else if (calStep == 2) {
        setText(PT.guideT, "STEP 2 OF 2: LIFT THE FRONT"); setTextCol(PT.guideT, C_YELLOW);
        setText(PT.guideB, "Lift the front straight up to 20-30" DEG " (TILT shows it). Keep LEAN green, hold still, then tap 2. WHEELIE.");
    } else if (justDone) {
        setText(PT.guideT, "DONE: CALIBRATED AND ZEROED"); setTextCol(PT.guideT, C_LIME);
        setText(PT.guideB, "Check it: lean the bike left and right, LIVE PITCH should barely move. ZERO is only for re-leveling later.");
    }
    setBorderCol(PT.guideBox, justDone ? C_LIME : C_YELLOW);

    // ---- live readouts ----
    {
        float tilt = 0, lean = 0;
        int lm = calLive(tilt, lean);                    // frame sensor only (0 if none)
        if (calStep == 2) { setText(PT.liveLbl, "TILT"); setTextF(PT.live, "%.1f" DEG, tilt); }
        else if (calStep == 1) { setText(PT.liveLbl, "HOLD LEVEL"); setText(PT.live, "--"); }   // old calibration's numbers would mislead
        else { setText(PT.liveLbl, "LIVE PITCH"); setTextF(PT.live, "%+.1f" DEG, relPitchNow()); }
        if (lm == 0) {
            setText(PT.lean, calStep == 1 ? "LEAN: EYEBALL IT / USE A LEVEL" : "LEAN: CALIBRATE FIRST");
            setTextCol(PT.lean, C_GRAY);
        } else {
            float a = fabsf(lean);
            setTextF(PT.lean, "LEAN %s %.1f" DEG, lean >= 0 ? "R" : "L", a);
            setTextCol(PT.lean, a <= 2.0f ? C_LIME : (a <= 4.0f ? C_YELLOW : C_RED));
        }
    }

    // ---- angle source + live pin-41 link readout (strip under the header) ----
    {
        char lt[80];
        int lv = frameLinkText(lt, sizeof(lt));
        static const uint32_t col[] = { C_LIME, C_YELLOW, C_RED };
        setText(PT.mode, lt); setTextCol(PT.mode, col[lv < 0 || lv > 2 ? 1 : lv]);
    }
}

static void updateKeypad() {
    bool fdp = (keyTarget == KT_FD_PARAM && activeFdParamIdx >= 0);
    if (keyTarget == KT_PHASE)      setText(KP_title, "TYPE PHASE AMPS");
    else if (keyTarget == KT_LINE)  setText(KP_title, "TYPE LINE AMPS");
    else if (fdp)                   setTextF(KP_title, "SET %s", fdParams[activeFdParamIdx].name);
    else                            setText(KP_title, "TYPE CUTOFF ANGLE");

    const char* v = keyLen ? keyBuf : "_";
    if (keyTarget == KT_CUT) setTextF(KP_entry, "%s" DEG, v);
    else if (fdp)            setTextF(KP_entry, "%s %s", v, fdParams[activeFdParamIdx].unit);
    else                     setTextF(KP_entry, "%s A", v);

    if (keyTarget == KT_PHASE)     setTextF(KP_range, "RANGE %d-%d A", PHASE_MIN_A, PHASE_MAX_A);
    else if (keyTarget == KT_LINE) setTextF(KP_range, "RANGE %d-%d A", LINE_MIN_A, LINE_MAX_A);
    else if (fdp) setTextF(KP_range, "RANGE %.1f - %.1f %s", fdParams[activeFdParamIdx].minVal,
                           fdParams[activeFdParamIdx].maxVal, fdParams[activeFdParamIdx].unit);
    else setTextF(KP_range, "RANGE %.0f-%.0f DEG", CUT_MIN, CUT_MAX);
}

static void updateMusic() {
    bool ok = phoneSt.connected && phoneSt.hasMusic;
    if (!phoneSt.enabled)        { setText(MU.title, "Bluetooth is off");   setText(MU.artist, "Tap BACK, then the Bluetooth icon"); }
    else if (!phoneSt.connected) { setText(MU.title, "No phone connected"); setText(MU.artist, "Tap BACK, then the Bluetooth icon"); }
    else if (!phoneSt.hasMusic)  { setText(MU.title, "Nothing playing");    setText(MU.artist, "Start music on your phone"); }
    else { setText(MU.title, phoneSt.title[0] ? phoneSt.title : "Unknown track"); setText(MU.artist, phoneSt.artist); }
    setText(MU.src, ok ? phoneSt.app : (phoneSt.connected ? phoneSt.name : ""));
    setText(MU.state, ok ? (phoneSt.playing ? "PLAYING" : "PAUSED") : "");
    setTextCol(MU.state, phoneSt.playing ? C_LIME : C_GRAY);
    setBorderCol(MU.ring, ok && phoneSt.playing ? C_LIME : C_BORDER);
    setText(MU.play.lbl, ok && phoneSt.playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
    uint32_t c = phoneSt.connected ? C_CYAN : C_GRAY;
    styleBtn(MU.prev, C_BTN, c, c); styleBtn(MU.next, C_BTN, c, c);
    styleBtn(MU.play, phoneSt.connected ? C_LIME : C_BTN, phoneSt.connected ? C_LIME : C_GRAY, phoneSt.connected ? C_INK : C_GRAY);
}

static void updateLink() {
    uint32_t ic = !phoneSt.enabled ? C_GRAY : (phoneSt.connected ? C_LIME : C_CYAN);
    setBorderCol(LK.iconBox, ic); setTextCol(LK.icon, ic);
    if (!phoneSt.enabled) {
        setText(LK.status, "BLUETOOTH OFF"); setText(LK.detail, "Tap BT to turn on"); setText(LK.detail2, "");
    } else if (!phoneSt.connected) {
        setText(LK.status, "WAITING...");
        setText(LK.detail, "Visible as " PHONE_DEVICE_NAME); setText(LK.detail2, "Tap PAIR for steps");
    } else {
        setText(LK.status, "CONNECTED");
        const char* kind = phoneSt.kind == PH_IOS ? "iPhone" : (phoneSt.kind == PH_ANDROID ? "Android" : "Phone");
        setTextF(LK.detail, "%s  %s", phoneSt.name[0] ? phoneSt.name : kind, phoneSt.kind == PH_IOS ? "(ANCS)" : (phoneSt.kind == PH_ANDROID ? "(Chronos)" : ""));
        if (phoneSt.battery >= 0) setTextF(LK.detail2, "Phone battery %d%%", phoneSt.battery);
        else setText(LK.detail2, phoneSt.kind == PH_NONE ? "Identifying..." : "");
    }
    setTextCol(LK.status, ic);
    styleBtn(LK.bt, phoneSt.enabled ? C_LIME : C_BTN, phoneSt.enabled ? C_LIME : C_RED, phoneSt.enabled ? C_INK : C_RED, phoneSt.enabled ? "BT: ON" : "BT: OFF");
    styleBtn(LK.pair, linkShowPairHelp ? C_CYAN : C_BTN, C_CYAN, linkShowPairHelp ? C_INK : C_CYAN);
    styleBtn(LK.hold, notifHoldWhileRiding ? C_BTN : C_BTN, notifHoldWhileRiding ? C_YELLOW : C_BORDER,
             notifHoldWhileRiding ? C_YELLOW : C_GRAY,
             notifHoldWhileRiding ? "HOLD POP-UPS WHILE RIDING: ON" : "HOLD POP-UPS WHILE RIDING: OFF");

    setHidden(LK.help, !linkShowPairHelp);
    setText(LK.recentHdr, linkShowPairHelp ? "HOW TO PAIR" : "RECENT NOTIFICATIONS");
    PhoneNotif h[LINK_ROWS];
    int n = linkShowPairHelp ? 0 : phoneGetHistory(h, LINK_ROWS);
    for (int i = 0; i < LINK_ROWS; i++) {
        bool on = i < n;
        setHidden(LK.rowApp[i], !on); setHidden(LK.rowTitle[i], !on); setHidden(LK.rowMsg[i], !on);
        if (on) { setText(LK.rowApp[i], h[i].app); setText(LK.rowTitle[i], h[i].title); setText(LK.rowMsg[i], h[i].msg); }
    }
    setHidden(LK.empty, linkShowPairHelp || n > 0);

    // controller link
    FdBleState cs = fdBleState();
    bool cOn = fdBleEnabled();
    uint32_t cc = cs == FDB_CONNECTED ? C_LIME : (cs == FDB_NO_DATA ? C_YELLOW : (cOn ? C_CYAN : C_GRAY));
    setTextCol(LK.ctrlStatus, cc);
    if (cs == FDB_CONNECTED)
        setTextF(LK.ctrlStatus, "CONNECTED  %d dBm  %lu frames", fdBleRssi(), (unsigned long)fdCfg.bleFrames);
    else if (cs == FDB_NO_DATA)   setText(LK.ctrlStatus, "NO DATA - CLOSE FARDRIVER APP");
    else if (cs == FDB_CONNECTING) setText(LK.ctrlStatus, "CONNECTING...");
    else if (cs == FDB_SCANNING)  setTextF(LK.ctrlStatus, "%s (%u BT devices heard)", fdBleHasSaved() ? "SEARCHING" : "LOOKING", (unsigned)fdBleSeenCount());
    else                          setText(LK.ctrlStatus, "OFF");
    char a[24]; fdBleSavedName(a, sizeof(a));
    if (!a[0]) { char ad[18]; fdBleSavedAddr(ad, sizeof(ad)); if (ad[0]) strcpy(a, ad + 9); }
    setText(LK.ctrlDetail, a[0] ? a : "not paired");
    styleBtn(LK.ctrlBt, cOn ? C_LIME : C_BTN, cOn ? C_LIME : C_RED, cOn ? C_INK : C_RED, cOn ? "CTRL BT: ON" : "CTRL BT: OFF");
}

static void updatePopup() {
    if (phoneSt.ringing && !PU.callDismissed) {
        if (!PU.isCall) { PU.isCall = true; popupStyle(true); setText(PU.app, "INCOMING CALL"); setText(PU.hint, "ANSWER ON PHONE"); setText(PU.msg, ""); }
        setText(PU.title, phoneSt.caller[0] ? phoneSt.caller : "Unknown caller");
        setHidden(PU.root, false);
        return;
    }
    if (!phoneSt.ringing) PU.callDismissed = false;
    if (PU.isCall) { PU.isCall = false; setHidden(PU.root, true); }
    if (uiPopupActive() && (int32_t)(millis() - PU.until) > 0) setHidden(PU.root, true);
}

static void updateTrainer(float pitch) {
    const TrainerStats& t = trainer;
    TB.cur = pitch > 0 ? pitch : 0; TB.lo = t.lowDeg; TB.hi = t.highDeg;
    TB.cut = targetPitchCut; TB.gov = wheelieGovEnabled; TB.zone = t.zone;
    TB.maxDeg = fmaxf(t.highDeg, wheelieGovEnabled ? targetPitchCut : 0) + 10.0f;
    uint32_t key = ((uint32_t)(TB.cur * 4) << 12) ^ ((uint32_t)TB.lo << 4) ^ ((uint32_t)TB.hi << 20)
                 ^ ((uint32_t)(TB.cut * 2) << 8) ^ (TB.gov << 30) ^ ((uint32_t)TB.zone << 28);
    if (key != TB.key) { TB.key = key; lv_obj_invalidate(TB.obj); }

    // band labels follow the bar
    lv_area_t a; lv_obj_get_coords(TB.obj, &a);
    auto place = [&](lv_obj_t* l, float deg) { int x = bandX(TB, a, deg) - 20; if (lv_obj_get_x(l) != x) lv_obj_set_x(l, x); };
    setTextF(TR.loLbl, "%.0f" DEG, t.lowDeg);  place(TR.loLbl, t.lowDeg);
    setTextF(TR.hiLbl, "%.0f" DEG, t.highDeg); place(TR.hiLbl, t.highDeg);
    char cb[10]; fmtAngle(cb, sizeof(cb), targetPitchCut);
    setTextF(TR.cutLbl, "%s" DEG, cb); place(TR.cutLbl, targetPitchCut);
    bool cutClash = fabsf(targetPitchCut - t.highDeg) < TB.maxDeg * 0.09f;
    setHidden(TR.cutLbl, !wheelieGovEnabled || cutClash);

    setTextF(TR.angle, "%.1f" DEG, pitch);
    setTextCol(TR.angle, t.up ? ZONE_COL[t.zone] : C_WHITE);
    static const char* const ZTXT[4] = { "TOO LOW", "IN THE ZONE", "TOO HIGH", "CUTOFF!" };
    setText(TR.status, t.up ? ZTXT[t.zone] : "READY - LIFT THE FRONT");
    setTextCol(TR.status, t.up ? ZONE_COL[t.zone] : C_GRAY);
    setTextF(TR.loVal, "%.0f" DEG, t.lowDeg);
    setTextF(TR.hiVal, "%.0f" DEG, t.highDeg);

    setTextF(TR.timer, "%.2f", t.up ? t.curS : t.lastS);
    setTextCol(TR.timer, t.up ? ZONE_COL[t.zone] : C_WHITE);
    setTextF(TR.best, "BEST %.2fs", t.bestS);
    if (t.count) setTextF(TR.lastT, "LAST %.2fs", t.lastS); else setText(TR.lastT, "");
    setHidden(TR.newBest, !(millis() < t.newBestUntil && ((millis() / 250) & 1)));
    setTextF(TR.count, "%u", t.count);
    setTextF(TR.zoneT, "%.1fs", t.zoneS);
}

static void updateEnergy() {
    const EnergyLive& e = energy;
    setTextF(EN.kw, "%.1f", e.powerW / 1000.0f);
    float peak = fd.batteryVoltage * (float)targetLineAmps;
    int lit = peak > 1 ? (int)(clampf(e.powerW / peak, 0, 1) * 18 + 0.5f) : 0;
    segBarSet(EN.pwr, lit, e.powerW > peak * 0.85f ? C_RED : C_ORANGE);
    setTextF(EN.whUsed, "%.0f Wh", trip.whUsed);
    if (e.whPerMiLive > 0) setTextF(EN.whLive, "%.0f", e.whPerMiLive); else setText(EN.whLive, "--");

    if (e.rangeMi >= 0) setTextF(EN.range, "%.0f", e.rangeMi); else setText(EN.range, "--");
    setTextCol(EN.range, e.rangeMi >= 0 && e.rangeMi < 3 ? C_RED : C_WHITE);
    setTextF(EN.socLbl, "BATTERY %d%%   %.1f V", (int)(e.soc * 100 + 0.5f), fd.batteryVoltage);
    segBarSet(EN.soc, (int)(e.soc * 10 + 0.5f), e.soc < 0.2f ? C_RED : (e.soc < 0.4f ? C_YELLOW : C_LIME));
    if (e.whPerMiAvg > 0) setTextF(EN.avg, "TRIP AVG %.0f Wh/mi", e.whPerMiAvg);
    else setText(EN.avg, "TRIP AVG -- (ride 0.2 mi)");
    setTextF(EN.packBtn.lbl, "BATTERY PACK\n%uS  %.0f Ah\n%.1f kWh\n\nTAP TO EDIT", pack.series, pack.ah, e.packWh / 1000.0f);

    // chart: rescale to the visible window, values in 0.1 V
    static uint16_t lastCount = 0; static float lastNewest = -1;
    float newest = vHistCount ? vHist[vHistCount - 1] : 0;
    if (vHistCount != lastCount || newest != lastNewest) {
        lastCount = vHistCount; lastNewest = newest;
        float lo = 1e9f, hi = -1e9f;
        for (int i = 0; i < vHistCount; i++) { lo = fminf(lo, vHist[i]); hi = fmaxf(hi, vHist[i]); }
        if (vHistCount) {
            int32_t ymin = (int32_t)floorf(lo - 1.0f) * 10, ymax = (int32_t)ceilf(hi + 1.0f) * 10;
            lv_chart_set_range(EN.chart, LV_CHART_AXIS_PRIMARY_Y, ymin, ymax);
            int pad = VHIST_N - vHistCount;
            for (int i = 0; i < VHIST_N; i++)
                lv_chart_set_value_by_id(EN.chart, EN.ser, i, i < pad ? LV_CHART_POINT_NONE : (int32_t)lroundf(vHist[i - pad] * 10));
            lv_chart_refresh(EN.chart);
        }
    }
    setTextF(EN.rest, "REST %.1fV   NOW %.1fV", e.restV, fd.batteryVoltage);
    float sagPct = e.restV > 1 ? e.sagV / e.restV : 0;
    setTextF(EN.sag, "SAG %.1f V  (%.0f%%)", e.sagV, sagPct * 100);
    setTextCol(EN.sag, sagPct > 0.12f ? C_RED : (sagPct > 0.07f ? C_YELLOW : C_LIME));
}

static void updatePack() {
    setTextF(PK_s, "%uS", editPackSeries);
    setTextF(PK_ah, "%.0f Ah", editPackAh);
    setTextF(PK_info, "NOMINAL %.1f V\nFULL %.1f V\nEMPTY %.1f V\nENERGY %.2f kWh",
             editPackSeries * 3.7f, editPackSeries * 4.2f, editPackSeries * 3.23f, editPackSeries * 3.7f * editPackAh / 1000.0f);
}

static void updateTrip() {
    uint32_t sec = trip.rideMs / 1000;
    setTextF(TP2.v[0], "%lu:%02lu:%02lu", (unsigned long)(sec / 3600), (unsigned long)(sec / 60 % 60), (unsigned long)(sec % 60));
    setTextF(TP2.v[1], "%.1f mi", trip.distMi);
    setTextF(TP2.v[2], "%.1f mi", odoMi);
    setTextF(TP2.v[3], "%.0f mph", trip.topMph);
    float hrs = trip.rideMs / 3600000.0f;
    if (hrs > 0.002f) setTextF(TP2.v[4], "%.0f mph", trip.distMi / hrs); else setText(TP2.v[4], "--");
    setTextF(TP2.v[5], "%.0f A", trip.maxPhaseA);
    setTextF(TP2.v[6], "%.2f s", trip.longestWheelieS);
    setTextF(TP2.v[7], "%.1f" DEG, trip.maxAngle);
    setTextF(TP2.v[8], "%.0f Wh", trip.whUsed);

    LogStatus ls; logGetStatus(ls);
    if (!ls.sdOk)        { setText(TP2.sd, "NO SD CARD"); setTextCol(TP2.sd, C_RED); }
    else if (ls.error)   { setText(TP2.sd, "SD ERROR");   setTextCol(TP2.sd, C_RED); }
    else if (ls.freeGB >= 0) { setTextF(TP2.sd, "%.1f GB free", ls.freeGB); setTextCol(TP2.sd, C_GRAY); }
    else                 { setText(TP2.sd, "SD OK");      setTextCol(TP2.sd, C_GRAY); }

    if (ls.active) {
        uint32_t el = (millis() - ls.startMs) / 1000;
        char b[24]; snprintf(b, sizeof(b), "REC  %02lu:%02lu", (unsigned long)(el / 60), (unsigned long)(el % 60));
        bool blink = (millis() / 500) & 1;
        styleBtn(TP2.rec, blink ? C_RED : 0x8A1F28, C_RED, C_WHITE, b);
        setText(TP2.file, ls.file);
        setTextF(TP2.rows, "%lu rows  (10 per sec)", (unsigned long)ls.rows);
    } else {
        styleBtn(TP2.rec, C_BTN, ls.sdOk ? C_RED : C_BORDER, ls.sdOk ? C_RED : C_GRAY, "START LOG");
        setText(TP2.file, ls.file[0] ? ls.file : (ls.sdOk ? "Not recording" : "Insert a FAT32 card"));
        setText(TP2.rows, ls.file[0] ? "Saved to /rides" : "");
    }
    styleBtn(TP2.autoB, ls.autoOn ? C_CYAN : C_BTN, C_CYAN, ls.autoOn ? C_INK : C_CYAN, ls.autoOn ? "AUTO: ON" : "AUTO: OFF");
    bool armed = millis() < tripResetArmUntil;
    styleBtn(TP2.reset, armed ? C_RED : C_BTN, armed ? C_RED : C_BORDER, C_WHITE, armed ? "TAP AGAIN" : "RESET TRIP");
}

static void updateSound() {
    setTextF(SD2.vol, sndCfg.volume ? "%u%%" : "MUTE", sndCfg.volume);
    segBarSet(SD2.bar, sndCfg.volume / 10, sndCfg.volume >= 90 ? C_ORANGE : C_CYAN);
    setText(SD2.codec, audioOk() ? "" : "NO CODEC");
    setTextCol(SD2.codec, C_RED);
    const bool on[6] = { sndCfg.govAlert, sndCfg.trainer, sndCfg.overheat, sndCfg.lowBatt, sndCfg.notif, sndCfg.click };
    for (int i = 0; i < 6; i++) {
        char b[32]; snprintf(b, sizeof(b), "%s: %s", SND_NAMES[i], on[i] ? "ON" : "OFF");
        styleBtn(SD2.tog[i], on[i] ? C_LIME : C_BTN, on[i] ? C_LIME : C_BORDER, on[i] ? C_INK : C_GRAY, b);
    }
}

// ============================================================================
// PUBLIC API
// ============================================================================
static int shownWindow = -1;

bool uiMapTap(ActiveWindow w, int16_t x, int16_t y, int16_t& lx, int16_t& ly) {
    // the pop-up covers everything: a tap on it maps into the legacy pop-up box
    if (uiPopupActive() && x >= POP_X && x <= POP_X + POP_W && y >= POP_Y && y <= POP_Y + POP_H) {
        lx = POP_LX + POP_LW / 2; ly = POP_LY + POP_LH / 2; return true;
    }
    if (w < 0 || w >= WIN_COUNT) return false;
    for (int i = 0; ZN && i < ZC[w]; i++) {
        const Zone& z = ZN[w][i];
        if (z.obj && lv_obj_has_flag(z.obj, LV_OBJ_FLAG_HIDDEN)) continue;   // hidden button (e.g. HOLD -/+ in LIMIT) never steals the tap
        if (x >= z.x && x < z.x + z.w && y >= z.y && y < z.y + z.h) { lx = z.lx; ly = z.ly; return true; }
    }
    if (w == WIN_FD_SETTINGS) return fdMapTap(x, y, lx, ly);
    if (w == WIN_SDCARD) return sdMapTap(x, y, lx, ly);
    if (w == WIN_PROFILES) return profMapTap(x, y, lx, ly);
    return false;
}

// ============================================================================
// SPLASH — REDLINE LABS / SPOTTER  (shown once at boot, ~2.6 s)
// ============================================================================
static lv_obj_t* splashScr = nullptr;
static void animY(void* o, int32_t v)     { lv_obj_set_y((lv_obj_t*)o, v); }
static void animW(void* o, int32_t v)     { lv_obj_set_width((lv_obj_t*)o, v); }
static void animOpa(void* o, int32_t v)   { lv_obj_set_style_opa((lv_obj_t*)o, (lv_opa_t)v, 0); }
static void runAnim(lv_obj_t* o, lv_anim_exec_xcb_t cb, int32_t a, int32_t b, uint32_t ms, uint32_t delay,
                    lv_anim_path_cb_t path = lv_anim_path_ease_out) {
    lv_anim_t an; lv_anim_init(&an);
    lv_anim_set_var(&an, o); lv_anim_set_exec_cb(&an, cb); lv_anim_set_values(&an, a, b);
    lv_anim_set_duration(&an, ms); lv_anim_set_delay(&an, delay); lv_anim_set_path_cb(&an, path);
    lv_anim_start(&an);
}
void uiShowSplash() {
    lv_obj_t* s = splashScr = mkScreen();
    lv_obj_set_style_bg_color(s, lv_color_hex(0x000000), 0);
    // faint red glow rising from the bottom edge
    lv_obj_t* glow = lv_obj_create(s);
    lv_obj_remove_style_all(glow);
    lv_obj_set_size(glow, SW, 140); lv_obj_set_pos(glow, 0, SH - 140);
    lv_obj_set_style_bg_opa(glow, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(glow, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_grad_color(glow, lv_color_hex(0x160003), 0);
    lv_obj_set_style_bg_grad_dir(glow, LV_GRAD_DIR_VER, 0);

    lv_obj_t* rider = lv_image_create(s);
    lv_image_set_src(rider, &img_rider_big);
    lv_obj_set_pos(rider, (SW - img_rider_big.header.w) / 2, -4);

    lv_obj_t* brand = mkLabel(s, 0, 158, F_MD, C_RED, "REDLINE  LABS", SW, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_style_text_letter_space(brand, 5, 0);
    lv_obj_t* word = mkLabel(s, 0, 182, F_BLK76, C_WHITE, "SPOTTER", SW, LV_TEXT_ALIGN_CENTER);
    lv_obj_t* line = lv_obj_create(s);
    lv_obj_remove_style_all(line);
    lv_obj_set_style_bg_opa(line, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(line, lv_color_hex(C_RED), 0);
    lv_obj_set_style_radius(line, 2, 0);
    lv_obj_set_pos(line, 52, 276); lv_obj_set_size(line, 0, 5);
    lv_obj_t* tag = mkLabel(s, 0, 290, F_SM, C_GRAY, "WHEELIE GOVERNOR   |   FIRMWARE " FW_VERSION, SW, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_style_text_letter_space(tag, 2, 0);

    lv_obj_set_style_opa(brand, 0, 0); lv_obj_set_style_opa(word, 0, 0); lv_obj_set_style_opa(tag, 0, 0);
    runAnim(rider, animY, -170, -4, 650, 0, lv_anim_path_overshoot);   // rider drops in on the back wheel
    runAnim(brand, animOpa, 0, 255, 350, 300);
    runAnim(word,  animOpa, 0, 255, 450, 450);
    runAnim(line,  animW,   0, 376, 700, 650);                         // the redline sweeps across
    runAnim(tag,   animOpa, 0, 255, 400, 1100);
    lv_screen_load(s);
}
void uiEndSplash() {
    shownWindow = -1;                       // force uiUpdate to load the real screen
    lv_screen_load(scr[currentWindow]);
    shownWindow = (int)currentWindow;
    if (splashScr) { lv_obj_delete(splashScr); splashScr = nullptr; }
}

void uiInit() {
    memset(ZC, 0, sizeof(ZC));
    if (!ZN) ZN = (Zone (*)[MAX_ZONES])heap_caps_calloc(WIN_COUNT, sizeof(Zone) * MAX_ZONES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!ZN) ZN = (Zone (*)[MAX_ZONES])calloc(WIN_COUNT, sizeof(Zone) * MAX_ZONES);   // no PSRAM: fall back
    buildFdSettings();
    buildDashboard();
    buildSimple();
    buildWheelie();
    buildTuner(TP, WIN_PHASE_TUNE, "PHASE CURRENT", C_ORANGE, PHASE_PRESETS);
    buildTuner(TL, WIN_LINE_TUNE, "LINE CURRENT", C_CYAN, LINE_PRESETS);
    buildModeSelect();
    buildTempTune();
    buildPitchTune();
    buildKeypad();
    buildMusic();
    buildLink();
    buildTrainer();
    buildEnergy();
    buildPack();
    buildTrip();
    buildSound();
    buildSettings();
    buildSdCard();
    buildProfiles();
    buildKeyboard();
    buildRiders();
    buildTests();
    buildPopup();      // above screens, below toast/touch ring
    buildOverlay();
}

// Display-only pitch: smoothed + 0.3 deg dead-band, so sensor jitter does not redraw the angle
// numbers, arcs and the rotated rider image every frame. The governor itself still uses raw pitch.
static float displayPitch(float raw) {
    static float filt = 0, shown = 0; static bool init = false;
    if (!init) { filt = shown = raw; init = true; }
    filt += 0.35f * (raw - filt);
    if (fabsf(filt - shown) >= 0.3f) shown = filt;
    return shown;
}

void uiUpdate(float relativePitch, float holdSecs, bool isZeroing) {
    (void)holdSecs;
    relativePitch = displayPitch(relativePitch);
    phoneGetStatus(phoneSt);
    if ((int)currentWindow != shownWindow) {
        shownWindow = (int)currentWindow;
        lv_screen_load(scr[currentWindow]);
    }
    switch (currentWindow) {
        case WIN_FD_SETTINGS: updateFdSettings(); break;
        case WIN_PITCH_TUNE:  updatePitchTune(); break;
        case WIN_KEYPAD:      updateKeypad(); break;
        case WIN_SIMPLE:      updateSimple(); break;
        case WIN_WHEELIE:     updateWheelie(relativePitch, isZeroing); break;
        case WIN_PHASE_TUNE:  updateTuner(TP, editPhaseAmps); break;
        case WIN_LINE_TUNE:   updateTuner(TL, editLineAmps); break;
        case WIN_MODE_SELECT: updateModeSelect(); break;
        case WIN_TEMP_TUNE:   updateTempTune(); break;
        case WIN_MUSIC:       updateMusic(); break;
        case WIN_LINK:        updateLink(); break;
        case WIN_TRAINER:     updateTrainer(relativePitch); break;
        case WIN_ENERGY:      updateEnergy(); break;
        case WIN_PACK:        updatePack(); break;
        case WIN_TRIP:        updateTrip(); break;
        case WIN_SOUND:       updateSound(); break;
        case WIN_SETTINGS:    updateSettings(); break;
        case WIN_SDCARD:      updateSdCard(); break;
        case WIN_PROFILES:    updateProfiles(); break;
        case WIN_KEYBOARD:    updateKeyboard(); break;
        case WIN_RIDERS:      updateRiders(); break;
        case WIN_TESTS:       updateTests(relativePitch); break;
        case WIN_DASHBOARD:
        default:              updateDashboard(relativePitch, isZeroing); break;
    }
    updatePopup();
    updateOverlay();
}
