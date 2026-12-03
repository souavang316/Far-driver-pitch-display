// ui.h — LVGL presentation layer for SPOTTER (480x320 landscape)
#pragma once
#include <stdint.h>
#include "app_state.h"
struct PhoneNotif;
void uiInit();                                                   // build all screens once (after lv_init + display)
void uiShowSplash();                                             // REDLINE LABS / SPOTTER boot splash
void uiEndSplash();                                              // switch to the saved page, free splash
void uiUpdate(float relativePitch, float holdSecs, bool isZeroing); // push live state into widgets (~20 Hz)

// Touch: translate a real 480x320 touch into the legacy 640x172 point the tap logic expects.
// Returns false when the touch hits no control.
bool uiMapTap(ActiveWindow w, int16_t x, int16_t y, int16_t& lx, int16_t& ly);
bool uiFdListArea(int16_t x, int16_t y);                         // drag here scrolls the parameter cards
bool uiFdDragBegin(int16_t x, int16_t y);                        // true = finger is on a slider / curve bar
void uiFdDragMove(int16_t x, int16_t y);
void uiFdDragEnd();
bool uiSdFormatHit(int16_t x, int16_t y);
bool uiProfListArea(int16_t x, int16_t y);                       // drag here scrolls the profile list                        // finger on the FORMAT button (hold to format)
int  fdCatFirst(int cat);                                        // first parameter index of a category
int  fdCatCount(int cat);

// Phone notification pop-up (drawn on the top layer, above every screen)
void uiShowNotif(const PhoneNotif& n);
bool uiPopupActive();
bool uiPopupHit(int16_t x, int16_t y);                           // legacy coordinates
void uiDismissPopup();
