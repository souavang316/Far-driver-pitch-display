// Acceleration-tilt estimate for the frame sensor (BNO085, UART-RVC).
// Ride 53 / ANGLE TEST: the sensor's angle is pulled toward the false "tilt" that forward
// acceleration fakes, about atan(a/g) at full gain, delayed ~0.5 s and smoothed with a ~3-4 s time
// constant. This module rebuilds that error from the WHEEL's acceleration (controller rpm), so
// corrected angle = sensor angle - accelTiltDeg().
// Plain C++ (no Arduino): the firmware, the host sims and test/angle/replay.cpp compile this same file.
#pragma once
#include <stdint.h>

#ifndef AT_TAU_S
#define AT_TAU_S     3.5f     // smoothing of the error (fit on ride 53: 3-4 s)
#endif
#ifndef AT_GAIN
#define AT_GAIN      1.0f     // fraction of atan(a/g) (fit: 0.9-1.2)
#endif
#ifndef AT_TAU_STOP_S
#define AT_TAU_STOP_S 0.5f    // wheel stopped: the sensor re-levels within ~0.5 s (ride 55 regen stops), so the model lets go fast
#endif
#define AT_STOP_RPM  30       // at or below this the wheel counts as stopped
#define AT_WIN_MS    700      // wheel acceleration = slope of speed over the last 0.7 s of rpm frames
#define AT_STALE_MS  1000     // no rpm frame for this long -> acceleration taken as 0
#define AT_MAX_G     0.5f     // clamp (wheel spin / bad frames)

void  accelTiltReset();
// Call often (every loop). rpmFrameMs = arrival time of the newest rpm frame (a new value = new sample).
void  accelTiltTick(uint32_t nowMs, uint16_t rpm, uint32_t rpmFrameMs, float mphPerRpm);
float accelTiltDeg();         // modelled false tilt, degrees (+ = reads nose-up while speeding up)
float accelTiltAccG();        // current wheel acceleration estimate, g
