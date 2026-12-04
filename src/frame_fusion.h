#pragma once
// Dash-side frame pitch from the BNO08x's raw gyro + accelerometer (SH-2 mode only). LOGGED ONLY:
// the governor still uses the sensor's own angle (relPitchNow) until ride logs prove this one.
//
// Why: the sensor's own fusion trusts its accelerometer for "down", and wheel acceleration tilts that
// (it read ~9-10 deg on hard launches, -3 deg coasting). Here the gyro carries the angle, and the
// accelerometer only pulls it slowly back after the wheel's own acceleration (from wheel rpm) is taken
// out of it:   accel pitch = angle of the measured accel vector - atan(wheel accel / g)
// The wheel accel arrives ~0.4 s late (rpm slope window + controller frames), so the correction compares
// against the angle as it was FF_LAG_MS ago. The pull is also faded out when the accel magnitude says
// the bike is bouncing (bumps, landings).
//
// Pure C++, no Arduino calls: the host bench (test/frame) compiles it as is.
#include <stdint.h>

#ifndef FF_TAU_S
#define FF_TAU_S       2.0f     // accelerometer pull while moving, s (longer = trusts the gyro more)
#endif
#ifndef FF_TAU_STOP_S
#define FF_TAU_STOP_S  0.5f     // wheel stopped and frame still: settle fast
#endif
#ifndef FF_LAG_MS
#define FF_LAG_MS      400      // how late the wheel acceleration is, ms
#endif
#ifndef FF_MAX_PULL_DPS
#define FF_MAX_PULL_DPS 1.0f    // fastest the accelerometer may move the angle while moving, deg/s: a spinning
#endif                          //  rear wheel (wheel accel >> real accel) can only drag it ~1 deg per second
#define FF_MAX_PULL_STOP_DPS 20.0f
#define FF_GATE_LO_G   0.10f    // accel magnitude off from the expected by less than this: full pull
#define FF_GATE_HI_G   0.30f    // ... by more than this: no pull (bump / landing / jump)

void  ffReset();                                          // forget everything: pitch is NAN until it restarts
void  ffSetFrame(const float g0[3], const float nax[3]);  // calibration: level "up" vector + wheelie axis, sensor frame (resets)
void  ffGyro(float gx, float gy, float gz, float dt, uint32_t nowMs);          // rad/s; dt = s since the last gyro sample
void  ffAccel(float ax, float ay, float az, float wheelAccG, bool wheelStopped, uint32_t nowMs);   // m/s^2
float ffPitch(uint32_t nowMs);                            // deg, nose up +; NAN if not running or the gyro went quiet
float ffRateDps();                                        // pitch rate from the gyro, deg/s (nose up +)
bool  ffRateFresh(uint32_t nowMs);                         // calibrated and a gyro sample within the last 30 ms

// Game rotation vector quaternion (i, j, k, real) -> the same pitch/roll pair a UART-RVC packet carries,
// so the governor's angle path is unchanged whichever mode the sensor is in:
//   up vector in the sensor frame = (-sin p, sin r cos p, cos r cos p)
void  ffQuatToPitchRoll(const float q[4], float& pDeg, float& rDeg);
float ffVecPitch(const float cur[3], const float lvl[3], const float n[3]);   // signed angle of cur from lvl about n, deg
