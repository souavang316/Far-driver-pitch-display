#pragma once
// Dash-side frame pitch from the BNO08x's raw gyro + accelerometer (SH-2 mode only). All three gyro axes
// carry an estimate of "up"; pitch and pitch rate are read from it, so leaning into a turn is not pitch. LOGGED ONLY:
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
// Lean part of the up estimate: gyro drift trimmed by the accelerometer slowly, never while turning
#define FF_TAU_ROLL_S        10.0f
#define FF_MAX_PULL_ROLL_DPS 0.5f
#define FF_ROLL_YAW_DPS      10.0f
// No speed source (a controller that tells the dash nothing, wheelAccG = NAN): the wheel's acceleration
// can't be taken out, so the accelerometer is trusted less while moving: a slower, weaker pull. A launch
// then leaks in far less than in the sensor's own fusion (sim: ~1.5-3 deg instead of ~7 deg).
#ifndef FF_TAU_NOSPEED_S
#define FF_TAU_NOSPEED_S       5.0f
#endif
#ifndef FF_MAX_PULL_NOSPEED_DPS
#define FF_MAX_PULL_NOSPEED_DPS 0.4f
#endif
// "Parked" from the sensor itself (used for the fast settle when there is no speed source): for
// FF_STILL_MS the gyro stayed under FF_STILL_GYRO_DPS, the accel magnitude within FF_STILL_ACC_G of 1 g,
// and the accel vector within FF_STILL_VEC_G of where it was when the stillness began. Riding vibration
// breaks the last test even at a steady speed; a perfectly smooth steady acceleration would not (it looks
// exactly like parked on a slope), which is why the dash logs every time this disagrees with the wheel.
#define FF_STILL_MS        1000
#define FF_STILL_GYRO_DPS  1.5f
#define FF_STILL_ACC_G     0.03f
#define FF_STILL_VEC_G     0.06f
#define FF_GATE_LO_G   0.10f    // accel magnitude off from the expected by less than this: full pull
#define FF_GATE_HI_G   0.30f    // ... by more than this: no pull (bump / landing / jump)

void  ffReset();                                          // forget everything: pitch is NAN until it restarts
void  ffSetFrame(const float g0[3], const float nax[3]);  // calibration: level "up" vector + wheelie axis, sensor frame (resets)
void  ffGyro(float gx, float gy, float gz, float dt, uint32_t nowMs);          // rad/s; dt = s since the last gyro sample
void  ffAccel(float ax, float ay, float az, float wheelAccG, bool wheelStopped, uint32_t nowMs);   // m/s^2
                                                          //  wheelAccG NAN = no speed source (wheelStopped ignored)
float ffPitch(uint32_t nowMs);                            // deg, nose up +; NAN if not running or the gyro went quiet
float ffRateDps();                                        // pitch rate from the gyro, deg/s (nose up +)
bool  ffRateFresh(uint32_t nowMs);                         // calibrated and a gyro sample within the last 30 ms
bool  ffImuStill();                                        // parked, judged from the gyro + accelerometer alone (see FF_STILL_*)

// CALIBRATE lift check, no wheel speed needed. Tap 1 (bike still, level) calls ffLiftMark(); from then on
// the gyro vector (minus the bias measured while still) is integrated in the sensor's frame. Tap 2 (still,
// lifted) calls ffLiftCheck with the new wheelie axis and the lift the orientation reports. For a turn
// about one axis the integral is exactly angle x axis, so its part along the wheelie axis must match the
// lift. Returns 1 match (sign right, within 25 %), 0 mismatch, -1 can't tell (no gyro, samples lost, the
// two taps more than FF_LIFT_MAX_MS apart, or no stillness before tap 1 to measure the bias).
#define FF_LIFT_MAX_MS 60000
void  ffLiftMark();
int   ffLiftCheck(const float nax[3], float liftDeg, float& gyroDeg);

// Game rotation vector quaternion (i, j, k, real) -> the same pitch/roll pair a UART-RVC packet carries,
// so the governor's angle path is unchanged whichever mode the sensor is in:
//   up vector in the sensor frame = (-sin p, sin r cos p, cos r cos p)
void  ffQuatToPitchRoll(const float q[4], float& pDeg, float& rDeg);
float ffVecPitch(const float cur[3], const float lvl[3], const float n[3]);   // signed angle of cur from lvl about n, deg
