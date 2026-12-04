#include "accel_tilt.h"
#include <math.h>

#define AT_N 12
static uint32_t atT[AT_N]; static float atV[AT_N]; static int atHead = 0, atCount = 0;
static uint32_t atLastFrame = 0, atLastTick = 0;
static float atAcc = 0.0f, atDeg = 0.0f; static uint16_t atRpm = 0;

void accelTiltReset() { atHead = atCount = 0; atLastFrame = atLastTick = 0; atAcc = atDeg = 0.0f; atRpm = 0; }

// least-squares slope of speed (m/s) over the samples inside the window, m/s^2
static float atSlope(uint32_t newest) {
    double st = 0, sv = 0, stt = 0, stv = 0; int n = 0;
    for (int k = 0; k < atCount; k++) {
        int i = (atHead - 1 - k + AT_N) % AT_N;
        if (newest - atT[i] > AT_WIN_MS) break;
        double t = ((int32_t)(atT[i] - newest)) / 1000.0;
        st += t; sv += atV[i]; stt += t * t; stv += t * atV[i]; n++;
    }
    if (n < 3) return 0.0f;
    double d = n * stt - st * st;
    return d > 1e-9 ? (float)((n * stv - st * sv) / d) : 0.0f;
}

void accelTiltTick(uint32_t nowMs, uint16_t rpm, uint32_t rpmFrameMs, float mphPerRpm) {
    if (rpmFrameMs && rpmFrameMs != atLastFrame && mphPerRpm > 0.0f) {      // new rpm sample
        atLastFrame = rpmFrameMs; atRpm = rpm;
        atT[atHead] = rpmFrameMs; atV[atHead] = rpm * mphPerRpm * 0.44704f;  // m/s
        atHead = (atHead + 1) % AT_N; if (atCount < AT_N) atCount++;
        float a = atSlope(rpmFrameMs);
        const float lim = AT_MAX_G * 9.81f;
        atAcc = a > lim ? lim : (a < -lim ? -lim : a);
    }
    if (!atLastFrame || nowMs - atLastFrame > AT_STALE_MS) atAcc = 0.0f;
    if (atLastTick) {
        float dt = (nowMs - atLastTick) / 1000.0f;
        if (dt > 0.0f && dt < 1.0f) {
            float target = AT_GAIN * atanf(atAcc / 9.81f) * 57.29578f;
            float tau = (atRpm <= AT_STOP_RPM && atAcc == 0.0f) ? AT_TAU_STOP_S : AT_TAU_S;
            atDeg += (target - atDeg) * dt / (tau + dt);
        }
    }
    atLastTick = nowMs;
}

float accelTiltDeg()  { return atDeg; }
float accelTiltAccG() { return atAcc / 9.81f; }
