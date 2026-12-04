#include "frame_fusion.h"
#include <math.h>

static const float R2D = 57.29578f;

static float dot3(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

float ffVecPitch(const float curIn[3], const float lvlIn[3], const float n[3]) {
    float cur[3] = {curIn[0], curIn[1], curIn[2]}, lvl[3] = {lvlIn[0], lvlIn[1], lvlIn[2]};
    float dc = dot3(cur, n), dl = dot3(lvl, n);
    for (int i = 0; i < 3; i++) { cur[i] -= dc * n[i]; lvl[i] -= dl * n[i]; }
    float mc = sqrtf(dot3(cur, cur)), ml = sqrtf(dot3(lvl, lvl));
    if (mc < 1e-6f || ml < 1e-6f) return NAN;
    float c = dot3(cur, lvl) / (mc * ml);
    c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
    float ang = acosf(c) * R2D;
    float cx[3] = { lvl[1] * cur[2] - lvl[2] * cur[1], lvl[2] * cur[0] - lvl[0] * cur[2], lvl[0] * cur[1] - lvl[1] * cur[0] };
    return dot3(cx, n) < 0 ? -ang : ang;
}

void ffQuatToPitchRoll(const float q[4], float& pDeg, float& rDeg) {
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float u0 = 2.0f * (x * z - w * y), u1 = 2.0f * (y * z + w * x), u2 = 1.0f - 2.0f * (x * x + y * y);
    u0 = u0 > 1.0f ? 1.0f : (u0 < -1.0f ? -1.0f : u0);
    pDeg = -asinf(u0) * R2D;
    rDeg = atan2f(u1, u2) * R2D;
}

// ---- state ----
static float ffG0[3] = {0, 0, 1}, ffN[3] = {1, 0, 0};
static bool ffFrame = false, ffInit = false;
static float ffTh = 0.0f, ffRate = 0.0f;
static uint32_t ffGyroMs = 0, ffAccMs = 0, ffHistMs = 0;
#define FF_HIST_N    48                    // one entry per 10 ms -> 480 ms of history (> FF_LAG_MS)
#define FF_HIST_STEP 10
struct FfHist { uint32_t t; float th, thA; };
static FfHist ffHist[FF_HIST_N];
static int ffHead = 0, ffCount = 0;

void ffReset() { ffInit = false; ffRate = 0.0f; ffGyroMs = ffAccMs = ffHistMs = 0; ffHead = ffCount = 0; }

void ffSetFrame(const float g0[3], const float nax[3]) {
    float m0 = sqrtf(dot3(g0, g0)), mn = sqrtf(dot3(nax, nax));
    ffReset();
    ffFrame = m0 > 1e-6f && mn > 1e-6f;
    if (!ffFrame) return;
    for (int i = 0; i < 3; i++) { ffG0[i] = g0[i] / m0; ffN[i] = nax[i] / mn; }
}

// The sensor turning by +a about the wheelie axis turns "up", as the sensor sees it, by -a about that
// axis, so the pitch (angle of "up" from the level "up") changes by minus the gyro rate about the axis.
void ffGyro(float gx, float gy, float gz, float dt, uint32_t nowMs) {
    if (!ffFrame) return;
    const float w[3] = {gx, gy, gz};
    ffRate = -dot3(w, ffN) * R2D;
    ffGyroMs = nowMs ? nowMs : 1;
    if (!ffInit) return;
    if (dt > 0.0f && dt < 0.05f) ffTh += ffRate * dt;
}

void ffAccel(float ax, float ay, float az, float wheelAccG, bool wheelStopped, uint32_t nowMs) {
    if (!ffFrame) return;
    const float a[3] = {ax, ay, az};
    float thA = ffVecPitch(a, ffG0, ffN);
    if (!isfinite(thA)) return;
    float wa = (isfinite(wheelAccG) && !wheelStopped) ? wheelAccG : 0.0f;   // wheel stopped: the bike isn't accelerating,
                                                                            //  whatever the late rpm slope still says
    float tilt = atanf(wa) * R2D;                     // how far the wheel's acceleration leans the accel vector
    if (!ffInit) {                                    // start from the accelerometer (the bike is normally parked)
        ffTh = thA - tilt; ffInit = true; ffAccMs = ffHistMs = nowMs; ffHead = ffCount = 0;
        return;
    }
    float dt = (nowMs - ffAccMs) / 1000.0f; ffAccMs = nowMs;
    if (nowMs - ffHistMs >= FF_HIST_STEP || ffCount == 0) {
        ffHist[ffHead] = { nowMs, ffTh, thA }; ffHead = (ffHead + 1) % FF_HIST_N;
        if (ffCount < FF_HIST_N) ffCount++;
        ffHistMs = nowMs;
    }
    if (!(dt > 0.0f && dt < 0.1f)) return;
    // the history entry closest to FF_LAG_MS ago: the angle then, and what the accelerometer said then
    const FfHist* old = nullptr;
    for (int k = 0; k < ffCount; k++) {
        const FfHist& h = ffHist[(ffHead - 1 - k + FF_HIST_N) % FF_HIST_N];
        old = &h;
        if (nowMs - h.t >= FF_LAG_MS) break;
    }
    if (!old) return;
    // What the accelerometer says minus what we had then, two ways: with the wheel's acceleration taken out
    // (the bike is accelerating with the wheel), and without (the frame isn't feeling it: bike on a stand,
    // or the rear wheel spinning). Whichever explains the accelerometer better wins. On the road the first
    // one wins by the full tilt (~14 deg on a hard launch); on a stand the second one does.
    float errWheel = (old->thA - tilt) - old->th, errNone = old->thA - old->th;
    float err = fabsf(errNone) < fabsf(errWheel) ? errNone : errWheel;
    if (wheelStopped) err = thA - ffTh;               // stopped: no acceleration now, so compare NOW (the reading
                                                      //  from 0.4 s ago may still hold the braking / coasting tilt)
    float amag = sqrtf(dot3(a, a)) / 9.80665f;
    float dev = fabsf(amag - sqrtf(1.0f + wa * wa));
    float w = dev <= FF_GATE_LO_G ? 1.0f : (dev >= FF_GATE_HI_G ? 0.0f : (FF_GATE_HI_G - dev) / (FF_GATE_HI_G - FF_GATE_LO_G));
    bool still = wheelStopped && fabsf(ffRate) < 5.0f;
    float tau = still ? FF_TAU_STOP_S : FF_TAU_S, lim = (still ? FF_MAX_PULL_STOP_DPS : FF_MAX_PULL_DPS) * dt;
    float pull = err * w * dt / (tau + dt);
    ffTh += pull > lim ? lim : (pull < -lim ? -lim : pull);
}

float ffPitch(uint32_t nowMs) {
    if (!ffFrame || !ffInit || !ffGyroMs || nowMs - ffGyroMs > 100) return NAN;
    return ffTh;
}
float ffRateDps() { return ffRate; }
bool ffRateFresh(uint32_t nowMs) { uint32_t g = ffGyroMs; return ffFrame && g && (int32_t)(nowMs - g) <= 30; }
