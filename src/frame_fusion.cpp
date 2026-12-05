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
// The dash's estimate of "up" in the sensor's frame, carried by all three gyro axes. Pitch and pitch rate
// come from it. (Integrating only the gyro axis along the wheelie axis is wrong whenever the bike leans:
// in a leaned turn part of the turning rate lies along that axis, yaw rate x sin(lean). Two slow U-turns
// between ANGLE TEST runs read +15..+40 deg that way on ride 60.)
static float ffU[3] = {0, 0, 1};

static void cross3(const float a[3], const float b[3], float o[3]) {
    o[0] = a[1] * b[2] - a[2] * b[1]; o[1] = a[2] * b[0] - a[0] * b[2]; o[2] = a[0] * b[1] - a[1] * b[0];
}
static bool norm3(float v[3]) {
    float m = sqrtf(dot3(v, v)); if (!(m > 1e-6f)) return false;
    for (int i = 0; i < 3; i++) v[i] /= m;
    return true;
}
static void ffTurnU(const float axis[3], float rad) {    // turn the up estimate by rad about a unit axis (small angle)
    float c[3]; cross3(axis, ffU, c);
    float u[3] = { ffU[0] + rad * c[0], ffU[1] + rad * c[1], ffU[2] + rad * c[2] };
    if (norm3(u)) for (int i = 0; i < 3; i++) ffU[i] = u[i];
}
static void ffPitchFromU() { float p = ffVecPitch(ffU, ffG0, ffN); if (isfinite(p)) ffTh = p; }
static uint32_t ffGyroMs = 0, ffAccMs = 0, ffHistMs = 0;
#define FF_HIST_N    48                    // one entry per 10 ms -> 480 ms of history (> FF_LAG_MS)
#define FF_HIST_STEP 10
struct FfHist { uint32_t t; float th, thA; };
static FfHist ffHist[FF_HIST_N];
static int ffHead = 0, ffCount = 0;

// parked detector + lift integral: independent of the calibration (the very first CALIBRATE needs them)
static float ffGMag = 1e9f, ffGLast[3] = {0, 0, 0};
static float ffARef[3] = {0, 0, 0}, ffBiasSum[3] = {0, 0, 0}, ffBias[3] = {0, 0, 0};
static uint32_t ffStillT0 = 0, ffBiasN = 0, ffGyroAnyMs = 0;
static bool ffStill = false, ffBiasOk = false;
static volatile uint32_t ffLiftReq = 0;                 // bumped by ffLiftMark (loop task)
static uint32_t ffLiftSeen = 0, ffLiftT0 = 0;
static float ffLiftInt[3] = {0, 0, 0}, ffLiftBias[3] = {0, 0, 0};
static bool ffLiftArmed = false, ffLiftBroken = true;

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
    const float w[3] = {gx, gy, gz};
    ffGMag = sqrtf(dot3(w, w)) * R2D;
    for (int i = 0; i < 3; i++) ffGLast[i] = w[i];
    if (ffLiftReq != ffLiftSeen) {                       // tap 1: start integrating, with the bias measured while still
        ffLiftSeen = ffLiftReq; ffLiftT0 = nowMs ? nowMs : 1;
        ffLiftArmed = true; ffLiftBroken = !ffBiasOk;
        for (int i = 0; i < 3; i++) { ffLiftInt[i] = 0.0f; ffLiftBias[i] = ffBias[i]; }
    } else if (ffLiftArmed) {
        if (dt > 0.0f && dt < 0.05f && nowMs - ffGyroAnyMs <= 60) { for (int i = 0; i < 3; i++) ffLiftInt[i] += (w[i] - ffLiftBias[i]) * dt; }
        else ffLiftBroken = true;                        // samples lost: the integral is short by an unknown amount
        if (nowMs - ffLiftT0 > FF_LIFT_MAX_MS) ffLiftBroken = true;
    }
    ffGyroAnyMs = nowMs ? nowMs : 1;
    if (!ffFrame) return;
    ffGyroMs = nowMs ? nowMs : 1;
    if (!ffInit) { ffRate = -dot3(w, ffN) * R2D; return; }   // no attitude yet: the axis rate (exact with no lean)
    // "up" seen from the sensor turns opposite to the sensor: du/dt = -w x u. The pitch rate is how fast
    // that moves the angle within the pitch plane: (p x du/dt) . n / |p|^2, p = u without its n part.
    // Pure pitch gives -w.n as before; a turn about the true vertical gives 0, however far the bike leans.
    float ud[3]; cross3(w, ffU, ud); for (int i = 0; i < 3; i++) ud[i] = -ud[i];
    float un = dot3(ffU, ffN), pv[3] = { ffU[0] - un * ffN[0], ffU[1] - un * ffN[1], ffU[2] - un * ffN[2] };
    float pm2 = dot3(pv, pv), pc[3]; cross3(pv, ud, pc);
    ffRate = pm2 > 0.04f ? dot3(pc, ffN) / pm2 * R2D : -dot3(w, ffN) * R2D;   // (front past ~78 deg: axis rate)
    if (dt > 0.0f && dt < 0.05f) {
        float u[3] = { ffU[0] + ud[0] * dt, ffU[1] + ud[1] * dt, ffU[2] + ud[2] * dt };
        if (norm3(u)) for (int i = 0; i < 3; i++) ffU[i] = u[i];
        ffPitchFromU();
    }
}

static void ffStillTrack(const float a[3], uint32_t nowMs) {
    const float g = 9.80665f;
    float amag = sqrtf(dot3(a, a)) / g;
    float d[3] = { (a[0] - ffARef[0]) / g, (a[1] - ffARef[1]) / g, (a[2] - ffARef[2]) / g };
    bool gyroFresh = ffGyroAnyMs && nowMs - ffGyroAnyMs <= 30;
    bool calm = gyroFresh && ffGMag < FF_STILL_GYRO_DPS && fabsf(amag - 1.0f) < FF_STILL_ACC_G;
    if (!calm || !ffStillT0 || sqrtf(dot3(d, d)) > FF_STILL_VEC_G) {     // (re)start the still run here
        ffStill = false; ffStillT0 = calm ? (nowMs ? nowMs : 1) : 0;
        for (int i = 0; i < 3; i++) { ffARef[i] = a[i]; ffBiasSum[i] = 0.0f; }
        ffBiasN = 0;
        return;
    }
    for (int i = 0; i < 3; i++) ffBiasSum[i] += ffGLast[i];
    ffBiasN++;
    if (nowMs - ffStillT0 >= FF_STILL_MS) {
        ffStill = true;
        if (ffBiasN >= 100) { for (int i = 0; i < 3; i++) ffBias[i] = ffBiasSum[i] / ffBiasN; ffBiasOk = true; }
        if (ffBiasN >= 2000) { for (int i = 0; i < 3; i++) ffBiasSum[i] = 0.0f; ffBiasN = 0; }   // keep it fresh, bounded
    }
}

void ffAccel(float ax, float ay, float az, float wheelAccG, bool wheelStopped, uint32_t nowMs) {
    const float a[3] = {ax, ay, az};
    ffStillTrack(a, nowMs);
    if (!ffFrame) return;
    float thA = ffVecPitch(a, ffG0, ffN);
    if (!isfinite(thA)) return;
    const bool speed = isfinite(wheelAccG);              // no speed source: only the sensor itself can say "parked"
    if (!speed) wheelStopped = ffStill;
    float wa = (speed && !wheelStopped) ? wheelAccG : 0.0f; // wheel stopped: the bike isn't accelerating,
                                                            //  whatever the late rpm slope still says
    float tilt = atanf(wa) * R2D;                     // how far the wheel's acceleration leans the accel vector
    if (!ffInit) {                                    // start from the accelerometer (the bike is normally parked)
        for (int i = 0; i < 3; i++) ffU[i] = a[i];
        if (!norm3(ffU)) return;
        ffTurnU(ffN, -tilt / R2D);                    // minus the wheel's acceleration lean
        ffPitchFromU(); ffInit = true; ffAccMs = ffHistMs = nowMs; ffHead = ffCount = 0;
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
    // The fast settle needs the bike really still, not just the wheel: a rear wheel locked under hard braking
    // reads 0 rpm while the bike still decelerates (ride 61 ANGLE TEST stops: -0.5 g, the angle was dragged
    // -9 deg), and at walking pace in a U-turn the controller already reports 0 rpm. The sensor's own
    // stillness (1 s of quiet gyro + accelerometer) confirms it.
    const bool settle = wheelStopped && ffStill;
    if (settle) err = thA - ffTh;                     // stopped: no acceleration now, so compare NOW (the reading
                                                      //  from 0.4 s ago may still hold the braking / coasting tilt)
    float amag = sqrtf(dot3(a, a)) / 9.80665f;
    float dev = fabsf(amag - sqrtf(1.0f + wa * wa));
    float w = dev <= FF_GATE_LO_G ? 1.0f : (dev >= FF_GATE_HI_G ? 0.0f : (FF_GATE_HI_G - dev) / (FF_GATE_HI_G - FF_GATE_LO_G));
    bool still = settle && fabsf(ffRate) < 5.0f;
    float tau = still ? FF_TAU_STOP_S : (speed ? FF_TAU_S : FF_TAU_NOSPEED_S);
    float lim = (still ? FF_MAX_PULL_STOP_DPS : (speed ? FF_MAX_PULL_DPS : FF_MAX_PULL_NOSPEED_DPS)) * dt;
    float pull = err * w * dt / (tau + dt);
    pull = pull > lim ? lim : (pull < -lim ? -lim : pull);
    ffTurnU(ffN, pull / R2D);                         // pitch part of "up": about the wheelie axis
    // Sideways part of "up" (lean): the gyro carries it; the accelerometer only trims gyro drift out of it,
    // slowly, and not while turning (in a turn the accelerometer leans with the bike). It matters only for
    // keeping turning out of the pitch rate. Stopped: settle it as fast as the pitch part.
    float yawDps = fabsf(dot3(ffGLast, ffU)) * R2D;
    float fax[3]; cross3(ffN, ffU, fax);
    if (norm3(fax) && (still || yawDps < FF_ROLL_YAW_DPS)) {
        float er = ffVecPitch(a, ffU, fax);
        if (isfinite(er)) {
            float rt = still ? FF_TAU_STOP_S : FF_TAU_ROLL_S, rl = (still ? FF_MAX_PULL_STOP_DPS : FF_MAX_PULL_ROLL_DPS) * dt;
            float rp = er * w * dt / (rt + dt);
            rp = rp > rl ? rl : (rp < -rl ? -rl : rp);
            ffTurnU(fax, rp / R2D);
        }
    }
    ffPitchFromU();
}

float ffPitch(uint32_t nowMs) {
    if (!ffFrame || !ffInit || !ffGyroMs || nowMs - ffGyroMs > 100) return NAN;
    return ffTh;
}
float ffRateDps() { return ffRate; }
bool ffImuStill() { return ffStill; }

void ffLiftMark() { ffLiftReq = ffLiftReq + 1; }

int ffLiftCheck(const float nax[3], float liftDeg, float& gyroDeg) {
    gyroDeg = NAN;
    // read by the loop task while the imu task integrates: at tap 2 the bike is held still, so a torn read
    // across the three floats differs by at most one 5 ms sample of near-zero rotation
    if (!ffLiftArmed || ffLiftSeen != ffLiftReq || ffLiftBroken) return -1;
    float mn = sqrtf(dot3(nax, nax));
    if (mn < 1e-6f || !(fabsf(liftDeg) > 1.0f)) return -1;
    float n[3] = { nax[0] / mn, nax[1] / mn, nax[2] / mn };
    float in[3] = { ffLiftInt[0], ffLiftInt[1], ffLiftInt[2] };
    gyroDeg = -dot3(in, n) * R2D;                     // same sign rule as ffRate: nose up +
    ffLiftArmed = false;
    return (gyroDeg * liftDeg > 0.0f && fabsf(gyroDeg - liftDeg) <= 0.25f * fabsf(liftDeg)) ? 1 : 0;
}
bool ffRateFresh(uint32_t nowMs) { uint32_t g = ffGyroMs; return ffFrame && g && (int32_t)(nowMs - g) <= 30; }
