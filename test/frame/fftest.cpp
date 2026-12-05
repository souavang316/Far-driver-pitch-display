// Host bench for the SH-2 frame sensor link (src/sh2_uart.cpp) and the dash-side gyro angle
// (src/frame_fusion.cpp). No hardware:
//   g++ -std=gnu++17 -O2 fftest.cpp -o /tmp/fftest && /tmp/fftest
// Exits non-zero if any check fails. Expected output: last_run.txt.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <random>
#include <vector>
#include "../../src/sh2_uart.cpp"
#include "../../src/frame_fusion.cpp"

static int fails = 0, checks = 0;
static void check(bool ok, const char* what, double v = NAN) {
    checks++; if (!ok) fails++;
    if (std::isnan(v)) printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    else printf("  %s %s (%.2f)\n", ok ? "ok  " : "FAIL", what, v);
}

// ---------------- 3x3 helpers ----------------
struct M3 { double m[3][3]; };
static M3 rotX(double a) { double c = cos(a), s = sin(a); return {{{1,0,0},{0,c,-s},{0,s,c}}}; }
static M3 rotY(double a) { double c = cos(a), s = sin(a); return {{{c,0,s},{0,1,0},{-s,0,c}}}; }
static M3 rotZ(double a) { double c = cos(a), s = sin(a); return {{{c,-s,0},{s,c,0},{0,0,1}}}; }
static M3 mul(const M3& a, const M3& b) { M3 r{}; for (int i=0;i<3;i++) for (int j=0;j<3;j++) for (int k=0;k<3;k++) r.m[i][j] += a.m[i][k]*b.m[k][j]; return r; }
static M3 tr(const M3& a) { M3 r; for (int i=0;i<3;i++) for (int j=0;j<3;j++) r.m[i][j] = a.m[j][i]; return r; }
static void app(const M3& a, const double v[3], double o[3]) { for (int i=0;i<3;i++) o[i] = a.m[i][0]*v[0]+a.m[i][1]*v[1]+a.m[i][2]*v[2]; }
static const double D2R = M_PI / 180.0, G = 9.80665;

// ---------------- the simulated bike ----------------
// Bike frame: x forward, y left, z up. Nose-up pitch th = rotation about -y.
// The sensor is bolted on with rotation 'mount' (sensor -> bike).
struct Sim {
    M3 mount;
    double biasDps = 0, gyroNoiseDps = 0.05, accNoiseG = 0.01, lagS = 0.40;
    double bumpG = 0;                        // random vertical jolts (bumps), g
    bool noSpeed = false;                    // controller gives no speed: wheel accel NAN, wheelStopped unknown
    double vibG = 0;                         // riding vibration while moving (per axis, g)
    double gyroSign = 1;                     // -1: gyro axes wired backwards relative to the orientation
    double dropEvery = 0;                    // lose a gyro sample every N steps (0 = never)
    std::mt19937 rng{7};
    std::vector<double> wheelHist;           // wheel accel history, for the lag
    // per step inputs
    double th = 0, thDot = 0, aFwd = 0;      // true pitch (deg), pitch rate (deg/s), forward accel (g)
    double psi = 0, yawRate = 0, phi = 0;    // heading (deg), turn rate (deg/s), lean (deg, + = right side down)
    double v = 0;                            // speed, m/s (for the turn's centripetal acceleration)
    bool haveS = false; M3 Sprev;            // last sensor->world, to differentiate into the gyro reading
    double rateErrMax = 0;                   // worst |ffRateDps - true pitch rate| while gyro runs
    double wheelOverride = NAN;              // wheelspin: what the wheel says instead of aFwd (g)
    bool stopped = true;
    bool wheelLocked = false;                // rear wheel locked: the controller says 0 rpm, the bike still slides
    uint32_t ms = 0; long stepN = 0; int gapSteps = 0;
    double rmsS = 0, maxErr = 0; int n = 0;
    M3 sensorToWorld() const { return mul(rotZ(psi * D2R), mul(rotX(phi * D2R), mul(rotY(-th * D2R), mount))); }
    void upVec(double th_, float out[3]) const {
        M3 R = mul(rotY(-th_ * D2R), mount); double ez[3] = {0,0,1}, u[3]; app(tr(R), ez, u);
        for (int i=0;i<3;i++) out[i] = (float)u[i];
    }
    void calibrate() {                       // what CALIBRATE does: level "up", then lifted "up", axis = cross
        float g0[3], lift[3]; upVec(0, g0); upVec(15, lift);
        float n[3] = { g0[1]*lift[2]-g0[2]*lift[1], g0[2]*lift[0]-g0[0]*lift[2], g0[0]*lift[1]-g0[1]*lift[0] };
        float m = sqrtf(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]); for (int i=0;i<3;i++) n[i] /= m;
        ffSetFrame(g0, n);
    }
    void step(double dt) {                   // 200 Hz: one gyro + one accel sample
        std::normal_distribution<double> N(0, 1);
        ms += (uint32_t)lround(dt * 1000);
        psi += yawRate * dt;
        if (!stopped) v += aFwd * G * dt; else v = 0;
        M3 S = sensorToWorld();               // gyro = the sensor's own turn since the last step (pitch, lean, yaw)
        if (!haveS) { Sprev = S; haveS = true; }
        M3 dR = mul(tr(Sprev), S); Sprev = S;
        double ws[3] = { (dR.m[2][1] - dR.m[1][2]) / (2 * dt), (dR.m[0][2] - dR.m[2][0]) / (2 * dt), (dR.m[1][0] - dR.m[0][1]) / (2 * dt) };
        for (int i=0;i<3;i++) ws[i] = gyroSign * ws[i] + (biasDps + gyroNoiseDps * N(rng)) * D2R;
        stepN++;
        bool drop = dropEvery > 0 && stepN % (long)dropEvery == 0;
        if (!drop) ffGyro((float)ws[0], (float)ws[1], (float)ws[2], (float)(dt * (1 + gapSteps)), ms);
        gapSteps = drop ? gapSteps + 1 : 0;
        if (gapSteps > 8) gapSteps = 100;    // longer than the SH-2 handler accepts: it passes dt = 0
        double bump = bumpG > 0 ? bumpG * N(rng) : 0;
        double h = psi * D2R, cen = v * yawRate * D2R;       // centripetal, towards the inside of the turn
        double fw[3] = { aFwd * G * cos(h) - cen * sin(h), aFwd * G * sin(h) + cen * cos(h), G * (1 + bump) }, fs[3];
        app(tr(sensorToWorld()), fw, fs);
        double vib = stopped ? 0 : vibG;
        for (int i=0;i<3;i++) fs[i] += (accNoiseG + vib) * G * N(rng);
        double wheel = std::isnan(wheelOverride) ? aFwd : wheelOverride;
        wheelHist.push_back(wheel);
        size_t lagN = (size_t)lround(lagS / dt);
        double wheelLate = wheelHist.size() > lagN ? wheelHist[wheelHist.size() - 1 - lagN] : 0;
        ffAccel((float)fs[0], (float)fs[1], (float)fs[2], noSpeed ? NAN : (float)wheelLate, noSpeed ? false : (stopped || wheelLocked), ms);
        float p = ffPitch(ms);
        if (std::isfinite(p) && n > 0) rateErrMax = fmax(rateErrMax, fabs(ffRateDps() - thDot));
        if (std::isfinite(p)) { double e = p - th; rmsS += e*e; n++; if (fabs(e) > maxErr) maxErr = fabs(e); }
    }
    void axis(float n[3]) const {            // the wheelie axis CALIBRATE derives (level up x lifted up)
        float g0[3], lift[3]; upVec(0, g0); upVec(15, lift);
        n[0] = g0[1]*lift[2]-g0[2]*lift[1]; n[1] = g0[2]*lift[0]-g0[0]*lift[2]; n[2] = g0[0]*lift[1]-g0[1]*lift[0];
        float m = sqrtf(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]); for (int i=0;i<3;i++) n[i] /= m;
    }
    void resetStats() { rmsS = 0; maxErr = 0; n = 0; rateErrMax = 0; }
    double rms() const { return n ? sqrt(rmsS / n) : NAN; }
};

// the sensor's own fusion, as measured on the bike (ride 53/57): accel tilt low-passed with tau 3.5 s
struct OldSensor { double deg = 0; void step(double aG, double dt) { deg += (atan(aG) / D2R - deg) * dt / (3.5 + dt); } };

static const double DT = 0.005;

static void settle(Sim& s, double secs) { s.stopped = true; s.aFwd = 0; s.thDot = 0; for (double t = 0; t < secs; t += DT) s.step(DT); }

// hard launch then coast, front never lifts. Returns the old sensor's peak for comparison.
static double launchCoast(Sim& s, double aLaunch, double tLaunch, double aCoast, double tCoast) {
    OldSensor old; double oldPeak = 0;
    s.stopped = false;
    for (double t = 0; t < tLaunch; t += DT) { s.aFwd = aLaunch; s.step(DT); old.step(aLaunch, DT); oldPeak = fmax(oldPeak, old.deg); }
    for (double t = 0; t < tCoast; t += DT)  { s.aFwd = aCoast;  s.step(DT); old.step(aCoast, DT);  oldPeak = fmax(oldPeak, old.deg); }
    s.aFwd = 0; s.stopped = true;
    return oldPeak;
}

static void scenarioSet(const char* name, M3 mount) {
    printf("\n== mount: %s ==\n", name);
    {   Sim s; s.mount = mount; s.calibrate();
        settle(s, 3); s.resetStats(); settle(s, 5);
        check(s.maxErr < 0.3, "parked level: angle stays at 0", s.maxErr);
        // lift the front slowly to 20 deg on the stand, hold
        s.stopped = true;
        for (double t = 0; t < 2; t += DT) { s.thDot = 10; s.th += 10 * DT; s.step(DT); }
        s.thDot = 0; for (double t = 0; t < 2; t += DT) s.step(DT);
        float p = ffPitch(s.ms);
        check(fabs(p - 20) < 0.5, "front lifted 20 deg: reads 20, nose up is +", p);
        for (double t = 0; t < 2; t += DT) { s.thDot = -10; s.th -= 10 * DT; s.step(DT); }
        s.thDot = 0; settle(s, 2);
        check(fabs(ffPitch(s.ms)) < 0.5, "back down: reads 0", ffPitch(s.ms));
    }
    {   Sim s; s.mount = mount; s.calibrate(); settle(s, 3); s.resetStats();
        double oldPeak = launchCoast(s, 0.25, 2.5, -0.05, 12);
        settle(s, 2);
        printf("  hard launch 0.25 g 2.5 s + 12 s coast: old sensor peak %.1f deg, gyro angle max error %.2f, rms %.2f\n", oldPeak, s.maxErr, s.rms());
        check(s.maxErr < 1.5, "hard launch + coast, front down: gyro angle within 1.5 deg", s.maxErr);
    }
    {   Sim s; s.mount = mount; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.aFwd = 0.25;
        for (double t = 0; t < 1.0; t += DT) s.step(DT);
        for (double t = 0; t < 1.0; t += DT) { s.thDot = 25; s.th += 25 * DT; s.step(DT); }   // wheelie up to 25 deg
        s.thDot = 0; for (double t = 0; t < 1.0; t += DT) s.step(DT);
        double errAtTop = ffPitch(s.ms) - s.th;
        s.aFwd = 0;
        for (double t = 0; t < 1.0; t += DT) { s.thDot = -25; s.th -= 25 * DT; s.step(DT); }
        s.thDot = 0; s.aFwd = -0.05; for (double t = 0; t < 4; t += DT) s.step(DT);
        check(fabs(errAtTop) < 1.0, "wheelie to 25 deg while accelerating: reads within 1 deg at the top", errAtTop);
        check(s.maxErr < 1.5, "wheelie up and down: whole run within 1.5 deg", s.maxErr);
    }
}

int main() {
    printf("== SH-2 parser ==\n");
    {
        static std::vector<Sh2Report> got; static int resets = 0, feats = 0; static uint32_t part = 0, featUs = 0;
        Sh2Handlers h{};
        h.report = [](const Sh2Report& r) { got.push_back(r); };
        h.resetDone = []() { resets++; };
        h.productId = [](uint32_t p, uint8_t, uint8_t, uint16_t, uint32_t) { part = p; };
        h.feature = [](uint8_t, uint32_t us) { feats++; featUs = us; };
        sh2Begin(h);
        auto feed = [](const uint8_t* f, size_t n) { for (size_t i = 0; i < n; i++) sh2Feed(f[i]); };
        uint8_t fr[400]; size_t n;
        // reset complete on channel 1
        uint8_t rc[] = {5, 0, 1, 0, 0x01};
        n = sh2Wrap(fr, sizeof fr, rc, sizeof rc); feed(fr, n);
        check(resets == 1, "reset complete seen");
        // input packet: base timestamp + game RV + gyro + accel, values chosen so 7E/7D bytes need stuffing
        uint8_t p[64]; int k = 0;
        p[k++] = 0; p[k++] = 0; p[k++] = 3; p[k++] = 9;                          // header, length filled below
        p[k++] = 0xFB; p[k++] = 0x7E; p[k++] = 0x7D; p[k++] = 0; p[k++] = 0;   // base timestamp
        int16_t q[4] = { 0x7E7D, -2000, 1000, 15000 };
        p[k++] = 0x08; p[k++] = 0x41; p[k++] = 3; p[k++] = 0;
        for (int i = 0; i < 4; i++) { p[k++] = q[i] & 0xFF; p[k++] = (uint8_t)(q[i] >> 8); }
        int16_t gy[3] = { 512, -256, 0x7D7E };
        p[k++] = 0x02; p[k++] = 0x10; p[k++] = 2; p[k++] = 0;
        for (int i = 0; i < 3; i++) { p[k++] = gy[i] & 0xFF; p[k++] = (uint8_t)(gy[i] >> 8); }
        int16_t ac[3] = { 0, 256, 2510 };
        p[k++] = 0x01; p[k++] = 0x11; p[k++] = 3; p[k++] = 0;
        for (int i = 0; i < 3; i++) { p[k++] = ac[i] & 0xFF; p[k++] = (uint8_t)(ac[i] >> 8); }
        p[0] = (uint8_t)k;
        n = sh2Wrap(fr, sizeof fr, p, k);
        bool stuffed = false; for (size_t i = 2; i + 1 < n; i++) if (fr[i] == 0x7D) stuffed = true;
        check(stuffed, "test packet really needed byte stuffing");
        uint8_t two[800]; memcpy(two, fr, n); memcpy(two + n, fr, n);           // back to back, shared flags
        feed(two, 2 * n);
        check(got.size() == 6, "two packets -> 6 reports", (double)got.size());
        if (got.size() >= 3) {
            check(got[0].id == 0x08 && got[0].seq == 0x41 && fabsf(got[0].v[0] - 0x7E7D / 16384.0f) < 1e-6f && fabsf(got[0].v[3] - 15000 / 16384.0f) < 1e-6f, "game RV decoded (Q14)");
            check(got[1].id == 0x02 && fabsf(got[1].v[0] - 1.0f) < 1e-6f && fabsf(got[1].v[2] - 0x7D7E / 512.0f) < 1e-4f, "gyro decoded (Q9 rad/s)");
            check(got[2].id == 0x01 && fabsf(got[2].v[1] - 1.0f) < 1e-6f && fabsf(got[2].v[2] - 2510 / 256.0f) < 1e-4f, "accel decoded (Q8 m/s^2)");
        }
        // corrupted: length says more than arrived -> bad, nothing decoded
        size_t before = got.size(); uint32_t bad0 = sh2Stats().badFrames;
        uint8_t badp[] = {40, 0, 3, 1, 0x01, 0, 0, 0};
        n = sh2Wrap(fr, sizeof fr, badp, sizeof badp); feed(fr, n);
        check(got.size() == before && sh2Stats().badFrames == bad0 + 1, "short packet rejected");
        // a report we don't know stops the parse of that packet (no garbage reports)
        uint8_t unk[] = {0, 0, 3, 2, 0x55, 1, 2, 3, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        unk[0] = sizeof unk; n = sh2Wrap(fr, sizeof fr, unk, sizeof unk); feed(fr, n);
        check(got.size() == before && sh2Stats().unknownReports >= 1, "unknown report: rest of packet skipped");
        // line noise in front of a good frame: the parser recovers at the next flag
        uint8_t noise[] = {0x13, 0x7D, 0xAA, 0x00, 0xFF};
        feed(noise, sizeof noise);
        n = sh2Wrap(fr, sizeof fr, p, k); feed(fr, n);
        check(got.size() == before + 3, "recovers after line noise");
        // over-long garbage between flags: dropped, then recovers
        fr[0] = 0x7E; feed(fr, 1); for (int i = 0; i < 500; i++) sh2Feed(0x11);
        n = sh2Wrap(fr, sizeof fr, p, k); feed(fr, n);
        check(sh2Stats().overflows >= 1 && got.size() == before + 6, "overflow dropped, next packet fine");
        // product ID + feature responses on channel 2
        uint8_t pid[4 + 16] = {20, 0, 2, 0, 0xF8, 0, 3, 2, 0x98, 0xA4, 0x98, 0x00, 1, 0, 0, 0, 7, 0, 0, 0};
        n = sh2Wrap(fr, sizeof fr, pid, sizeof pid); feed(fr, n);
        check(part == 10003608, "product ID part number", (double)part);
        uint8_t fc[4 + 17] = {21, 0, 2, 0, 0xFC, 0x08, 0, 0, 0, 0x10, 0x27, 0, 0};
        n = sh2Wrap(fr, sizeof fr, fc, sizeof fc); feed(fr, n);
        check(feats == 1 && featUs == 10000, "feature response: 10000 us", (double)featUs);
        // what we send: set feature frame layout
        uint8_t sf[SH2_FRAME_MAX]; size_t sn = sh2MakeSetFeature(sf, sizeof sf, 0x08, 10000);
        check(sn == 24 && sf[0] == 0x7E && sf[1] == 0x01 && sf[2] == 21 && sf[4] == 2 && sf[6] == 0xFD && sf[7] == 0x08 && sf[sn - 1] == 0x7E,
              "set-feature frame: 7E 01 | len 21, channel 2 | FD 08 ... | 7E");
        check(sh2MakeSetFeature(sf, 10, 0x08, 10000) == 0, "builder refuses a too-small buffer");
    }

    printf("\n== quaternion -> pitch/roll (same convention as the RVC packets) ==\n");
    {
        std::mt19937 r(3); std::uniform_real_distribution<double> U(-1, 1); double worst = 0;
        for (int i = 0; i < 2000; i++) {
            double q[4] = {U(r), U(r), U(r), U(r)}; double m = sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
            for (double& v : q) v /= m;
            double x = q[0], y = q[1], z = q[2], w = q[3];
            // sensor -> world rotation matrix; "up" seen by the sensor = its third row
            double up[3] = { 2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y) };
            float qf[4] = {(float)x, (float)y, (float)z, (float)w}, p, rr; ffQuatToPitchRoll(qf, p, rr);
            double g[3] = { -sin(p*D2R), sin(rr*D2R)*cos(p*D2R), cos(rr*D2R)*cos(p*D2R) };
            double c = g[0]*up[0]+g[1]*up[1]+g[2]*up[2]; worst = fmax(worst, acos(fmin(1.0, c)) / D2R);
        }
        check(worst < 0.05, "RVC-style up vector rebuilt from the quaternion matches (worst deg)", worst);
    }

    scenarioSet("flat, arrow forward", rotZ(0));
    scenarioSet("upside down, turned 90 deg, tilted 12 deg", mul(rotY(12 * D2R), mul(rotZ(90 * D2R), rotX(180 * D2R))));

    printf("\n== harder cases (flat mount) ==\n");
    {   Sim s; s.mount = rotZ(0); s.biasDps = 0.3; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.aFwd = 0; for (double t = 0; t < 30; t += DT) s.step(DT);
        check(s.maxErr < 1.0, "gyro bias 0.3 deg/s for 30 s cruising: stays within 1 deg", s.maxErr); }
    {   Sim s; s.mount = rotZ(0); s.bumpG = 0.4; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; for (double t = 0; t < 20; t += DT) s.step(DT);
        printf("  rough road: max %.2f, rms %.2f deg\n", s.maxErr, s.rms());
        check(s.maxErr < 1.5, "rough road (0.4 g random jolts every sample) 20 s: within 1.5 deg", s.maxErr); }
    {   Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.aFwd = 0.2; s.wheelOverride = 0.5;               // rear wheel spinning up faster than the bike
        for (double t = 0; t < 1.0; t += DT) s.step(DT);
        s.wheelOverride = NAN; for (double t = 0; t < 3; t += DT) s.step(DT);
        printf("  wheelspin 1 s (wheel says 0.5 g, bike does 0.2 g): max error %.2f deg\n", s.maxErr);
        check(s.maxErr < 1.5, "wheelspin 1 s: error stays under 1.5 deg", s.maxErr); }
    for (double secs : {3.0, 10.0}) {                                         // stand test: wheel spins, bike doesn't move
        Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.wheelOverride = 0.3; for (double t = 0; t < secs; t += DT) s.step(DT);
        s.wheelOverride = -0.3; for (double t = 0; t < 2; t += DT) s.step(DT);
        s.wheelOverride = NAN; s.stopped = true; for (double t = 0; t < 2; t += DT) s.step(DT);
        char m[96]; snprintf(m, sizeof m, "stand spin-up %.0f s (wheel 0.3 g, bike still) + spin-down: within 0.5 deg", secs);
        check(s.maxErr < 0.5, m, s.maxErr);
    }
    {   Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3); s.resetStats();           // hand-lift the front while the wheel spins
        s.stopped = false; s.wheelOverride = 0.3; for (double t = 0; t < 1; t += DT) s.step(DT);
        for (double t = 0; t < 1.5; t += DT) { s.thDot = 10; s.th += 10 * DT; s.step(DT); }
        s.thDot = 0; for (double t = 0; t < 2; t += DT) s.step(DT);
        check(s.maxErr < 0.5, "stand: front lifted to 15 deg by hand while the wheel spins up: within 0.5 deg", s.maxErr); }
    {   Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3); s.resetStats();           // hard brake to a stop
        s.stopped = false; s.aFwd = -0.5; for (double t = 0; t < 1.0; t += DT) s.step(DT);
        s.aFwd = 0; s.stopped = true; for (double t = 0; t < 2; t += DT) s.step(DT);  // the late wheel signal still says -0.5 g
        check(s.maxErr < 0.5, "hard brake to a stop: no jump after the wheel stops", s.maxErr); }
    for (int run = 0; run < 4; run++) {   // U-turn at walking-to-jogging pace, leaned in, like turning round between ANGLE TEST runs
        int ns = run & 1; double spinUp = run < 2 ? 1.0 : 3.0;                                  // ~1 or ~3 m/s
        Sim s; s.mount = mul(rotY(12 * D2R), mul(rotZ(90 * D2R), rotX(180 * D2R))); s.noSpeed = ns; s.vibG = 0.05;
        s.calibrate(); settle(s, 3);
        s.stopped = false; s.aFwd = 0.1; for (double t = 0; t < spinUp; t += DT) s.step(DT);
        s.aFwd = 0; s.resetStats();
        for (int dir : {1, -1}) {
            double yr = 60 * dir, lean = atan(s.v * yr * D2R / G) / D2R;
            for (double t = 0; t < 0.5; t += DT) { s.phi = -lean * t / 0.5; s.step(DT); }        // lean in
            s.yawRate = yr; for (double t = 0; t < 3.0; t += DT) s.step(DT);                      // 180 deg of turn
            s.yawRate = 0; for (double t = 0; t < 0.5; t += DT) { s.phi = -lean * (1 - t / 0.5); s.step(DT); }
            s.phi = 0;
        }
        printf("  U-turns both ways at %.1f m/s, %.0f deg lean%s: pitch max error %.2f deg, rate max error %.2f deg/s\n",
               s.v, fabs(atan(s.v * 60 * D2R / G) / D2R), ns ? " (no speed source)" : "", s.maxErr, s.rateErrMax);
        char m1[96]; snprintf(m1, sizeof m1, "U-turns%s: gyro angle within 1.5 deg (turning is not pitch)", ns ? " (no speed)" : "");
        check(s.maxErr < 1.5, m1, s.maxErr);
        char m2[96]; snprintf(m2, sizeof m2, "U-turns%s: pitch rate within 1.5 deg/s (governor rate)", ns ? " (no speed)" : "");
        check(s.rateErrMax < 1.5, m2, s.rateErrMax);
    }
    for (double bias : {0.1, 0.3}) {   // a minute of riding about: S-bends and U-turns, gyro drifting on every axis
        Sim s; s.mount = rotZ(0); s.vibG = 0.05; s.biasDps = bias; s.calibrate(); settle(s, 3);
        s.stopped = false; s.aFwd = 0.1; for (double t = 0; t < 3.0; t += DT) s.step(DT);
        s.aFwd = 0; s.resetStats();
        for (int k = 0; k < 10; k++) {
            double yr = (k % 2 ? -45 : 45), lean = atan(s.v * yr * D2R / G) / D2R;
            for (double t = 0; t < 0.5; t += DT) { s.phi = -lean * t / 0.5; s.step(DT); }
            s.yawRate = yr; for (double t = 0; t < 2.0 + k % 3; t += DT) s.step(DT);
            s.yawRate = 0; for (double t = 0; t < 0.5; t += DT) { s.phi = -lean * (1 - t / 0.5); s.step(DT); }
            s.phi = 0; for (double t = 0; t < 2.0; t += DT) s.step(DT);
        }
        printf("  60 s of bends at %.1f m/s with %.1f deg/s gyro drift: pitch max error %.2f deg, rate max error %.2f deg/s\n", s.v, bias, s.maxErr, s.rateErrMax);
        double la = bias < 0.2 ? 1.5 : 3.0, lr = bias < 0.2 ? 1.5 : 2.5;   // 0.3 deg/s on all axes: pessimistic for a BNO08x
        char m1[96], m2[96];
        snprintf(m1, sizeof m1, "a minute of bends, gyro drift %.1f deg/s: angle within %.1f deg", bias, la);
        snprintf(m2, sizeof m2, "a minute of bends, gyro drift %.1f deg/s: rate within %.1f deg/s", bias, lr);
        check(s.maxErr < la, m1, s.maxErr);
        check(s.rateErrMax < lr, m2, s.rateErrMax);
    }
    {   // a wheelie while turning: the pitch rate must still be the pitch rate
        Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3);
        s.stopped = false; s.aFwd = 0.15; for (double t = 0; t < 1.0; t += DT) s.step(DT);
        s.phi = -10; s.yawRate = 30; for (double t = 0; t < 0.2; t += DT) s.step(DT);
        s.resetStats();
        for (double t = 0; t < 1.0; t += DT) { s.thDot = 20; s.th += 20 * DT; s.step(DT); }
        s.thDot = 0; for (double t = 0; t < 0.5; t += DT) s.step(DT);
        check(s.rateErrMax < 1.5, "wheelie to 20 deg in a 30 deg/s leaned turn: rate within 1.5 deg/s", s.rateErrMax);
        check(s.maxErr < 1.5, "wheelie to 20 deg in a leaned turn: angle within 1.5 deg", s.maxErr);
    }
    {   // ANGLE TEST stop on ride 61: the rear wheel locks, reads 0 rpm, the bike slides on at -0.5 g
        Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3);
        s.stopped = false; s.aFwd = 0.2; for (double t = 0; t < 2.0; t += DT) s.step(DT);
        s.resetStats();
        s.aFwd = -0.5; for (double t = 0; t < 0.4; t += DT) s.step(DT);
        s.wheelLocked = true; for (double t = 0; t < 0.6; t += DT) s.step(DT);                 // sliding, wheel at 0
        s.wheelLocked = false; s.aFwd = 0; s.stopped = true; for (double t = 0; t < 3; t += DT) s.step(DT);
        check(s.maxErr < 1.5, "rear wheel locks 0.6 s before the bike stops (-0.5 g): no dip", s.maxErr);
    }
    {   // walking-pace U-turn with the controller already reporting 0 rpm
        Sim s; s.mount = rotZ(0); s.vibG = 0.05; s.calibrate(); settle(s, 3);
        s.stopped = false; s.aFwd = 0.05; for (double t = 0; t < 1.0; t += DT) s.step(DT);     // ~0.5 m/s
        s.aFwd = 0; s.wheelLocked = true; s.resetStats();
        double yr = 90, lean = atan(s.v * yr * D2R / G) / D2R;
        for (double t = 0; t < 0.3; t += DT) { s.phi = -lean * t / 0.3; s.step(DT); }
        s.yawRate = yr; for (double t = 0; t < 2.0; t += DT) s.step(DT);
        s.yawRate = 0; for (double t = 0; t < 0.3; t += DT) { s.phi = -lean * (1 - t / 0.3); s.step(DT); }
        s.phi = 0; for (double t = 0; t < 1.0; t += DT) s.step(DT);
        check(s.maxErr < 1.5, "walking-pace U-turn, controller says 0 rpm: angle within 1.5 deg", s.maxErr);
        check(s.rateErrMax < 1.5, "walking-pace U-turn, controller says 0 rpm: rate within 1.5 deg/s", s.rateErrMax);
    }
    for (double lag : {0.25, 0.6}) {
        Sim s; s.mount = rotZ(0); s.lagS = lag; s.calibrate(); settle(s, 3); s.resetStats();
        launchCoast(s, 0.25, 2.5, -0.05, 12);
        char m[96]; snprintf(m, sizeof m, "wheel accel %.2f s late instead of 0.40: hard launch still within 2 deg", lag);
        check(s.maxErr < 2.0, m, s.maxErr);
    }
    {   Sim s; s.mount = rotZ(0); s.calibrate(); settle(s, 3);
        s.ms += 150; check(std::isnan(ffPitch(s.ms)), "gyro silent 150 ms: angle reported as missing (NAN)"); }
    {   ffReset(); check(std::isnan(ffPitch(1000)), "after reset: NAN until samples arrive"); }

    printf("\n== CALIBRATE lift proves the gyro rate (no wheel speed) ==\n");
    // tap 1 still at level, wait, lift by hand (some roll wobble), hold, wait, tap 2. Returns ffLiftCheck's verdict.
    auto liftRun = [](Sim& s, double waitS, double liftDeg, float& gDeg) {
        settle(s, 2);                                    // still: the bias gets measured
        ffLiftMark();
        settle(s, waitS);
        double rate = 15;                                // deg/s
        for (double t = 0; t < liftDeg / rate; t += DT) { s.thDot = rate; s.th += rate * DT; s.step(DT); }
        s.thDot = 0; settle(s, waitS);
        float n[3]; s.axis(n);
        return ffLiftCheck(n, (float)s.th, gDeg);
    };
    for (int m = 0; m < 2; m++) {
        M3 mount = m ? mul(rotY(12 * D2R), mul(rotZ(90 * D2R), rotX(180 * D2R))) : rotZ(0);
        Sim s; s.mount = mount; s.noSpeed = true; s.calibrate(); settle(s, 1);
        float g; int r = liftRun(s, 1, 15, g);
        char msg[96]; snprintf(msg, sizeof msg, "%s: 15 deg lift matches (gyro deg)", m ? "odd mount" : "flat mount");
        check(r == 1 && fabs(g - 15) < 1.0, msg, g);
    }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.biasDps = 0.3; s.calibrate(); settle(s, 1);
        float g; int r = liftRun(s, 20, 12, g);
        check(r == 1, "gyro bias 0.3 deg/s, 40 s between taps: bias taken out, still matches (gyro deg)", g); }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.gyroSign = -1; s.calibrate(); settle(s, 1);
        float g; int r = liftRun(s, 1, 15, g);
        check(r == 0, "gyro wired backwards: MISMATCH (never proven)", g); }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.calibrate(); settle(s, 1);
        float g; settle(s, 2); ffLiftMark(); s.dropEvery = 0;
        for (double t = 0; t < 1; t += DT) { s.thDot = 15; s.th += 15 * DT; s.step(DT); if (t > 0.5 && t < 0.56) s.ms += 100; }
        s.thDot = 0; settle(s, 1); float n[3]; s.axis(n);
        check(ffLiftCheck(n, (float)s.th, g) == -1, "gyro gap of 100 ms during the lift: not checked (-1)"); }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.calibrate(); settle(s, 1);
        float g; int r = liftRun(s, 31, 15, g);
        check(r == -1, "taps more than 60 s apart: not checked (-1)"); }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.calibrate(); settle(s, 1);
        float g; liftRun(s, 1, 15, g); float n[3]; s.axis(n);
        check(ffLiftCheck(n, 15, g) == -1, "a second check without a new tap 1: not checked (-1)"); }

    printf("\n== no speed source (controller sends nothing) ==\n");
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.calibrate(); settle(s, 3);
        check(ffImuStill(), "parked: the sensor alone says PARKED");
        s.resetStats(); settle(s, 5);
        check(s.maxErr < 0.3, "parked level: angle stays at 0", s.maxErr);
        for (double t = 0; t < 2; t += DT) { s.thDot = 10; s.th += 10 * DT; s.step(DT); }
        s.thDot = 0; settle(s, 3);
        check(fabs(ffPitch(s.ms) - 20) < 0.5, "front lifted 20 deg on the stand: reads 20", ffPitch(s.ms)); }
    for (double vib : {0.05, 0.15}) {
        Sim s; s.mount = rotZ(0); s.noSpeed = true; s.vibG = vib; s.calibrate(); settle(s, 3); s.resetStats();
        OldSensor old; double oldPeak = 0; bool stillWhileMoving = false;
        s.stopped = false;
        for (double t = 0; t < 2.5; t += DT) { s.aFwd = 0.25; s.step(DT); old.step(0.25, DT); oldPeak = fmax(oldPeak, old.deg); stillWhileMoving |= ffImuStill(); }
        for (double t = 0; t < 12; t += DT) { s.aFwd = -0.05; s.step(DT); old.step(-0.05, DT); stillWhileMoving |= ffImuStill(); }
        double launchErr = s.maxErr;
        s.aFwd = 0; for (double t = 0; t < 20; t += DT) { s.step(DT); stillWhileMoving |= ffImuStill(); }   // cruise, steady speed
        printf("  vibration %.2f g: hard launch + coast max error %.2f deg (sensor's own fusion %.1f), after 20 s cruise %.2f\n", vib, launchErr, oldPeak, ffPitch(s.ms) - s.th);
        char m1[96]; snprintf(m1, sizeof m1, "vib %.2f g: hard launch + coast within 3.5 deg (old sensor ~7)", vib);
        check(launchErr < 3.5, m1, launchErr);
        char m2[96]; snprintf(m2, sizeof m2, "vib %.2f g: never called parked while riding", vib);
        check(!stillWhileMoving, m2);
        s.stopped = true; s.resetStats();                 // stop; error left from the ride settles once parked
        double before = fabs(ffPitch(s.ms) - s.th);
        for (double t = 0; t < 3; t += DT) s.step(DT);
        char m3[96]; snprintf(m3, sizeof m3, "vib %.2f g: parked 3 s after the ride: back within 0.3 deg (was %.2f)", vib, before);
        check(fabs(ffPitch(s.ms) - s.th) < 0.3, m3, ffPitch(s.ms) - s.th);
    }
    {   Sim s; s.mount = rotZ(0); s.noSpeed = true; s.vibG = 0.05; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.aFwd = 0.25;
        for (double t = 0; t < 1.0; t += DT) s.step(DT);
        for (double t = 0; t < 1.0; t += DT) { s.thDot = 25; s.th += 25 * DT; s.step(DT); }
        s.thDot = 0; for (double t = 0; t < 1.0; t += DT) s.step(DT);
        double errAtTop = ffPitch(s.ms) - s.th;
        check(fabs(errAtTop) < 1.5, "wheelie to 25 deg while accelerating: within 1.5 deg at the top", errAtTop); }
    for (double bias : {0.1, 0.3}) {   // the slow pull corrects gyro drift less: error settles near bias x tau / gate
        Sim s; s.mount = rotZ(0); s.noSpeed = true; s.vibG = 0.05; s.biasDps = bias; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; for (double t = 0; t < 30; t += DT) s.step(DT);
        double lim = bias < 0.2 ? 1.5 : 4.0;
        char m[96]; snprintf(m, sizeof m, "gyro bias %.1f deg/s, 30 s cruising: within %.1f deg", bias, lim);
        check(s.maxErr < lim, m, s.maxErr); }
    {   // the known weak spot: a perfectly smooth, steady, gentle acceleration looks exactly like parked on a slope
        Sim s; s.mount = rotZ(0); s.noSpeed = true; s.vibG = 0; s.calibrate(); settle(s, 3); s.resetStats();
        s.stopped = false; s.aFwd = 0.08; bool st = false;
        for (double t = 0; t < 8; t += DT) { s.step(DT); st |= ffImuStill(); }
        printf("  info: NO vibration, steady 0.08 g for 8 s: called parked %s, error %.2f deg (real riding vibration prevents this; the dash logs any case)\n",
               st ? "YES" : "no", s.maxErr); }

    printf("\n%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
