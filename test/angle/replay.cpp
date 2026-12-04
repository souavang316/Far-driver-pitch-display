// Replays a ride CSV through the firmware's accel_tilt.cpp: how much of the frame angle is
// explained by wheel acceleration? Build: g++ -std=gnu++17 -O2 replay.cpp -o /tmp/replay
// Run:   /tmp/replay ride_0053.csv [from-to seconds ...]   (no windows = whole file)
// Prints rms of the raw angle vs the corrected angle (raw - accelTiltDeg) over the windows, and
// the gain of raw-on-model (1.0 = the model explains the error fully, 0 = not at all).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include "../../src/accel_tilt.cpp"
struct W { double a, b; };
int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: replay ride.csv [from-to ...]\n"); return 1; }
    FILE* f = fopen(argv[1], "r"); if (!f) { perror(argv[1]); return 1; }
    std::vector<W> win; for (int i = 2; i < argc; i++) { W w; if (sscanf(argv[i], "%lf-%lf", &w.a, &w.b) == 2) win.push_back(w); }
    char line[1024]; fgets(line, sizeof line, f);                       // header
    // columns: ms,time,mph,rpm,...,pitch_deg(11th)
    double sRaw = 0, sCor = 0, sxy = 0, sxx = 0; long n = 0; int lastRpm = -1; uint32_t frameMs = 0;
    accelTiltReset();
    while (fgets(line, sizeof line, f)) {
        std::vector<std::string> c; char* p = line; char* q;
        while ((q = strchr(p, ',')) != nullptr) { c.emplace_back(p, q); p = q + 1; } c.emplace_back(p);
        if (c.size() < 11 || c[3].empty() || c[10].empty()) continue;
        uint32_t ms = strtoul(c[0].c_str(), 0, 10); double mph = atof(c[2].c_str()); int rpm = atoi(c[3].c_str()); double pitch = atof(c[10].c_str());
        double k = rpm > 100 ? mph / rpm : 0.006716;                     // dash's own mph per rpm
        if (rpm != lastRpm) { frameMs = ms; lastRpm = rpm; }             // a changed rpm = a new frame (10 Hz rows, 4-5 Hz frames)
        accelTiltTick(ms, (uint16_t)rpm, frameMs, (float)k);
        double t = ms / 1000.0; bool in = win.empty();
        for (auto& w : win) if (t >= w.a && t <= w.b) in = true;
        if (!in) continue;
        double m = accelTiltDeg();
        sRaw += pitch * pitch; sCor += (pitch - m) * (pitch - m); sxy += pitch * m; sxx += m * m; n++;
    }
    if (!n) { printf("no samples\n"); return 1; }
    printf("%ld samples: raw angle rms %.2f deg -> corrected %.2f deg | raw-on-model gain %.2f\n",
           n, sqrt(sRaw / n), sqrt(sCor / n), sxx > 0 ? sxy / sxx : 0.0);
}
