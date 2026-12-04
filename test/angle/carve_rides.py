#!/usr/bin/env python3
"""Recover SPOTTER ride-log rows from a raw SD-card image when the FAT is damaged.

Scans the image for lines that look like ride CSV rows with a given column count
(27 = firmware with pitch_gyro, 26 = with pitch_corr,acc_g; 24 = older firmware), de-duplicates them by
their millisecond timestamp, and splits them into rides wherever the time jumps
by more than --gap seconds (or goes backwards, i.e. a new boot).

  python3 -I carve_rides.py ~/Desktop/sd_raw.img OUTDIR [--cols 26] [--gap 20]

Rows cut in half at a cluster boundary are dropped (their field count is wrong),
so a recovered ride can have a few 100 ms holes.
"""
import argparse, os, re

HDR = {
    24: "ms,time,mph,rpm,volts,phase_a,line_a,watts,ctrl_f,motor_f,pitch_deg,gov_on,gov_cut,throttle_v,dac_v,mode,trip_mi,trip_wh,gov_mode,hold_deg,holding,rate_dps,brake,relay",
}
HDR[26] = HDR[24] + ",pitch_corr,acc_g"
HDR[27] = HDR[26] + ",pitch_gyro"
HDR[28] = HDR[27] + ",rate_src"
ROW = re.compile(rb"^\d{3,9},(\d\d:\d\d:\d\d)?,[-0-9.,A-Z]*$")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image"); ap.add_argument("outdir")
    ap.add_argument("--cols", type=int, default=26); ap.add_argument("--gap", type=float, default=20.0)
    a = ap.parse_args()
    rows = {}
    with open(a.image, "rb") as f:
        tail = b""
        while True:
            buf = f.read(8 << 20)
            if not buf: break
            buf = tail + buf
            lines = buf.split(b"\n"); tail = lines.pop()
            for ln in lines:
                ln = ln.rstrip(b"\r")
                if len(ln) < 40 or ln.count(b",") != a.cols - 1 or not ROW.match(ln): continue
                try: ms = int(ln.split(b",", 1)[0])
                except ValueError: continue
                rows.setdefault(ms, ln)
    if not rows:
        print("no matching rows found"); return
    os.makedirs(a.outdir, exist_ok=True)
    ms_sorted = sorted(rows)
    groups, cur = [], [ms_sorted[0]]
    for m in ms_sorted[1:]:
        if m - cur[-1] > a.gap * 1000: groups.append(cur); cur = [m]
        else: cur.append(m)
    groups.append(cur)
    for i, g in enumerate(groups, 1):
        p = os.path.join(a.outdir, "carved_%02d_%ds-%ds.csv" % (i, g[0] // 1000, g[-1] // 1000))
        with open(p, "w") as o:
            o.write(HDR.get(a.cols, "") + "\n")
            for m in g: o.write(rows[m].decode("ascii", "replace") + "\n")
        holes = sum(1 for x, y in zip(g, g[1:]) if y - x > 150)
        print("%s: %d rows, %.0f s, %d gaps > 0.15 s" % (p, len(g), (g[-1] - g[0]) / 1000, holes))

if __name__ == "__main__":
    main()
