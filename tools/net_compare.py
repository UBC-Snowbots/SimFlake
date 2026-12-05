#!/usr/bin/env python3
"""Compare what a multiplayer client showed with what the host simulated (see claude/multiplayer.md, "Testing").

host.csv:   written by the host with --net-test-log   (host_time, rover_x/y/z, rover_yaw, astro_x/y/z)
client.csv: written by the client with --net-test dir (render_host_time = the host time it was showing, same columns)

For every client frame the host's pose at that host time is interpolated from the host log; the difference is the
error of the sync itself (quantisation, interpolation, mapping), separate from the deliberate ~100 ms display delay.
"""
import bisect
import csv
import math
import sys


def load(path):
    with open(path) as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def interp(rows, times, t, key):
    i = bisect.bisect_left(times, t)
    if i <= 0 or i >= len(rows):
        return None
    a, b = rows[i - 1], rows[i]
    u = (t - a["host_time"]) / (b["host_time"] - a["host_time"])
    if key == "rover_yaw":                       # shortest way round
        d = (b[key] - a[key] + 180) % 360 - 180
        return a[key] + u * d
    return a[key] + u * (b[key] - a[key])


def stats(errs):
    errs = sorted(errs)
    if not errs:
        return "n/a"
    p = lambda q: errs[min(len(errs) - 1, int(q * len(errs)))]
    return f"mean {sum(errs) / len(errs):.4f}  p95 {p(0.95):.4f}  max {errs[-1]:.4f}  (n={len(errs)})"


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    host, client = load(sys.argv[1]), load(sys.argv[2])
    host.sort(key=lambda r: r["host_time"])
    times = [r["host_time"] for r in host]
    rover, yaw, astro = [], [], []
    for c in client:
        t = c["render_host_time"]
        hx = [interp(host, times, t, k) for k in ("rover_x", "rover_y", "rover_z")]
        if None in hx:
            continue
        rover.append(math.dist(hx, (c["rover_x"], c["rover_y"], c["rover_z"])))
        hy = interp(host, times, t, "rover_yaw")
        yaw.append(abs((c["rover_yaw"] - hy + 180) % 360 - 180))
        ha = [interp(host, times, t, k) for k in ("astro_x", "astro_y", "astro_z")]
        if math.isfinite(c["astro_x"]) and all(v is not None and math.isfinite(v) for v in ha):
            astro.append(math.dist(ha, (c["astro_x"], c["astro_y"], c["astro_z"])))
    print(f"host rows {len(host)}, client frames {len(client)}, compared {len(rover)}")
    print(f"rover position error (m):   {stats(rover)}")
    print(f"rover heading error (deg):  {stats(yaw)}")
    print(f"astronaut position error (m): {stats(astro)}")
    span = host[-1]["host_time"] - host[0]["host_time"] if len(host) > 1 else 0
    if span > 0:
        dist = sum(math.dist((a["rover_x"], a["rover_z"]), (b["rover_x"], b["rover_z"])) for a, b in zip(host, host[1:]))
        print(f"host rover drove {dist:.1f} m in {span:.1f} s")


if __name__ == "__main__":
    main()
