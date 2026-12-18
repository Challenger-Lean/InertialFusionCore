#!/usr/bin/env python3
"""N0.6.3 | Read-only audit for WHU ADIS16465. Python 3.9+, standard library."""
import argparse
import math
import statistics
from pathlib import Path


def scan(root, name, filename, width, col):
    times, speeds, bad = [], [], []
    with (root / filename).open(encoding="utf-8-sig") as data:
        for line_no, line in enumerate(data, 1):
            if not line.strip():
                continue
            try:
                row = list(map(float, line.split()))
                if len(row) != width or not all(map(math.isfinite, row)):
                    raise ValueError
            except ValueError:
                bad.append(line_no)
                continue
            times.append(row[col])
            if name == "REF":
                speeds.append(math.hypot(*row[5:8]))
    print(f"\n[{name}] valid={len(times)} invalid={len(bad)} invalid_lines={bad[:5]}")
    if len(times) < 2:
        raise ValueError(f"{name}: fewer than two valid samples")
    dt = [b-a for a, b in zip(times, times[1:])]
    positive = [d for d in dt if d > 0]
    if not positive:
        raise ValueError(f"{name}: no positive intervals")
    mid = statistics.median(positive)
    duration = times[-1]-times[0]
    print(f"first={times[0]:.9f} last={times[-1]:.9f} duration={duration:.6f} s")
    print(f"positive dt ms (min/median/max) = {min(positive)*1000:.6f} / "
          f"{mid*1000:.6f} / {max(positive)*1000:.6f}")
    if duration > 0 and min(dt) >= 0:
        print(f"span rate={len(dt)/duration:.6f} Hz, median rate={1/mid:.6f} Hz")
    print(f"repeated timestamps={len(times)-len(set(times))} backwards={sum(d<0 for d in dt)}")
    for label, condition in [('nonpositive', lambda d: d<=0),
                             ('short', lambda d: 0<d<0.5*mid),
                             ('long', lambda d: d>1.5*mid)]:
        idx = [i for i,d in enumerate(dt) if condition(d)]
        if idx:
            print(f"{label} intervals={len(idx)} (first 5)")
            for i in idx[:5]:
                print(f"  {times[i]:.9f} -> {times[i+1]:.9f} ({dt[i]:.9f} s)")
    if name == 'GNSS':
        ticks = {round(t) for t in times if abs(t-round(t))<0.001}
        if ticks and all(0<=t<604800 for t in times):
            missing = sorted(set(range(min(ticks), max(ticks)+1))-ticks)
            print(f"1 Hz grid: missing={len(missing)} first 20={missing[:20]} "
                  f"off_grid={sum(abs(t-round(t))>=0.001 for t in times)}")
        else:
            print("Cannot check integer-second grid")
    return times, speeds, mid


def windows(times, speeds, mid, limit):
    # Strict continuous low speed. Do not bridge time gaps or reversals.
    spans = []
    start = None
    for i, (t, v) in enumerate(zip(times, speeds)):
        if start is not None and (v>limit or not 0<t-times[i-1]<=1.5*mid):
            spans.append((times[i-1]-start, start, times[i-1]))
            start = None
        if v<=limit and start is None:
            start = t
    if start is not None:
        spans.append((times[-1]-start, start, times[-1]))
    initial = spans[0][0] if spans and spans[0][1]==times[0] else 0
    print(f"\n[REF low-speed candidates] speed <= {limit:g} m/s, initial={initial:.4f} s")
    print("Longest spans >= 1 s (up to 5), verify with IMU before initialization")
    useful = sorted((s for s in spans if s[0]>=1), reverse=True)
    if not useful:
        print("  none")
    for length, a, b in useful[:5]:
        print(f"  {a:.4f} -> {b:.4f} ({length:.4f} s)")
    return initial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", nargs="?", type=Path,
                        default=Path.home()/"datasets/awesome-gins-datasets")
    parser.add_argument("--speed", type=float, default=0.1, help="reference speed threshold in m/s")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed<0:
        parser.error("speed must be finite and nonnegative")
    root = args.root.expanduser()
    base = "ADIS16465/ADIS16465/"
    try:
        imu, _, _ = scan(root, "IMU", base+"ADIS16465.txt", 7, 0)
        gps, _, _ = scan(root, "GNSS", "GNSS RTK/GNSS_RTK.pos", 7, 0)
        ref, speed, mid = scan(root, "REF", base+"truth.nav", 11, 1)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    streams = (imu, gps, ref)
    lo, hi = max(map(min, streams)), min(map(max, streams))
    print(f"\nCommon time bounds: {lo:.9f} to {hi:.9f} s" if hi>=lo else "No overlap")
    print(f"REF[0] - IMU[0] = {(ref[0]-imu[0])*1000:.6f} ms")
    windows(ref, speed, mid, args.speed)


if __name__ == "__main__":
    main()
