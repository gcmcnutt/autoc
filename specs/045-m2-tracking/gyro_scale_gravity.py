#!/usr/bin/env python3
"""045 T037: gyro scale factor without a jig — smooth rotations between still poses, with gravity as the angle reference.
Between two consecutive still poses the accelerometer gives the rotation angle exactly (the angle between the two mean gravity
vectors, independent of the gyro); the gyro gives it by integrating the body rate over the move. Scale error = gyro / gravity − 1,
reported per move with its dominant axis. Gravity can't see a rotation about the vertical, so yaw needs another reference.

    python3 specs/045-m2-tracking/gyro_scale_gravity.py rolls.csv [--min-angle 45]

Input: imu_msp_log.py CSV (gyroADC integer °/s from MSP_RAW_IMU, host timestamps) or a blackbox_decode CSV with --acc-1g 2048.
Each move is integrated from the end of one still pose to the start of the next, after removing the mean gyro of the two
bracketing still poses (bias). The scale error is the e for which rotating the first gravity vector through the gyro motion × (1 + e)
lands on the second (a yaw component about gravity drops out; the residual miss shows how well a pure scale explains the move). R6b: record; > 0.5 % noted (INAV cannot correct gyro scale).
"""
import argparse
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from cal_verify import load, static_segments  # noqa: E402

trapz = getattr(np, "trapezoid", None) or np.trapz


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--acc-1g", type=float, default=512.0, help="512 for imu_msp_log.py, 2048 for a blackbox CSV")
    ap.add_argument("--min-angle", type=float, default=45.0, help="ignore moves smaller than this many degrees")
    ap.add_argument("--static-gyro", type=float, default=4.0); ap.add_argument("--static-acc", type=float, default=0.015)
    ap.add_argument("--min-pose", type=float, default=3.0)
    a = ap.parse_args()
    d = load(a.csv, acc_1g=a.acc_1g)
    t, gyro, acc = d["t"], d["gyro"], d["acc"]
    segs = static_segments(t, gyro, acc, a.static_gyro, a.static_acc, a.min_pose)
    print(f"{len(segs)} still poses; {len(t)} samples at {1 / np.median(np.diff(t)):.1f} Hz")
    by_axis = {0: [], 1: [], 2: []}
    for (i0, i1), (j0, j1) in zip(segs, segs[1:]):
        g0, g1 = acc[i0:i1].mean(0), acc[j0:j1].mean(0)
        ang = math.degrees(math.atan2(np.linalg.norm(np.cross(g0, g1)), np.dot(g0, g1)))   # robust up to 180°
        if ang < a.min_angle:
            continue
        bias = (gyro[i0:i1].mean(0) * (i1 - i0) + gyro[j0:j1].mean(0) * (j1 - j0)) / ((i1 - i0) + (j1 - j0))
        k0, k1 = i1 - 1, j0 + 1
        w = trapz(gyro[k0:k1] - bias, t[k0:k1], axis=0)        # integrated body rotation, degrees
        mag = np.linalg.norm(w); ax = int(np.argmax(np.abs(w)))
        off = math.sqrt(max(mag ** 2 - w[ax] ** 2, 0.0)) / mag
        # gravity propagation: rotate g0 through the bias-corrected gyro motion scaled by (1 + e); pick the e that lands on g1.
        # A yaw component (about gravity) leaves g unchanged, so off-axis hand motion no longer reads as scale error.
        def land(e):
            g = g0 / np.linalg.norm(g0)
            for k in range(k0, k1 - 1):
                wv = np.radians((gyro[k] + gyro[k + 1]) / 2 - bias) * (1 + e); dt = t[k + 1] - t[k]
                th = np.linalg.norm(wv) * dt
                if th > 0:
                    u = wv / np.linalg.norm(wv)        # body frame: dg/dt = −ω × g ⇒ rotate g by −θ about u
                    g = g * math.cos(th) - np.cross(u, g) * math.sin(th) + u * np.dot(u, g) * (1 - math.cos(th))
            return math.degrees(math.atan2(np.linalg.norm(np.cross(g, g1)), np.dot(g, g1 / np.linalg.norm(g1))))
        es = np.linspace(-0.2, 0.2, 401); miss = np.array([land(e) for e in es]); e_best = es[int(np.argmin(miss))]
        err = float(e_best)
        by_axis[ax].append(err)
        print(f"  move t {t[k0]:7.2f}–{t[k1 - 1]:7.2f} s ({t[k1 - 1] - t[k0]:4.1f} s): gravity {ang:6.2f}°  gyro {mag:6.2f}° "
              f"(axis {'xyz'[ax]} {w[ax]:+7.2f}°, off-axis {off * 100:4.1f} %)  scale error {err * 100:+.2f} % "
              f"(gravity-propagated; residual miss {miss.min():.2f}°; magnitude method {(mag / ang - 1) * 100:+.2f} %)")
    for ax, errs in by_axis.items():
        if errs:
            e = np.array(errs)
            print(f"axis {'xyz'[ax]}: {len(e)} moves, scale error mean {e.mean() * 100:+.2f} %, sd {e.std(ddof=1) * 100 if len(e) > 1 else float('nan'):.2f} %"
                  f"{'  (> 0.5 %: note it)' if abs(e.mean()) > 0.005 else ''}")


if __name__ == "__main__":
    main()
