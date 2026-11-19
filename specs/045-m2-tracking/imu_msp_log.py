#!/usr/bin/env python3
"""045 US4 bench tool: log the flight controller's calibrated IMU and attitude over its USB MSP port, read-only and disarmed, to a
CSV that `cal_verify.py` reads like a blackbox_decode CSV. For calibration checks the blackbox can't do conveniently (it logs only
while armed): the accel pose check (T035), the level-reference attitude (board alignment), static gyro, and the compass checks.

    python3 specs/045-m2-tracking/imu_msp_log.py -o poses.csv [--port /dev/ttyACM0] [--seconds 600] [--print-every 1.0]
    python3 specs/045-m2-tracking/cal_verify.py accel poses.csv --acc-1g 512

Columns: time (us); accSmooth[0..2] = INAV `acc.accADCf` × 512 (calibrated, 512 = 1 g; MSP_RAW_IMU, fc/fc_msp.c); gyroADC[0..2]
(integer °/s, as the blackbox); magADC[0..2]; attitude[0..2] (decidegrees, MSP_ATTITUDE). Prints |f| (g), roll / pitch (°) and
the gyro once a second so poses can be held and checked live. Never writes a setting. Close INAV Configurator first.
"""
import argparse
import math
import struct
import sys
import time

import serial

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from msp_bench_read import find_fc_port, req  # noqa: E402

MSP_RAW_IMU, MSP_ATTITUDE = 102, 108


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--port", default=None)
    ap.add_argument("--seconds", type=float, default=600)
    ap.add_argument("--print-every", type=float, default=1.0)
    args = ap.parse_args()

    s = serial.Serial(args.port or find_fc_port(), 115200, timeout=0.02)
    f = open(args.out, "w")
    f.write("time (us),accSmooth[0],accSmooth[1],accSmooth[2],gyroADC[0],gyroADC[1],gyroADC[2],"
            "magADC[0],magADC[1],magADC[2],attitude[0],attitude[1],attitude[2]\n")
    t0 = time.time(); last = 0.0; n = 0; win = []
    while time.time() - t0 < args.seconds:
        imu = req(s, MSP_RAW_IMU, timeout=0.2); att = req(s, MSP_ATTITUDE, timeout=0.2)
        if not imu or len(imu) < 18 or not att or len(att) < 6:
            continue
        a = struct.unpack("<9h", imu[:18]); r, p, y = struct.unpack("<hhh", att[:6])
        t_us = int((time.time() - t0) * 1e6)
        f.write(f"{t_us},{a[0]},{a[1]},{a[2]},{a[3]},{a[4]},{a[5]},{a[6]},{a[7]},{a[8]},{r},{p},{y}\n"); n += 1
        win.append((math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2) / 512.0, r / 10.0, p / 10.0, max(abs(a[3]), abs(a[4]), abs(a[5]))))
        if time.time() - last >= args.print_every and win:
            m = sum(w[0] for w in win) / len(win)
            print(f"{time.time() - t0:6.1f}s  |f| {m:.4f} g  roll {win[-1][1]:+7.1f}  pitch {win[-1][2]:+6.1f}  "
                  f"heading {y / 10.0:5.1f}  max|gyro| {max(w[3] for w in win):3d} °/s  ({len(win)} samples)", flush=True)
            f.flush(); win = []; last = time.time()
    f.close()
    print(f"wrote {n} samples to {args.out} ({n / max(time.time() - t0, 1e-9):.1f} Hz)")


if __name__ == "__main__":
    main()
