#!/usr/bin/env python3
"""045 US4 (T035 + board alignment): fit INAV's per-axis accelerometer zero / gain and the board roll / pitch from body-frame static
poses logged over MSP (imu_msp_log.py). For when INAV's own 6-point calibration can't be used: its positions are in the IMU frame,
not the craft frame, and on this mount (IMU flipped + ~174° board roll) following the craft pictures fails. Read-only: prints a
proposed change set and its predicted effect; apply it separately with inav_cli_apply.py, then re-check with imu_msp_log.py.

    python3 specs/045-m2-tracking/acc_cal_fit.py --poses poses.csv --level level.csv --from-dump art1_cli_dumpall.txt

⚠️ Take the settings in force from a CLI capture (`--from-dump`, inav_cli_capture.py ... "dump all"), not from memory: on
2026-11-18 a hand-typed board yaw of 0 (article 1 has `align_board_yaw = 900`) swapped x / y in the fit and sent two wrong
board solves to the FC. --zero / --gain / --board remain for a capture-less run and must then include the yaw.

Model (INAV 8.0, sensors/acceleration.c accUpdate + sensors/boardalignment.c): raw counts (acc_1G = 2048, MPU6000) →
s = (raw − zero) · gain / 4096 (sensor frame) → IMU alignment (MATEKF722MINI: CW180_DEG_FLIP ⇒ x, −y, −z) → board rotation
b = Mᵀ a with M = rotationMatrixFromAngles(roll, pitch, yaw) (common/maths.c; rotationMatrixRotateVector computes Mᵀ a) → body
counts / 2048 = accADCf (g); MSP_RAW_IMU sends accADCf × 512. Each pose's body mean is mapped back to raw counts through the
settings in force when it was logged, then zero (and optionally gain) are re-fitted so |f| = 1 g in every pose. The fit is
axis-aligned in the sensor frame, as INAV's correction is (no cross-axis term): a small residual also confirms the frame chain.
The board roll / pitch are then solved so the level reference reads f ∥ +z (yaw kept).
"""
import argparse
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from cal_verify import load, static_segments  # noqa: E402

ACC_1G = 2048.0
IMU_ALIGN = {  # sensors/boardalignment.c applySensorAlignment, as a matrix D with a = D s
    "CW0_DEG": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "CW90_DEG": [[0, 1, 0], [-1, 0, 0], [0, 0, 1]],
    "CW180_DEG": [[-1, 0, 0], [0, -1, 0], [0, 0, 1]], "CW270_DEG": [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
    "CW0_DEG_FLIP": [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], "CW90_DEG_FLIP": [[0, 1, 0], [1, 0, 0], [0, 0, -1]],
    "CW180_DEG_FLIP": [[1, 0, 0], [0, -1, 0], [0, 0, -1]], "CW270_DEG_FLIP": [[0, -1, 0], [-1, 0, 0], [0, 0, -1]],
}


def board_matrix(roll_dd, pitch_dd, yaw_dd):
    """INAV rotationMatrixFromAngles (exact trig); returns m with m[i][j] as in the C code."""
    x, y, z = (math.radians(v / 10.0) for v in (roll_dd, pitch_dd, yaw_dd))
    cx, sx, cy, sy, cz, sz = math.cos(x), math.sin(x), math.cos(y), math.sin(y), math.cos(z), math.sin(z)
    return np.array([[cz * cy, -cy * sz, sy],
                     [sz * cx + sx * cz * sy, cz * cx - sx * sz * sy, -sx * cy],
                     [sx * sz - cz * cx * sy, sx * cz + sz * cx * sy, cy * cx]])


def body_to_raw(b_g, zero, gain, D, M):
    a = M @ (b_g * ACC_1G)            # b = Mᵀ a  ⇒  a = M b (M orthonormal)
    s = D.T @ a                        # a = D s   ⇒  s = Dᵀ a
    return s * 4096.0 / gain + zero


def raw_to_body(raw, zero, gain, D, M):
    s = (raw - zero) * gain / 4096.0
    return M.T @ (D @ s) / ACC_1G


def fit(raws, zero0, gain0, fit_gain, iters=50):
    """Gauss-Newton on r_i = |(raw_i − z) · g/4096| / 2048 − 1 over z (and g)."""
    p = np.concatenate([zero0, gain0]).astype(float)
    free = list(range(6)) if fit_gain else [0, 1, 2]
    for _ in range(iters):
        z, g = p[:3], p[3:]
        u = (raws - z) * g / 4096.0 / ACC_1G          # per-pose sensor-frame f, in g
        n = np.linalg.norm(u, axis=1); r = n - 1.0
        J = np.zeros((len(raws), 6))
        J[:, :3] = -(u / n[:, None]) * g / 4096.0 / ACC_1G
        J[:, 3:] = (u / n[:, None]) * (raws - z) / 4096.0 / ACC_1G
        step, *_ = np.linalg.lstsq(J[:, free], -r, rcond=None)
        p[free] += step
        if np.max(np.abs(step)) < 1e-6:
            break
    return p[:3], p[3:]


def level_angles(b):
    """INAV-style roll / pitch of a level-reference specific-force vector (f ∥ +z when level)."""
    return math.degrees(math.atan2(b[1], b[2])), math.degrees(math.atan2(-b[0], math.hypot(b[1], b[2])))


def solve_board(a_level, roll0, pitch0, yaw):
    """Board roll / pitch (decidegrees, float) so Mᵀ a_level ∥ +z; Newton on the two tilt components."""
    rp = np.array([roll0, pitch0], float)
    for _ in range(50):
        def tilt(v):
            b = board_matrix(v[0], v[1], yaw).T @ a_level; b = b / np.linalg.norm(b); return b[:2]
        f0 = tilt(rp); J = np.zeros((2, 2))
        for k in range(2):
            d = np.zeros(2); d[k] = 0.01; J[:, k] = (tilt(rp + d) - f0) / 0.01
        step = np.linalg.solve(J, -f0); rp += step
        if np.max(np.abs(step)) < 1e-6:
            break
    return rp


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--poses", required=True, help="imu_msp_log.py CSV through >= 9 still poses (faces + diagonals)")
    ap.add_argument("--level", required=True, help="imu_msp_log.py CSV on the level reference (wing bottom level)")
    ap.add_argument("--from-dump", help="CLI capture (dump all / diff all) holding the acczero / accgain / align_board settings in force")
    ap.add_argument("--zero", help="acczero_x,y,z in force when both CSVs were logged (instead of --from-dump)")
    ap.add_argument("--gain", help="accgain_x,y,z in force")
    ap.add_argument("--board", help="align_board_roll,pitch,yaw (decidegrees) in force — all three")
    ap.add_argument("--imu-align", default="CW180_DEG_FLIP", choices=sorted(IMU_ALIGN))
    ap.add_argument("--static-gyro", type=float, default=4.0); ap.add_argument("--static-acc", type=float, default=0.015)
    ap.add_argument("--min-pose", type=float, default=4.0)
    a = ap.parse_args()
    if a.from_dump:
        kv = {}
        for line in open(a.from_dump, errors="replace"):
            parts = line.strip().split()
            if len(parts) == 4 and parts[0] == "set" and parts[2] == "=":
                kv[parts[1]] = parts[3]
        try:
            a.zero = ",".join(kv[f"acczero_{x}"] for x in "xyz"); a.gain = ",".join(kv[f"accgain_{x}"] for x in "xyz")
            a.board = ",".join(kv[f"align_board_{n}"] for n in ("roll", "pitch", "yaw"))
        except KeyError as e:
            sys.exit(f"acc_cal_fit: {a.from_dump} lacks {e} (use a 'dump all' capture)")
    if not (a.zero and a.gain and a.board) or len(a.board.split(",")) != 3:
        sys.exit("acc_cal_fit: give --from-dump, or all of --zero, --gain and --board roll,pitch,yaw")
    zero0 = np.array([float(v) for v in a.zero.split(",")]); gain0 = np.array([float(v) for v in a.gain.split(",")])
    brd = [float(v) for v in a.board.split(",")]
    D = np.array(IMU_ALIGN[a.imu_align], float); M0 = board_matrix(*brd)

    d = load(a.poses, acc_1g=512.0)
    segs = static_segments(d["t"], d["gyro"], d["acc"], a.static_gyro, a.static_acc, a.min_pose)
    if len(segs) < 9:
        sys.exit(f"acc_cal_fit: {len(segs)} still poses found, need >= 9")
    bodies = np.array([d["acc"][i0:i1].mean(0) for i0, i1 in segs])
    raws = np.array([body_to_raw(b, zero0, gain0, D, M0) for b in bodies])
    lv = load(a.level, acc_1g=512.0)
    b_level0 = lv["acc"].mean(0)
    raw_level = body_to_raw(b_level0, zero0, gain0, D, M0)

    print(f"{len(segs)} still poses; level reference {len(lv['t'])} samples")
    print(f"current: zero {zero0.astype(int).tolist()}  gain {gain0.astype(int).tolist()}  board {[int(v) for v in brd]}")
    n0 = np.linalg.norm(bodies, axis=1)
    print(f"  |f| per pose now: min {n0.min():.4f}  max {n0.max():.4f}  worst |1−|f|| {np.abs(n0 - 1).max():.4f} g; "
          f"level |f| {np.linalg.norm(b_level0):.4f} g, roll {level_angles(b_level0)[0]:+.2f}°, pitch {level_angles(b_level0)[1]:+.2f}°")

    results = {}
    for name, fg in (("zero only", False), ("zero + gain", True)):
        z, g = fit(raws, zero0, gain0, fg)
        zi, gi = np.rint(z), np.rint(g)                     # INAV stores integers
        after = np.array([np.linalg.norm((r - zi) * gi / 4096.0 / ACC_1G) for r in raws])
        print(f"\nfit [{name}]: zero {z.round(1).tolist()} → {zi.astype(int).tolist()}   gain {g.round(1).tolist()} → {gi.astype(int).tolist()}")
        print(f"  predicted |f| per pose: min {after.min():.4f}  max {after.max():.4f}  worst |1−|f|| {np.abs(after - 1).max():.4f} g  "
              f"rms {np.sqrt(np.mean((after - 1) ** 2)):.4f} g")
        results[name] = (zi, gi, after)

    zi, gi, after = results["zero + gain"]
    if np.abs(results["zero only"][2] - 1).max() <= np.abs(after - 1).max() + 0.0005:
        zi, gi, after = results["zero only"]; pick = "zero only"
    else:
        pick = "zero + gain"
    print(f"\nproposed calibration: [{pick}] (gain changes only if they buy > 0.5 mg)")
    s_level = (raw_level - zi) * gi / 4096.0
    a_level = D @ s_level
    b_cur = M0.T @ a_level / ACC_1G
    print(f"  level reference with the new calibration, current board: roll {level_angles(b_cur)[0]:+.2f}°, "
          f"pitch {level_angles(b_cur)[1]:+.2f}°, |f| {np.linalg.norm(b_cur):.4f} g")
    rp = solve_board(a_level, brd[0], brd[1], brd[2])
    rpi = np.rint(rp)
    b_new = board_matrix(rpi[0], rpi[1], brd[2]).T @ a_level / ACC_1G
    print(f"  board solve: roll {rp[0]:.2f} → {int(rpi[0])}, pitch {rp[1]:.2f} → {int(rpi[1])} (decidegrees; yaw {int(brd[2])} kept)")
    print(f"  predicted level attitude with both: roll {level_angles(b_new)[0]:+.2f}°, pitch {level_angles(b_new)[1]:+.2f}°")
    changes = [f"acczero_{ax}={int(v)}" for ax, v, v0 in zip("xyz", zi, zero0) if int(v) != int(v0)]
    changes += [f"accgain_{ax}={int(v)}" for ax, v, v0 in zip("xyz", gi, gain0) if int(v) != int(v0)]
    changes += [f"align_board_{n}={int(v)}" for n, v, v0 in zip(("roll", "pitch"), rpi, brd[:2]) if int(v) != int(v0)]
    print("\nchange set (apply with inav_cli_apply.py, operator approval):\n  " + " ".join(changes))


if __name__ == "__main__":
    main()
