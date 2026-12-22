#!/usr/bin/env python3
"""048 T041 — NTP<->INAV/GPS Alignment & 3-DOF Fixed-Tripod Pointing Solver (FR-015).

Ingests standard INAV blackbox CSV (common to both HB1 fixed-wing and Holybro quad) OR
optional Xiao v9 binary flight logs (`flight_log_*.bin`), aligns aircraft GPS UTC time against
`<clip>.meta.json` NTP wall-clock UTC, solves exact 3-DOF camera orientation (`cam_quat_ned`)
and fine sub-second clock offset (`clock_offset_ms`) from high-SNR close passes via Kabsch SVD
over unit bearing vectors (using `lens_cal_v1.json` radial LUT), updates `<clip>.meta.json`,
and emits per-frame truth CSV for `score_field.py`.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = Path(__file__).resolve().parents[3]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import read_versioned_json, write_versioned_csv, write_versioned_json
from sim_lab.bcnr_io import parse_json_track_lines
from sim_lab.inject_flight import TRUTH_COLUMNS
from sim_lab.trajectories import DEG_PER_PX, WINGTIP_Y_M, project_point_equidistant, quat_to_R

EARTH_R_M = 6_378_137.0


def lla_to_ned(lat_deg: float, lon_deg: float, alt_m: float, ref_lat: float, ref_lon: float, ref_alt: float) -> np.ndarray:
    dlat = math.radians(lat_deg - ref_lat)
    dlon = math.radians(lon_deg - ref_lon)
    n = dlat * EARTH_R_M
    e = dlon * EARTH_R_M * math.cos(math.radians(ref_lat))
    d = -(alt_m - ref_alt)
    return np.array([n, e, d], dtype=np.float64)


def m2_px_to_cam_unit(x_m2: float, y_m2: float, lens_cal: dict | None = None) -> np.ndarray:
    """Convert M2 center-origin pixel (x_m2, y_m2) to camera-frame unit ray (+x fwd, +y right, +z down)."""
    r_px = math.hypot(x_m2, y_m2)
    if lens_cal is not None:
        lut = lens_cal["radial_lut_theta_deg"]
        r_max = float(lens_cal["radial_lut_r_max_px"])
        r_grid = np.linspace(0.0, r_max, len(lut))
        theta = math.radians(float(np.interp(r_px, r_grid, lut)))
    else:
        theta = math.radians(r_px * DEG_PER_PX)
    if r_px < 1e-9:
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    ux = math.cos(theta)
    st = math.sin(theta)
    uy = st * (x_m2 / r_px)
    uz = st * (y_m2 / r_px)
    return np.array([ux, uy, uz], dtype=np.float64)


def R_to_quat_wxyz(R: np.ndarray) -> list[float]:
    """Convert 3x3 proper rotation matrix to unit Hamilton quaternion [w, x, y, z]."""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    q /= float(np.linalg.norm(q))
    if q[0] < 0:
        q = -q
    return [round(float(v), 6) for v in q]


def solve_kabsch_3dof(cam_rays: np.ndarray, world_rays: np.ndarray) -> tuple[np.ndarray, float]:
    """Solve R_cam_to_ned minimizing ||R_cam_to_ned @ u_cam - u_world||^2.

    Returns (R_cam_to_ned, rms_deg).
    """
    H = cam_rays.T @ world_rays
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    pred = (R @ cam_rays.T).T
    dots = np.clip(np.sum(pred * world_rays, axis=1), -1.0, 1.0)
    errs_deg = np.degrees(np.arccos(dots))
    rms = float(math.sqrt(float(np.mean(errs_deg ** 2))))
    return R, rms


def solve_alignment_and_clock(
    track_t_utc_ms: np.ndarray,
    track_cam_rays: np.ndarray,
    flight_t_utc_ms: np.ndarray,
    flight_pos_ned: np.ndarray,
    *,
    offset_range_ms: float = 500.0,
    offset_step_ms: float = 10.0,
) -> tuple[np.ndarray, float, float]:
    """Grid-search fine clock offset (ms) + exact Kabsch 3-DOF orientation fit.

    Returns (R_cam_to_ned, best_clock_offset_ms, best_rms_deg).
    """
    best_rms = 1e9
    best_R = np.eye(3, dtype=np.float64)
    best_off = 0.0

    # Coarse sweep then 1 ms fine sweep around best
    for step, span_center, half_span in [(offset_step_ms, 0.0, offset_range_ms), (1.0, None, 15.0)]:
        center = best_off if span_center is None else span_center
        offs = np.arange(center - half_span, center + half_span + 0.5 * step, step)
        for off in offs:
            tq = track_t_utc_ms + off
            valid = (tq >= flight_t_utc_ms[0]) & (tq <= flight_t_utc_ms[-1])
            if int(valid.sum()) < 6:
                continue
            p_n = np.interp(tq[valid], flight_t_utc_ms, flight_pos_ned[:, 0])
            p_e = np.interp(tq[valid], flight_t_utc_ms, flight_pos_ned[:, 1])
            p_d = np.interp(tq[valid], flight_t_utc_ms, flight_pos_ned[:, 2])
            vecs = np.column_stack([p_n, p_e, p_d])
            norms = np.linalg.norm(vecs, axis=1, keepdims=True)
            norms = np.where(norms < 1e-6, 1.0, norms)
            w_rays = vecs / norms
            R, rms = solve_kabsch_3dof(track_cam_rays[valid], w_rays)
            if rms < best_rms:
                best_rms = rms
                best_R = R
                best_off = float(off)
    return best_R, best_off, best_rms


def load_inav_blackbox_csv(
    csv_path: str | Path, ref_lat: float, ref_lon: float, ref_alt: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load standard INAV blackbox CSV (common to HB1 & Holybro quad).

    Returns (t_utc_ms, pos_ned_m, quat_wxyz).
    """
    t_list, pos_list, quat_list = [], [], []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            # Support both direct utc_ms/pos_n/e/d columns and standard INAV blackbox_decode names
            if "t_utc_ms" in row and "pos_n" in row:
                t_ms = float(row["t_utc_ms"])
                pos = np.array([float(row["pos_n"]), float(row["pos_e"]), float(row["pos_d"])])
            elif "GPS_coord[0]" in row and "GPS_coord[1]" in row:
                t_ms = float(row.get("time (us)", "0")) * 1e-3
                lat = float(row["GPS_coord[0]"])
                lon = float(row["GPS_coord[1]"])
                alt = float(row.get("GPS_altitude", row.get("navPos[2]", "0")))
                pos = lla_to_ned(lat, lon, alt, ref_lat, ref_lon, ref_alt)
            else:
                continue
            if "quat_w" in row:
                q = np.array([float(row["quat_w"]), float(row["quat_x"]), float(row["quat_y"]), float(row["quat_z"])])
            else:
                q = np.array([1.0, 0.0, 0.0, 0.0])
            t_list.append(t_ms)
            pos_list.append(pos)
            quat_list.append(q)
    if not t_list:
        raise ValueError(f"No usable GPS/NED rows found in {csv_path}")
    return (
        np.array(t_list, dtype=np.float64),
        np.array(pos_list, dtype=np.float64),
        np.array(quat_list, dtype=np.float64),
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="048 T041 NTP<->INAV/GPS tripod 3-DOF alignment solver")
    ap.add_argument("--meta", required=True, help="<clip>.meta.json sidecar")
    ap.add_argument("--track-json", required=True, help="JSONL track output from beacon_trackd")
    ap.add_argument("--flight-log", required=True, help="INAV blackbox CSV (or Xiao v9 .bin)")
    ap.add_argument("--lens-cal", default=None, help="Optional lens_cal_v1.json radial LUT")
    ap.add_argument("--out-truth", required=True, help="Output per-tick truth CSV")
    args = ap.parse_args()

    meta = read_versioned_json(args.meta, expected_version=1)
    lens_cal = read_versioned_json(args.lens_cal, expected_version=1) if args.lens_cal else None
    tp = meta["tripod"]

    flight_p = Path(args.flight_log)
    if flight_p.suffix == ".bin":
        decoder = REPO_ROOT / "src/analytics/flightlog_decode.py"
        with tempfile.TemporaryDirectory() as td:
            dec_csv = Path(td) / "v9.csv"
            subprocess.check_call(["python3", str(decoder), str(flight_p), "-o", str(dec_csv)])
            ft, fpos, fquat = load_inav_blackbox_csv(dec_csv, tp["lat_deg"], tp["lon_deg"], tp["alt_m"])
    else:
        ft, fpos, fquat = load_inav_blackbox_csv(flight_p, tp["lat_deg"], tp["lon_deg"], tp["alt_m"])

    recs = parse_json_track_lines(Path(args.track_json).read_text(encoding="utf-8"))
    t0_sensor = int(meta["start_sensor_t_us"])
    t0_utc = float(meta["start_wall_utc_ms"])

    fit_t, fit_rays = [], []
    for rec in recs:
        t_utc = t0_utc + (int(rec["t_us"]) - t0_sensor) * 1e-3
        for tr in rec.get("tracks", []):
            if float(tr.get("q", 0.0)) >= 0.75:
                fit_t.append(t_utc)
                fit_rays.append(m2_px_to_cam_unit(float(tr["x"]), float(tr["y"]), lens_cal))
    if len(fit_t) < 6:
        raise RuntimeError(f"Need >= 6 high-SNR track samples for 3-DOF fit, got {len(fit_t)}")

    R_cam, clk_off_ms, rms_deg = solve_alignment_and_clock(
        np.array(fit_t, dtype=np.float64),
        np.array(fit_rays, dtype=np.float64),
        ft,
        fpos,
    )

    meta["offline_fit"] = {
        "flight_log": flight_p.name,
        "clock_offset_ms": round(clk_off_ms, 2),
        "cam_quat_ned": R_to_quat_wxyz(R_cam),
        "fit_rms_deg": round(rms_deg, 3),
        "n_fit_samples": len(fit_t),
    }
    write_versioned_json(args.meta, meta, format_version=1)

    # Project full aligned flight truth onto camera ticks
    truth_rows = []
    cam_pos = np.zeros(3, dtype=np.float64)
    prev_xy: dict[int, tuple[float, float] | None] = {0: None, 1: None}
    for k, rec in enumerate(recs):
        t_us = int(rec["t_us"])
        tq = t0_utc + (t_us - t0_sensor) * 1e-3 + clk_off_ms
        if tq < ft[0] or tq > ft[-1]:
            continue
        p = np.array([
            float(np.interp(tq, ft, fpos[:, 0])),
            float(np.interp(tq, ft, fpos[:, 1])),
            float(np.interp(tq, ft, fpos[:, 2])),
        ])
        q = np.array([float(np.interp(tq, ft, fquat[:, c])) for c in range(4)])
        Rt = quat_to_R(q)
        proj = {}
        for cid in (0, 1):
            y_off = -WINGTIP_Y_M if cid == 0 else +WINGTIP_Y_M
            bw = p + Rt @ np.array([0.0, y_off, 0.0])
            proj[cid] = project_point_equidistant(bw, cam_pos, R_cam)
        sep_px = (
            math.hypot(proj[1][1] - proj[0][1], proj[1][2] - proj[0][2])
            if proj[0][0] and proj[1][0]
            else 999.0
        )
        for cid in (0, 1):
            vis, xm2, ym2, rng = proj[cid]
            vx_dps = vy_dps = 0.0
            if vis and prev_xy[cid] is not None:
                vx_dps = (xm2 - prev_xy[cid][0]) * DEG_PER_PX / 0.05
                vy_dps = (ym2 - prev_xy[cid][1]) * DEG_PER_PX / 0.05
            prev_xy[cid] = (xm2, ym2) if vis else None
            truth_rows.append(
                {
                    "frame_idx": k,
                    "t_us": t_us,
                    "code_id": cid,
                    "visible": 1 if vis else 0,
                    "x_m2": f"{xm2:.3f}",
                    "y_m2": f"{ym2:.3f}",
                    "vx_dps": f"{vx_dps:.2f}",
                    "vy_dps": f"{vy_dps:.2f}",
                    "range_m": f"{rng:.2f}",
                    "sep_px": f"{sep_px:.2f}",
                    "flux_adu": "0.00",
                    "in_cdma_overlap": 1 if sep_px < 2.0 else 0,
                    "ego_wx_dps": "0.00",
                    "ego_wy_dps": "0.00",
                    "ego_wz_dps": "0.00",
                }
            )
    write_versioned_csv(args.out_truth, TRUTH_COLUMNS, truth_rows, format_version=1)
    print(f"tripod_align: fit_rms={rms_deg:.2f} deg, clock_offset={clk_off_ms:.1f} ms -> {args.out_truth}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
