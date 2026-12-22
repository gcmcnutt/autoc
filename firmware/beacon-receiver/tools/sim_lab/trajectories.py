"""Trajectory loaders & camera projection for US1 Flight-Track Injection (048 T011).

Supports:
  - M1 and M2 .dmp.zst via `./build/dmp-dump <path> --csv-only`
  - Real recorded v9 flight logs (`flight_log_*.bin`) via `src/analytics/flightlog_decode.py`

Projects dual wingtip beacons (Code A at body Y = -0.386 m, Code B at +0.386 m) onto the
320x200 equidistant f-theta grid (0.548 deg/px, 73.5 deg circular cone, center-origin M2 px),
matching `src/eval/camera_projection.cc` for both FIXED_TRIPOD and CHASE_MOUNTED cameras.
"""

from __future__ import annotations

import csv
import math
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]

# Optics constants matching Layout v7 / autoc-tracker.ini / 048 320x200 standard
IMG_W = 320
IMG_H = 200
DEG_PER_PX = 0.548
RAD_PER_PX = math.radians(DEG_PER_PX)
MAX_HALF_ANGLE_DEG = 73.5
MAX_HALF_ANGLE_RAD = math.radians(MAX_HALF_ANGLE_DEG)
WINGTIP_Y_M = 0.386  # Code A = -0.386 m (port), Code B = +0.386 m (starboard)

_DMP_CACHE: dict[tuple[str, int], list[dict[str, str]]] = {}
_FLIGHT_CACHE: dict[tuple[str, int], list[dict[str, str]]] = {}


@dataclass(frozen=True)
class TrackState20Hz:
    """20 Hz trajectory state series in NED meters and Hamilton body->NED quaternions."""
    t_s: np.ndarray            # (N,) seconds from span start
    target_pos: np.ndarray     # (N, 3) NED m
    target_quat: np.ndarray    # (N, 4) w,x,y,z unit Hamilton
    chase_pos: np.ndarray | None     # (N, 3) NED m (CHASE_MOUNTED only)
    chase_quat: np.ndarray | None    # (N, 4) w,x,y,z (CHASE_MOUNTED only)
    chase_gyro_dps: np.ndarray | None  # (N, 3) body p,q,r deg/s


def quat_to_R(q: np.ndarray) -> np.ndarray:
    """Hamilton unit quaternion [w, x, y, z] -> 3x3 body-to-NED rotation matrix."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def look_at_camera_R(cam_pos: np.ndarray, look_pos: np.ndarray) -> np.ndarray:
    """Build camera-to-NED rotation R_cam (+x forward optical axis, +y right, +z down)."""
    fwd = np.asarray(look_pos, dtype=np.float64) - np.asarray(cam_pos, dtype=np.float64)
    fn = float(np.linalg.norm(fwd))
    if fn < 1e-9:
        fwd = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        fwd = fwd / fn
    world_down = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    # If pointing nearly straight up/down, anchor right to East (+Y)
    if abs(float(np.dot(fwd, world_down))) > 0.995:
        right = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    else:
        right = np.cross(world_down, fwd)
        right = right / float(np.linalg.norm(right))
    down = np.cross(fwd, right)
    down = down / float(np.linalg.norm(down))
    return np.column_stack([fwd, right, down])


def emission_cube_gain(to_cam_target_body: np.ndarray) -> float:
    """5-face cube emitter flat-top + cosine shoulder pattern (matches camera_projection.cc)."""
    n = float(np.linalg.norm(to_cam_target_body))
    if n < 1e-9:
        return 1.0
    u = to_cam_target_body / n
    # Five outward faces: +x, -x, +y, -y, -z (and +z bottom mounted on wingtip, partial visibility)
    faces = (
        (1.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, -1.0),
        (0.0, 0.0, 1.0),
    )
    best = 0.0
    for fx, fy, fz in faces:
        c = u[0] * fx + u[1] * fy + u[2] * fz
        # Flat-top to 45 deg, smooth shoulder out to 105 deg
        if c >= 0.7071:
            g = 1.0
        elif c > -0.2588:
            g = (c + 0.2588) / (0.7071 + 0.2588)
        else:
            g = 0.0
        if g > best:
            best = g
    return max(0.0, min(1.0, best))


def load_dmp_trajectory(
    dmp_path: str | Path,
    scenario_index: int,
    *,
    camera_mode: Literal["FIXED_TRIPOD", "CHASE_MOUNTED"] = "FIXED_TRIPOD",
) -> TrackState20Hz:
    """Load scenario rows from a local M1 or M2 .dmp.zst via ./build/dmp-dump."""
    p = str(Path(dmp_path).resolve())
    key = (p, int(scenario_index))
    if key not in _DMP_CACHE:
        dmp_dump = REPO_ROOT / "build/dmp-dump"
        if not dmp_dump.exists():
            raise FileNotFoundError(f"dmp-dump binary not found at {dmp_dump}")
        raw = subprocess.check_output(
            [str(dmp_dump), p, "--csv-only"], text=True, stderr=subprocess.DEVNULL
        )
        lines = [ln for ln in raw.splitlines() if ln and not ln.startswith("S3 Configuration:")]
        # Parse all scenarios once into cache
        reader = csv.reader(lines)
        header = next(reader)
        # Note: dmp-dump repeats qw,qx,qy,qz later in the row; take FIRST occurrence of each name
        col_idx: dict[str, int] = {}
        for idx, name in enumerate(header):
            if name not in col_idx:
                col_idx[name] = idx
        by_sc: dict[int, list[dict[str, str]]] = {}
        for row in reader:
            if len(row) < 12:
                continue
            sc_i = int(row[col_idx["scenario"]])
            rec = {k: row[i] for k, i in col_idx.items() if i < len(row)}
            by_sc.setdefault(sc_i, []).append(rec)
        for sc_i, sc_rows in by_sc.items():
            _DMP_CACHE[(p, sc_i)] = sc_rows
    if key not in _DMP_CACHE:
        raise KeyError(f"Scenario {scenario_index} not found in {dmp_path}")
    rows = _DMP_CACHE[key]
    n = len(rows)
    t_s = np.arange(n, dtype=np.float64) * 0.05
    craft_pos = np.array(
        [[float(r["px"]), float(r["py"]), float(r["pz"])] for r in rows], dtype=np.float64
    )
    craft_quat = np.array(
        [[float(r["qw"]), float(r["qx"]), float(r["qy"]), float(r["qz"])] for r in rows],
        dtype=np.float64,
    )
    has_m2_target = "tgX" in rows[0] and "tgY" in rows[0] and "tgZ" in rows[0]
    if camera_mode == "CHASE_MOUNTED":
        if not has_m2_target:
            raise ValueError(f"CHASE_MOUNTED requires an M2 .dmp with tgX/tgY/tgZ (got {dmp_path})")
        tgt_pos = np.array(
            [[float(r["tgX"]), float(r["tgY"]), float(r["tgZ"])] for r in rows], dtype=np.float64
        )
        # Target velocity direction estimates heading for wingtip orientation
        tgt_vel = np.gradient(tgt_pos, 0.05, axis=0)
        tgt_quat = _quats_from_velocity(tgt_vel)
        # Layout v7 gyro = rad/s / 6
        gyro_dps = np.array(
            [
                [
                    math.degrees(float(r.get("gyrP", "0")) * 6.0),
                    math.degrees(float(r.get("gyrQ", "0")) * 6.0),
                    math.degrees(float(r.get("gyrR", "0")) * 6.0),
                ]
                for r in rows
            ],
            dtype=np.float64,
        )
        return TrackState20Hz(
            t_s=t_s,
            target_pos=tgt_pos,
            target_quat=tgt_quat,
            chase_pos=craft_pos,
            chase_quat=craft_quat,
            chase_gyro_dps=gyro_dps,
        )
    return TrackState20Hz(
        t_s=t_s,
        target_pos=craft_pos,
        target_quat=craft_quat,
        chase_pos=None,
        chase_quat=None,
        chase_gyro_dps=None,
    )


def load_flight_bin_trajectory(
    bin_path: str | Path,
    span_id: int,
    *,
    camera_mode: Literal["FIXED_TRIPOD", "CHASE_MOUNTED"] = "FIXED_TRIPOD",
) -> TrackState20Hz:
    """Load real recorded v9 flight log span via `src/analytics/flightlog_decode.py`."""
    p = str(Path(bin_path).resolve())
    key = (p, int(span_id))
    if key not in _FLIGHT_CACHE:
        decoder = REPO_ROOT / "src/analytics/flightlog_decode.py"
        with tempfile.TemporaryDirectory() as td:
            out_csv = Path(td) / "decoded.csv"
            subprocess.check_call(
                ["python3", str(decoder), p, "-o", str(out_csv)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            with open(out_csv, "r", encoding="utf-8") as f:
                by_sp: dict[int, list[dict[str, str]]] = {}
                for row in csv.DictReader(f):
                    by_sp.setdefault(int(row["span_id"]), []).append(row)
        for sid, srows in by_sp.items():
            _FLIGHT_CACHE[(p, sid)] = srows
    if key not in _FLIGHT_CACHE:
        raise KeyError(f"Span {span_id} not found in {bin_path}")
    rows = _FLIGHT_CACHE[key]
    t0 = float(rows[0]["timestamp_ms"])
    t_s = np.array([(float(r["timestamp_ms"]) - t0) * 1e-3 for r in rows], dtype=np.float64)
    craft_pos = np.array(
        [[float(r["pos_n"]), float(r["pos_e"]), float(r["pos_d"])] for r in rows], dtype=np.float64
    )
    craft_quat = np.array(
        [[float(r["quat_w"]), float(r["quat_x"]), float(r["quat_y"]), float(r["quat_z"])] for r in rows],
        dtype=np.float64,
    )
    if camera_mode == "CHASE_MOUNTED":
        if "target_qw" not in rows[0]:
            raise ValueError(f"CHASE_MOUNTED requires M2 v9 flight log with target_q* ({bin_path})")
        tgt_pos = np.array(
            [[float(r["rabbit_n"]), float(r["rabbit_e"]), float(r["rabbit_d"])] for r in rows],
            dtype=np.float64,
        )
        tgt_quat = np.array(
            [
                [
                    float(r["target_qw"]),
                    float(r["target_qx"]),
                    float(r["target_qy"]),
                    float(r["target_qz"]),
                ]
                for r in rows
            ],
            dtype=np.float64,
        )
        gyro_dps = np.array(
            [
                [
                    math.degrees(float(r["gyro_p"]) * 6.0),
                    math.degrees(float(r["gyro_q"]) * 6.0),
                    math.degrees(float(r["gyro_r"]) * 6.0),
                ]
                for r in rows
            ],
            dtype=np.float64,
        )
        return TrackState20Hz(
            t_s=t_s,
            target_pos=tgt_pos,
            target_quat=tgt_quat,
            chase_pos=craft_pos,
            chase_quat=craft_quat,
            chase_gyro_dps=gyro_dps,
        )
    return TrackState20Hz(
        t_s=t_s,
        target_pos=craft_pos,
        target_quat=craft_quat,
        chase_pos=None,
        chase_quat=None,
        chase_gyro_dps=None,
    )


def _quats_from_velocity(vel: np.ndarray) -> np.ndarray:
    """Build level yaw-aligned Hamilton quaternions from 3D velocity vectors."""
    out = np.zeros((len(vel), 4), dtype=np.float64)
    for i, v in enumerate(vel):
        yaw = math.atan2(float(v[1]), float(v[0])) if math.hypot(v[0], v[1]) > 1e-3 else 0.0
        out[i] = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
    return out


def interpolate_vec3(t_src: np.ndarray, v_src: np.ndarray, t_q: np.ndarray) -> np.ndarray:
    out = np.empty((len(t_q), 3), dtype=np.float64)
    for c in range(3):
        out[:, c] = np.interp(t_q, t_src, v_src[:, c])
    return out


def interpolate_quats(t_src: np.ndarray, q_src: np.ndarray, t_q: np.ndarray) -> np.ndarray:
    """Hemisphere-consistent NLERP over 50 ms steps (exact to <0.01 deg at 20 Hz)."""
    q_cont = q_src.copy()
    for i in range(1, len(q_cont)):
        if float(np.dot(q_cont[i - 1], q_cont[i])) < 0.0:
            q_cont[i] = -q_cont[i]
    out = np.empty((len(t_q), 4), dtype=np.float64)
    for c in range(4):
        out[:, c] = np.interp(t_q, t_src, q_cont[:, c])
    norms = np.linalg.norm(out, axis=1, keepdims=True)
    norms = np.where(norms < 1e-9, 1.0, norms)
    return out / norms


def project_point_equidistant(
    beacon_world: np.ndarray,
    cam_pos: np.ndarray,
    R_cam_to_ned: np.ndarray,
) -> tuple[bool, float, float, float]:
    """Project a 3D NED point into 320x200 M2 center-origin pixels.

    Returns (visible, x_m2, y_m2, range_m).
    Camera frame: +x optical axis, +y right, +z down.
    """
    d_world = beacon_world - cam_pos
    rng = float(np.linalg.norm(d_world))
    if rng < 1e-6:
        return False, 0.0, 0.0, 0.0
    bc = R_cam_to_ned.T @ d_world
    if bc[0] <= 0.0:
        return False, 0.0, 0.0, rng
    ryz = math.hypot(float(bc[1]), float(bc[2]))
    theta = math.atan2(ryz, float(bc[0]))
    if theta > MAX_HALF_ANGLE_RAD:
        return False, 0.0, 0.0, rng
    if ryz > 1e-12:
        bx = theta * (float(bc[1]) / ryz)
        by = theta * (float(bc[2]) / ryz)
    else:
        bx, by = 0.0, 0.0
    x_m2 = bx / RAD_PER_PX
    y_m2 = by / RAD_PER_PX
    if abs(x_m2) > (IMG_W * 0.5 - 1.0) or abs(y_m2) > (IMG_H * 0.5 - 1.0):
        return False, x_m2, y_m2, rng
    return True, x_m2, y_m2, rng
