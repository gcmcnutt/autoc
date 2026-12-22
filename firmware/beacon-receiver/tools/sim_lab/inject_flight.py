"""Deterministic Flight-Track Synthetic Beacon Injector (048 T012 / FR-001, FR-002).

Composites 1 or 2 Gold-31 coded beacons driven by an M1/M2 .dmp.zst or real v9 flight
log onto a real recorded .bcnr background clip (or calibrated synthetic sky floor),
emitting a standard 320x200 .bcnr v1 clip and exact # format_version=1 truth CSV.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Literal

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import write_versioned_csv
from sim_lab.bcnr_io import BcnrHeader, BcnrWriter, iter_bcnr_frames
from sim_lab.trajectories import (
    DEG_PER_PX,
    IMG_H,
    IMG_W,
    WINGTIP_Y_M,
    emission_cube_gain,
    interpolate_quats,
    interpolate_vec3,
    load_dmp_trajectory,
    load_flight_bin_trajectory,
    look_at_camera_R,
    project_point_equidistant,
    quat_to_R,
)

# MSB-first Gold-31 codes matching beacon-pod gold_codes.h and beacon-320x200.ini
GOLD_CODES = {
    0: 0x008D8673,  # Code A (PORT)
    1: 0x2333CA5E,  # Code B (STARBOARD)
}
GOLD_N = 31

# Field Session 1 anchor: 85 ADU 5x5 sum at 14.02 m @ 50 mA / 45 us (research.md R3)
ANCHOR_FLUX_ADU = 85.0
ANCHOR_RANGE_M = 14.02
ANCHOR_EXPOSURE_US = 45.0

TRUTH_COLUMNS = [
    "frame_idx",
    "t_us",
    "code_id",
    "visible",
    "x_m2",
    "y_m2",
    "vx_dps",
    "vy_dps",
    "range_m",
    "sep_px",
    "flux_adu",
    "in_cdma_overlap",
    "ego_wx_dps",
    "ego_wy_dps",
    "ego_wz_dps",
]


@dataclass(frozen=True)
class InjectedScenario:
    """Canonical US1 scenario descriptor matching data-model.md InjectedScenario."""
    format_version: int
    scenario_id: str
    background_bcnr: str
    source_dmp: str | None
    source_flight_bin: str | None
    span_or_scenario_index: int
    camera_mode: Literal["FIXED_TRIPOD", "CHASE_MOUNTED"]
    tripod_pos_ned_m: tuple[float, float, float]
    tripod_look_ned_m: tuple[float, float, float]
    fps: float
    exposure_us: float
    emitter_flux_scale: float
    codes_enabled: tuple[int, ...]
    ego_derot_hint: bool
    seed: int
    chip_hz: float = 120.75
    phase0: int = 11
    max_duration_s: float = 10.0
    bg_start_frame: int = 0


def _gold_bit(code_id: int, chip_idx: int) -> int:
    bits = GOLD_CODES[code_id]
    return (bits >> (GOLD_N - 1 - (chip_idx % GOLD_N))) & 1


def _load_background_frames(
    bg_spec: str, n_frames: int, rng: np.random.Generator, start_frame: int = 0
) -> list[np.ndarray]:
    if bg_spec == "synthetic_sky":
        # Calibrated sky floor (0 ADU mean + OV9281 ~0.6 ADU read noise, clipped >= 0)
        frames = []
        for _ in range(n_frames):
            noise = rng.normal(0.0, 0.6, size=(IMG_H, IMG_W))
            frames.append(np.clip(np.round(noise), 0, 255).astype(np.uint8))
        return frames
    loaded: list[np.ndarray] = []
    for _, _, img in iter_bcnr_frames(
        bg_spec, max_frames=n_frames, start_frame=start_frame, downsample_to_320x200=True
    ):
        if img.shape != (IMG_H, IMG_W):
            raise ValueError(f"Background {bg_spec} frame shape {img.shape} != ({IMG_H}, {IMG_W})")
        loaded.append(img.copy())
    if not loaded:
        raise ValueError(f"Background {bg_spec} yielded 0 frames")
    # Scrub pre-existing Field Session 1 static bench beacon from rng71ft_c / rng46ft
    # so real outdoor sky/horizon/grass backgrounds do not inject an unlogged Code B beacon.
    bname = Path(bg_spec).name
    if bname.startswith("rng71ft") or bname.startswith("rng46ft") or bname.startswith("rng25ft"):
        for fr in loaded:
            # Copy clean adjacent horizontal strip (30 px to the left) over px=(165..200, 96..130)
            fr[96:130, 165:200] = fr[96:130, 130:165]
    # Loop cleanly if trajectory is longer than background clip
    while len(loaded) < n_frames:
        loaded.append(loaded[len(loaded) % len(loaded)].copy())
    return loaded[:n_frames]


def _warp_bg_for_ego(img: np.ndarray, shift_x_px: float, shift_y_px: float) -> np.ndarray:
    """Fast integer/wrap roll simulating apparent background motion under chase ego rotation."""
    sx = int(round(shift_x_px))
    sy = int(round(shift_y_px))
    if sx == 0 and sy == 0:
        return img
    return np.roll(np.roll(img, sy, axis=0), sx, axis=1)


def _stamp_psf(
    frame_f: np.ndarray,
    x_m2: float,
    y_m2: float,
    flux_adu: float,
    rng: np.random.Generator,
) -> None:
    """Add sub-pixel Gaussian PSF with high-flux close-range blooming + shot noise."""
    if flux_adu <= 0.0:
        return
    # Pixel-grid coords (0..319, 0..199) matching center-origin M2 coords
    cx = x_m2 + (IMG_W - 1) * 0.5
    cy = y_m2 + (IMG_H - 1) * 0.5
    # Base sigma = 0.55 px on 320x200; widens softly under heavy close-in saturation (>400 ADU)
    sigma = 0.55 if flux_adu <= 400.0 else min(2.2, 0.55 * (1.0 + 0.25 * math.log10(flux_adu / 400.0)))
    rad = max(2, int(math.ceil(3.5 * sigma)))
    x0 = max(0, int(math.floor(cx)) - rad)
    x1 = min(IMG_W - 1, int(math.ceil(cx)) + rad)
    y0 = max(0, int(math.floor(cy)) - rad)
    y1 = min(IMG_H - 1, int(math.ceil(cy)) + rad)
    if x0 > x1 or y0 > y1:
        return

    xs = np.arange(x0, x1 + 1, dtype=np.float64) - cx
    ys = np.arange(y0, y1 + 1, dtype=np.float64) - cy
    dx2 = xs[None, :] ** 2
    dy2 = ys[:, None] ** 2
    k = np.exp(-0.5 * (dx2 + dy2) / (sigma * sigma))
    ks = float(k.sum())
    if ks <= 0.0:
        return
    mean_patch = (flux_adu / ks) * k
    # Poisson shot noise (~1.0 ADU/e- conservative OV9281 gain 1.0 approximation)
    noisy = rng.poisson(np.clip(mean_patch, 0.0, 1e6)).astype(np.float64)
    frame_f[y0 : y1 + 1, x0 : x1 + 1] += noisy


def run_injection(
    scenario: InjectedScenario,
    out_bcnr: str | Path,
    out_truth: str | Path,
) -> dict[str, float | int]:
    """Deterministically generate .bcnr v1 + truth CSV for an InjectedScenario."""
    if scenario.format_version != 1:
        raise ValueError(
            f"InjectedScenario.format_version={scenario.format_version} unsupported (expected 1)"
        )
    if (scenario.source_dmp is None) == (scenario.source_flight_bin is None):
        raise ValueError("Exactly one of source_dmp or source_flight_bin must be set")

    if scenario.source_dmp is not None:
        traj = load_dmp_trajectory(
            scenario.source_dmp, scenario.span_or_scenario_index, camera_mode=scenario.camera_mode
        )
    else:
        assert scenario.source_flight_bin is not None
        traj = load_flight_bin_trajectory(
            scenario.source_flight_bin,
            scenario.span_or_scenario_index,
            camera_mode=scenario.camera_mode,
        )

    dur_s = min(float(traj.t_s[-1]), float(scenario.max_duration_s))
    n_frames = max(1, int(round(dur_s * scenario.fps)))
    dt_s = 1.0 / scenario.fps
    t_frames = np.arange(n_frames, dtype=np.float64) * dt_s

    tgt_pos_f = interpolate_vec3(traj.t_s, traj.target_pos, t_frames)
    tgt_quat_f = interpolate_quats(traj.t_s, traj.target_quat, t_frames)

    if scenario.camera_mode == "CHASE_MOUNTED":
        assert traj.chase_pos is not None and traj.chase_quat is not None and traj.chase_gyro_dps is not None
        cam_pos_f = interpolate_vec3(traj.t_s, traj.chase_pos, t_frames)
        cam_quat_f = interpolate_quats(traj.t_s, traj.chase_quat, t_frames)
        ego_gyro_f = interpolate_vec3(traj.t_s, traj.chase_gyro_dps, t_frames)
        R_tripod = None
    else:
        cam_pos_f = np.tile(np.asarray(scenario.tripod_pos_ned_m, dtype=np.float64), (n_frames, 1))
        cam_quat_f = None
        ego_gyro_f = np.zeros((n_frames, 3), dtype=np.float64)
        R_tripod = look_at_camera_R(
            np.asarray(scenario.tripod_pos_ned_m, dtype=np.float64),
            np.asarray(scenario.tripod_look_ned_m, dtype=np.float64),
        )

    rng = np.random.default_rng(scenario.seed)
    bg_frames = _load_background_frames(
        scenario.background_bcnr, n_frames, rng, start_frame=scenario.bg_start_frame
    )

    t0_us = 1_000_000
    hdr = BcnrHeader(
        width=IMG_W,
        height=IMG_H,
        bits_per_pixel=8,
        sensor_mode=0,
        nominal_fps=int(round(scenario.fps)),
        start_t_us=t0_us,
        build_id=0x04800001,
        config_hash=scenario.seed & 0xFFFFFFFF,
    )

    truth_rows: list[dict[str, object]] = []
    prev_xy: dict[int, tuple[float, float] | None] = {c: None for c in scenario.codes_enabled}
    ego_cum_x = 0.0
    ego_cum_y = 0.0
    vis_count = 0
    cdma_count = 0

    with BcnrWriter(out_bcnr, hdr) as wr:
        for i in range(n_frames):
            t_s = t_frames[i]
            t_us = t0_us + int(round(t_s * 1e6))
            chip_idx = (scenario.phase0 + int(math.floor(t_s * scenario.chip_hz))) % GOLD_N

            if scenario.camera_mode == "CHASE_MOUNTED":
                assert cam_quat_f is not None
                R_cam = quat_to_R(cam_quat_f[i])
                # Yaw (+z) shifts scene left (-x), pitch (+y) shifts scene down (+y)
                ego_cum_x -= (ego_gyro_f[i, 2] * dt_s) / DEG_PER_PX
                ego_cum_y += (ego_gyro_f[i, 1] * dt_s) / DEG_PER_PX
                bg_img = _warp_bg_for_ego(bg_frames[i], ego_cum_x, ego_cum_y)
            else:
                assert R_tripod is not None
                R_cam = R_tripod
                bg_img = bg_frames[i]

            frame_f = bg_img.astype(np.float64)
            Rt = quat_to_R(tgt_quat_f[i])

            # Compute projections for all enabled codes first so sep_px & in_cdma_overlap are exact
            proj: dict[int, tuple[bool, float, float, float, float]] = {}
            for cid in scenario.codes_enabled:
                y_off = -WINGTIP_Y_M if cid == 0 else +WINGTIP_Y_M
                b_world = tgt_pos_f[i] + Rt @ np.array([0.0, y_off, 0.0], dtype=np.float64)
                vis, x_m2, y_m2, rng_m = project_point_equidistant(b_world, cam_pos_f[i], R_cam)
                to_cam_tb = Rt.T @ (cam_pos_f[i] - b_world)
                gain = emission_cube_gain(to_cam_tb)
                flux_adu = (
                    ANCHOR_FLUX_ADU
                    * scenario.emitter_flux_scale
                    * (scenario.exposure_us / ANCHOR_EXPOSURE_US)
                    * ((ANCHOR_RANGE_M / max(rng_m, 0.5)) ** 2)
                    * gain
                )
                proj[cid] = (vis, x_m2, y_m2, rng_m, flux_adu)

            sep_px = 999.0
            if 0 in proj and 1 in proj and proj[0][0] and proj[1][0]:
                sep_px = math.hypot(proj[1][1] - proj[0][1], proj[1][2] - proj[0][2])
            in_cdma = 1 if sep_px < 2.0 else 0

            for cid in scenario.codes_enabled:
                vis, x_m2, y_m2, rng_m, flux_adu = proj[cid]
                if vis:
                    vis_count += 1
                    if in_cdma:
                        cdma_count += 1
                    if _gold_bit(cid, chip_idx):
                        _stamp_psf(frame_f, x_m2, y_m2, flux_adu, rng)
                    if prev_xy[cid] is not None:
                        vx_dps = (x_m2 - prev_xy[cid][0]) * DEG_PER_PX / dt_s
                        vy_dps = (y_m2 - prev_xy[cid][1]) * DEG_PER_PX / dt_s
                    else:
                        vx_dps, vy_dps = 0.0, 0.0
                    prev_xy[cid] = (x_m2, y_m2)
                else:
                    vx_dps, vy_dps = 0.0, 0.0
                    prev_xy[cid] = None

                truth_rows.append(
                    {
                        "frame_idx": i,
                        "t_us": t_us,
                        "code_id": cid,
                        "visible": 1 if vis else 0,
                        "x_m2": f"{x_m2:.3f}",
                        "y_m2": f"{y_m2:.3f}",
                        "vx_dps": f"{vx_dps:.2f}",
                        "vy_dps": f"{vy_dps:.2f}",
                        "range_m": f"{rng_m:.2f}",
                        "sep_px": f"{sep_px:.2f}",
                        "flux_adu": f"{flux_adu:.2f}",
                        "in_cdma_overlap": in_cdma,
                        "ego_wx_dps": f"{ego_gyro_f[i, 0]:.2f}",
                        "ego_wy_dps": f"{ego_gyro_f[i, 1]:.2f}",
                        "ego_wz_dps": f"{ego_gyro_f[i, 2]:.2f}",
                    }
                )

            img_u8 = np.clip(np.round(frame_f), 0, 255).astype(np.uint8)
            wr.write_frame(
                img_u8,
                seq=i,
                t_us=t_us,
                exposure_us=int(round(scenario.exposure_us)),
                gain_q8=256,
            )

    write_versioned_csv(out_truth, TRUTH_COLUMNS, truth_rows, format_version=1)
    return {
        "frames": n_frames,
        "vis_code_frames": vis_count,
        "cdma_overlap_frames": cdma_count,
    }


def _parse_vec3(s: str) -> tuple[float, float, float]:
    parts = [float(x) for x in s.split(",")]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 comma-separated floats, got {s!r}")
    return (parts[0], parts[1], parts[2])


def main() -> int:
    ap = argparse.ArgumentParser(description="048 deterministic flight-track beacon injector")
    ap.add_argument("--dmp", default=None, help="Path to M1/M2 .dmp.zst")
    ap.add_argument("--flight-bin", default=None, help="Path to v9 flight_log_*.bin")
    ap.add_argument("--scenario", type=int, default=0, help="Scenario index (dmp)")
    ap.add_argument("--span", type=int, default=1, help="Span ID (flight-bin)")
    ap.add_argument("--bg", required=True, help="Background .bcnr or 'synthetic_sky'")
    ap.add_argument("--camera-mode", choices=["fixed_tripod", "chase_mounted"], default="fixed_tripod")
    ap.add_argument("--tripod-pos", default="0,-35,25")
    ap.add_argument("--tripod-look", default="0,0,0")
    ap.add_argument("--fps", type=float, default=288.0)
    ap.add_argument("--exposure-us", type=float, default=150.0)
    ap.add_argument("--flux-scale", type=float, default=1.2)
    ap.add_argument("--codes", default="0,1")
    ap.add_argument("--chip-hz", type=float, default=120.75)
    ap.add_argument("--phase", type=int, default=11)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--max-duration", type=float, default=10.0)
    ap.add_argument("--out-bcnr", required=True)
    ap.add_argument("--out-truth", required=True)
    args = ap.parse_args()

    sc = InjectedScenario(
        format_version=1,
        scenario_id=Path(args.out_bcnr).stem,
        background_bcnr=args.bg,
        source_dmp=args.dmp,
        source_flight_bin=args.flight_bin,
        span_or_scenario_index=args.span if args.flight_bin else args.scenario,
        camera_mode="CHASE_MOUNTED" if args.camera_mode == "chase_mounted" else "FIXED_TRIPOD",
        tripod_pos_ned_m=_parse_vec3(args.tripod_pos),
        tripod_look_ned_m=_parse_vec3(args.tripod_look),
        fps=args.fps,
        exposure_us=args.exposure_us,
        emitter_flux_scale=args.flux_scale,
        codes_enabled=tuple(int(c) for c in args.codes.split(",")),
        ego_derot_hint=args.camera_mode == "chase_mounted",
        seed=args.seed,
        chip_hz=args.chip_hz,
        phase0=args.phase,
        max_duration_s=args.max_duration,
    )
    info = run_injection(sc, args.out_bcnr, args.out_truth)
    print(f"inject_flight: wrote {args.out_bcnr} ({info['frames']} frames, {info['vis_code_frames']} vis)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
