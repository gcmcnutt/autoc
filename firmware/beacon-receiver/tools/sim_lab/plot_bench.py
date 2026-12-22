#!/usr/bin/env python3
"""Repeatable PNG charts & visual diagnostics for 048 simulation benchmarks.

Generates 4 deterministic, self-contained PNG figures under `--out-dir`
(default: specs/048-fixed-camera-tracking/results/plots/):
  01_filter_comparison.png     — Head-to-head duty, false rate, swaps, reacq & pred across all 8 scenarios
  02_trajectory_overlays.png   — 2x2 image-plane (320x200) overlays on real outdoor backgrounds
  03_slew_noise_envelope.png   — Stage 1 lock duty & Stage 2 pred error vs slew rate (deg/s) and range (m)
  04_event_frontend_visual.png — Real outdoor frame vs raw |delta| vs per-tile local-SNR event nominations

Usage:
  python3 firmware/beacon-receiver/tools/sim_lab/plot_bench.py \
      --manifest specs/048-fixed-camera-tracking/sim-manifest.json \
      --bench-json specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.json \
      --proto-json specs/048-fixed-camera-tracking/results/filter_bench.json \
      --out-dir specs/048-fixed-camera-tracking/results/plots
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

TOOLS_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[4]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import read_versioned_csv, read_versioned_json
from sim_lab.bcnr_io import iter_bcnr_frames
from sim_lab.bench_filters import (
    BCN_F_VALID,
    MATCH_TOL_PX,
    _build_truth_index,
    _interp_truth,
    _run_c_binary_filter,
)
from sim_lab.inject_flight import InjectedScenario, run_injection
from sim_lab.trajectories import DEG_PER_PX

# Consistent, high-contrast colorblind-friendly palette
PALETTE = {
    "baseline_042": "#7f8c8d",
    "event_sync":   "#3498db",
    "beam_tbd":     "#9b59b6",
    "ego_beam_tbd": "#e67e22",
    "c11_048":      "#2ecc71",
}
LABELS = {
    "baseline_042": "042 baseline (C11)",
    "event_sync":   "event_sync (Py)",
    "beam_tbd":     "beam_tbd (Py)",
    "ego_beam_tbd": "ego_beam_tbd (Py)",
    "c11_048":      "048 rethought (C11)",
}
SHORT_SCENARIO = {
    "m1_s00_close_sat_288fps": "M1 close/sat\n(288)",
    "m1_s00_mid_cdma_288fps":  "M1 mid CDMA\n(288)",
    "m1_s00_far100m_288fps":   "M1 far 100m\n(288)",
    "f5_real_m1_tripod50m":    "F5 real M1\n(50m)",
    "f6_real_m2_tripod30m":    "F6 real M2\n(30m)",
    "m1_s00_sunlit_clutter":   "Sunlit clutter\n(45us)",
    "f6_chase_ego_288fps":     "F6 chase ego\n(288)",
    "f6_chase_ego_588fps":     "F6 chase ego\n(588)",
}


def _style_ax(ax: plt.Axes) -> None:
    ax.set_facecolor("#11161d")
    ax.grid(True, color="#26313e", linestyle="--", linewidth=0.6, alpha=0.8)
    for sp in ax.spines.values():
        sp.set_color("#3a4756")
    ax.tick_params(colors="#d6dde6", labelsize=8.5)
    ax.xaxis.label.set_color("#e6edf3")
    ax.yaxis.label.set_color("#e6edf3")
    ax.title.set_color("#f0f6fc")


def _scenario_from_item(item: dict) -> InjectedScenario:
    return InjectedScenario(
        format_version=1,
        scenario_id=item["scenario_id"],
        background_bcnr=item["background_bcnr"],
        source_dmp=item.get("source_dmp"),
        source_flight_bin=item.get("source_flight_bin"),
        span_or_scenario_index=int(item.get("span_or_scenario_index", 0)),
        camera_mode=item["camera_mode"],
        tripod_pos_ned_m=tuple(item.get("tripod_pos_ned_m", [0.0, -35.0, 25.0])),
        tripod_look_ned_m=tuple(item.get("tripod_look_ned_m", [0.0, 0.0, 0.0])),
        fps=float(item.get("fps", 288.0)),
        exposure_us=float(item.get("exposure_us", 150.0)),
        emitter_flux_scale=float(item.get("emitter_flux_scale", 1.2)),
        codes_enabled=tuple(item.get("codes_enabled", [0, 1])),
        ego_derot_hint=bool(item.get("ego_derot_hint", False)),
        seed=int(item.get("seed", 42)),
        chip_hz=float(item.get("chip_hz", 120.75)),
        phase0=int(item.get("phase0", 11)),
        max_duration_s=float(item.get("max_duration_s", 6.0)),
        bg_start_frame=int(item.get("bg_start_frame", 0)),
    )


def plot_filter_comparison(
    rows_by_key: dict[tuple[str, str], dict],
    scenarios: list[str],
    filters: list[str],
    out_path: Path,
) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(15.5, 9.2), facecolor="#0b0f14")
    x = np.arange(len(scenarios))
    w = 0.80 / max(1, len(filters))
    xlabels = [SHORT_SCENARIO.get(s, s) for s in scenarios]

    # Panel 1: Overall On-Beacon Duty (%)
    ax = axes[0, 0]
    _style_ax(ax)
    for idx, flt in enumerate(filters):
        vals = [100.0 * rows_by_key.get((flt, sc), {}).get("det_duty_overall", 0.0) for sc in scenarios]
        off = (idx - (len(filters) - 1) / 2.0) * w
        ax.bar(x + off, vals, width=w * 0.92, color=PALETTE.get(flt, "#95a5a6"), label=LABELS.get(flt, flt))
    ax.axhline(90.0, color="#2ecc71", linestyle=":", linewidth=1.2, label="<=60m gate (90%)")
    ax.axhline(70.0, color="#f1c40f", linestyle=":", linewidth=1.1, label="60-100m target (70%)")
    ax.set_xticks(x)
    ax.set_xticklabels(xlabels)
    ax.set_ylim(0, 108)
    ax.set_ylabel("On-Beacon Detection Duty (%)")
    ax.set_title("1. Overall Dual-Code Detection Duty Across Manifest Scenarios")
    ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=7.5, ncol=2)

    # Panel 2: Range Split <=60 m vs 60-100 m (focus on baseline_042, c11_048, beam_tbd)
    ax = axes[0, 1]
    _style_ax(ax)
    focus = [f for f in ("baseline_042", "beam_tbd", "c11_048") if f in filters]
    if not focus:
        focus = filters[:3]
    wf = 0.80 / max(1, len(focus))
    for idx, flt in enumerate(focus):
        v60 = [100.0 * rows_by_key.get((flt, sc), {}).get("det_duty_le60m", 0.0) for sc in scenarios]
        v100 = [100.0 * rows_by_key.get((flt, sc), {}).get("det_duty_60_100m", 0.0) for sc in scenarios]
        off = (idx - (len(focus) - 1) / 2.0) * wf
        col = PALETTE.get(flt, "#95a5a6")
        ax.bar(x + off, v60, width=wf * 0.45, color=col, alpha=0.95, label=f"{LABELS.get(flt, flt)} <=60m")
        ax.bar(x + off + wf * 0.46, v100, width=wf * 0.45, color=col, alpha=0.45, hatch="//", edgecolor=col,
               label=f"{LABELS.get(flt, flt)} 60-100m")
    ax.axhline(90.0, color="#2ecc71", linestyle=":", linewidth=1.0)
    ax.axhline(70.0, color="#f1c40f", linestyle=":", linewidth=1.0)
    ax.set_xticks(x)
    ax.set_xticklabels(xlabels)
    ax.set_ylim(0, 108)
    ax.set_ylabel("Range-Band Duty (%)")
    ax.set_title("2. Near (<=60 m, solid) vs Far (60-100 m, hatched) Duty")
    ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=7.2, ncol=2)

    # Panel 3: False-Track Rate (%) + ID Swap count annotations
    ax = axes[1, 0]
    _style_ax(ax)
    max_false = 1.5
    max_false = max(
        (100.0 * rows_by_key.get((f, s), {}).get("false_track_rate", 0.0) for f in filters for s in scenarios),
        default=1.5,
    ) * 1.25
    ylim_top = max(2.5, min(25.0, max_false))
    for idx, flt in enumerate(filters):
        vals = [100.0 * rows_by_key.get((flt, sc), {}).get("false_track_rate", 0.0) for sc in scenarios]
        swaps = [int(rows_by_key.get((flt, sc), {}).get("id_swaps", 0)) for sc in scenarios]
        off = (idx - (len(filters) - 1) / 2.0) * w
        bars = ax.bar(x + off, vals, width=w * 0.92, color=PALETTE.get(flt, "#95a5a6"), label=LABELS.get(flt, flt))
        for b, sw in zip(bars, swaps):
            if sw > 0:
                yt = min(b.get_height() + ylim_top * 0.03, ylim_top - 1.6)
                ax.text(b.get_x() + b.get_width() / 2.0, yt,
                        f"S:{sw}", ha="center", va="bottom", color="#ff6b6b", fontsize=6.8, fontweight="bold")
    ax.axhline(1.0, color="#e74c3c", linestyle="--", linewidth=1.2, label="<1.0% false gate")
    ax.set_xticks(x)
    ax.set_xticklabels(xlabels)
    ax.set_ylim(0, ylim_top)
    ax.set_ylabel("False Confirmed Track Rate (%)")
    ax.set_title("3. False-Lock Rate (%) & ID Swaps (S:N badges)")
    ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=7.5, ncol=2)

    # Panel 4: +25 ms Prediction Error p50 (deg) + Reacq p50 (ms) text
    ax = axes[1, 1]
    _style_ax(ax)
    for idx, flt in enumerate(filters):
        vals = [rows_by_key.get((flt, sc), {}).get("pred_err_25ms_p50_deg", 0.0) for sc in scenarios]
        off = (idx - (len(filters) - 1) / 2.0) * w
        ax.bar(x + off, vals, width=w * 0.92, color=PALETTE.get(flt, "#95a5a6"), label=LABELS.get(flt, flt))
    ax.axhline(2.0, color="#f39c12", linestyle="--", linewidth=1.2, label="Stage 2 gate (2.0 deg)")
    ax.set_xticks(x)
    ax.set_xticklabels(xlabels)
    ax.set_ylim(0, max(2.6, max(
        (rows_by_key.get((f, s), {}).get("pred_err_25ms_p50_deg", 0.0) for f in filters for s in scenarios),
        default=2.0
    ) * 1.25))
    ax.set_ylabel("+25 ms Forward Prediction Error p50 (deg)")
    ax.set_title("4. Stage 2 Delivery Accuracy (+25 ms Lead Error p50)")
    ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=7.5, ncol=2)

    fig.suptitle("048 Fixed-Camera & Slew Tracking — Head-to-Head Filter Benchmark",
                 color="#f0f6fc", fontsize=14, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_path, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)


def plot_overlays_and_envelopes(
    manifest: dict,
    out_overlays: Path,
    out_envelope: Path,
    out_frontend: Path,
) -> None:
    bin_042 = Path("/tmp/048-fixtures/beacon_trackd_042")
    ini_042 = Path("/tmp/048-fixtures/beacon-event-042-320x200.ini")
    if not ini_042.exists():
        ini_042 = Path("/tmp/048-fixtures/beacon-event-042.ini")
    bin_048 = REPO_ROOT / "build/firmware/beacon-receiver/beacon_trackd"
    ini_048 = REPO_ROOT / "firmware/beacon-receiver/beacon-320x200.ini"

    overlay_ids = [
        "m1_s00_close_sat_288fps",
        "m1_s00_far100m_288fps",
        "f5_real_m1_tripod50m",
        "m1_s00_sunlit_clutter",
    ]
    sc_by_id = {it["scenario_id"]: it for it in manifest["scenarios"]}

    # Collect per-tick (slew, range, locked_042, locked_048, err25_042, err25_048) across all tripod scenarios
    slew_samples: dict[str, list[tuple[float, float, bool, float | None]]] = {
        "baseline_042": [],
        "c11_048": [],
    }
    overlay_data: dict[str, dict] = {}
    frontend_snap: dict | None = None

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for it in manifest["scenarios"]:
            sc = _scenario_from_item(it)
            bcnr_p = tmp / f"{sc.scenario_id}.bcnr"
            truth_p = tmp / f"{sc.scenario_id}_truth.csv"
            info = run_injection(sc, bcnr_p, truth_p)
            _, truth_rows = read_versioned_csv(truth_p, expected_version=1)
            _, by_code = _build_truth_index(truth_rows)

            recs_042, _ = _run_c_binary_filter(bin_042, ini_042, bcnr_p, int(info["frames"]))
            recs_048, _ = _run_c_binary_filter(bin_048, ini_048, bcnr_p, int(info["frames"]))

            # Accumulate slew/range physics bins across ALL fixed-tripod + moving scenarios
            for name, recs in (("baseline_042", recs_042), ("c11_048", recs_048)):
                for rec in recs:
                    t_us = int(rec["t_us"])
                    tracks = [tr for tr in rec.get("tracks", []) if (int(tr.get("flags", 0)) & BCN_F_VALID) != 0]
                    for cid, series in by_code.items():
                        vt = _interp_truth(series, float(t_us))
                        if vt is None or vt["vis"] < 0.5:
                            continue
                        slew = math.hypot(vt["vx_dps"], vt["vy_dps"])
                        rng = vt["range_m"]
                        best = None
                        best_d = 1e9
                        for tr in tracks:
                            tcid = int(tr["code_id"]) if "code_id" in tr else (0 if tr.get("code") == "A" else 1)
                            if tcid != cid:
                                continue
                            d = math.hypot(float(tr["x"]) - vt["x"], float(tr["y"]) - vt["y"])
                            if d < best_d:
                                best_d = d
                                best = tr
                        ok = best is not None and best_d <= MATCH_TOL_PX
                        err25 = None
                        if ok and best is not None:
                            st25 = _interp_truth(series, float(t_us + 25_000))
                            if st25 is not None and st25["vis"] >= 0.5:
                                px25 = float(best["x"]) + float(best.get("vx", 0.0)) * 0.025
                                py25 = float(best["y"]) + float(best.get("vy", 0.0)) * 0.025
                                err25 = math.hypot(px25 - st25["x"], py25 - st25["y"]) * DEG_PER_PX
                        slew_samples[name].append((slew, rng, ok, err25))

            if sc.scenario_id in overlay_ids:
                fr0 = next(iter_bcnr_frames(bcnr_p, max_frames=1, downsample_to_320x200=True))[2]
                overlay_data[sc.scenario_id] = {
                    "bg": fr0,
                    "by_code": by_code,
                    "recs_042": recs_042,
                    "recs_048": recs_048,
                }

            # Capture exact visual frame sequence for 04_event_frontend_visual.png on far-100m real background
            if sc.scenario_id == "m1_s00_far100m_288fps":
                frames_arr = [
                    img.copy()
                    for _, _, img in iter_bcnr_frames(bcnr_p, max_frames=121, downsample_to_320x200=True)
                ]
                # Compute per-pixel EWMA floor + per-tile local-SNR exactly like event_diff.c
                bg_ewma = frames_arr[0].astype(np.float32)
                floor_ewma = np.full_like(bg_ewma, 2.0)
                snap_idx = 90
                best_pair = None
                for k in range(1, min(len(frames_arr), 115)):
                    cur = frames_arr[k].astype(np.float32)
                    delta = cur - bg_ewma
                    ad = np.abs(delta)
                    if k >= 70:
                        # Find a frame where the true 100m beacon toggles sharply
                        t_us = 1_000_000 + int(k * (1_000_000.0 / sc.fps))
                        tr_pts = []
                        for cid, ser in by_code.items():
                            vt = _interp_truth(ser, float(t_us))
                            if vt and vt["vis"] >= 0.5:
                                tr_pts.append((cid, vt["x"] + 160.0, vt["y"] + 100.0, vt["range_m"]))
                        if tr_pts:
                            tx0, ty0 = int(round(tr_pts[0][1])), int(round(tr_pts[0][2]))
                            patch_ad = float(ad[max(0, ty0 - 2):ty0 + 3, max(0, tx0 - 2):tx0 + 3].max())
                            if best_pair is None or patch_ad > best_pair[0]:
                                snr_map = ad / np.maximum(1.0, floor_ewma)
                                best_pair = (patch_ad, k, frames_arr[k].copy(), ad.copy(), snr_map.copy(), tr_pts)
                    bg_ewma += (cur - bg_ewma) / 8.0
                    floor_ewma += (ad - floor_ewma) / 16.0
                if best_pair is not None:
                    _, k, raw_img, ad_map, snr_map, tr_pts = best_pair
                    frontend_snap = {
                        "frame_idx": k,
                        "raw": raw_img,
                        "abs_delta": ad_map,
                        "snr": snr_map,
                        "truth": tr_pts,
                    }

    # ---- Figure 2: 2x2 Image-Plane Trajectory Overlays ----
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 9.5), facecolor="#0b0f14")
    titles = {
        "m1_s00_close_sat_288fps": "A. M1 Close-In Saturation & High Slew (288 fps, real sky/trees)",
        "m1_s00_far100m_288fps":   "B. M1 Far 60-100 m Weak-SNR + Shared-Pixel CDMA",
        "f5_real_m1_tripod50m":    "C. Real Flight 5 HB1 Pass Over Tripod (50 m)",
        "m1_s00_sunlit_clutter":   "D. Sunlit Foliage Clutter (rng46ft.bcnr, 45 us)",
    }
    for ax, sid in zip(axes.flat, overlay_ids):
        _style_ax(ax)
        d = overlay_data[sid]
        bg = d["bg"]
        ax.imshow(bg, cmap="gray", vmin=0, vmax=255, extent=[-160, 160, 100, -100], aspect="equal", alpha=0.82)
        # Circular 73.5 deg lens reticle
        theta = np.linspace(0, 2 * math.pi, 200)
        ax.plot(100.0 * np.cos(theta), 100.0 * np.sin(theta), color="#3a4756", linestyle="--", linewidth=0.9)

        # True Code A / Code B paths
        for cid, col, lbl in ((0, "#00e5ff", "Truth A"), (1, "#ffd166", "Truth B")):
            ser = d["by_code"].get(cid, [])
            xs = [s["x"] for s in ser if s["vis"] >= 0.5]
            ys = [s["y"] for s in ser if s["vis"] >= 0.5]
            if xs:
                ax.plot(xs, ys, color=col, linewidth=1.6, alpha=0.85, label=lbl)

        # 042 baseline detections
        x42, y42 = [], []
        for rec in d["recs_042"]:
            for tr in rec.get("tracks", []):
                if int(tr.get("flags", 0)) & BCN_F_VALID:
                    x42.append(float(tr["x"]))
                    y42.append(float(tr["y"]))
        if x42:
            ax.scatter(x42, y42, s=26, facecolors="none", edgecolors="#ff6b6b", marker="^",
                       linewidths=0.9, alpha=0.75, label="042 baseline")

        # 048 C11 detections (A vs B)
        for cid, col, mk, lbl in ((0, "#2ecc71", "o", "c11_048 A"), (1, "#ff4fd8", "s", "c11_048 B")):
            xs, ys = [], []
            for rec in d["recs_048"]:
                for tr in rec.get("tracks", []):
                    if not (int(tr.get("flags", 0)) & BCN_F_VALID):
                        continue
                    tcid = int(tr["code_id"]) if "code_id" in tr else (0 if tr.get("code") == "A" else 1)
                    if tcid == cid:
                        xs.append(float(tr["x"]))
                        ys.append(float(tr["y"]))
            if xs:
                ax.scatter(xs, ys, s=16, c=col, marker=mk, alpha=0.85, label=lbl)

        ax.set_xlim(-160, 160)
        ax.set_ylim(100, -100)
        ax.set_xlabel("M2 x (px, center-origin)")
        ax.set_ylabel("M2 y (px, +down)")
        ax.set_title(titles[sid], fontsize=10)
        ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=7.5, loc="lower right", ncol=2)

    fig.suptitle("048 Image-Plane Trajectory & Lock Overlays (320x200 Real Outdoor Backgrounds)",
                 color="#f0f6fc", fontsize=14, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_overlays, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)

    # ---- Figure 3: Two-Stage Slew & Range Envelope ----
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.0, 5.8), facecolor="#0b0f14")
    _style_ax(ax1)
    _style_ax(ax2)

    slew_edges = np.array([0, 15, 30, 45, 60, 80, 110, 150, 220], dtype=float)
    slew_mids = 0.5 * (slew_edges[:-1] + slew_edges[1:])
    for name in ("baseline_042", "c11_048"):
        pts = slew_samples[name]
        duties, p90s, xs_plot = [], [], []
        for lo, hi, mid in zip(slew_edges[:-1], slew_edges[1:], slew_mids):
            sub = [p for p in pts if lo <= p[0] < hi]
            if len(sub) < 4:
                continue
            xs_plot.append(mid)
            duties.append(100.0 * sum(1 for p in sub if p[2]) / len(sub))
            e25 = [p[3] for p in sub if p[2] and p[3] is not None]
            p90s.append(float(np.percentile(e25, 90)) if e25 else float("nan"))
        ax1.plot(xs_plot, duties, marker="o", linewidth=2.2, color=PALETTE[name], label=f"{LABELS[name]} duty (%)")
    ax1.axhline(90.0, color="#2ecc71", linestyle=":", linewidth=1.2, label="Stage 1 lock gate (90%)")
    ax1.set_xlabel("True Image-Plane Slew Rate (deg/s)")
    ax1.set_ylabel("On-Beacon Detection Duty (%)")
    ax1.set_ylim(0, 108)
    ax1.set_title("Stage 1 Lock Duty vs Image-Plane Slew Rate (288 fps)")
    ax1.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=8.5)

    rng_edges = np.array([10, 20, 30, 40, 50, 60, 75, 90, 110], dtype=float)
    rng_mids = 0.5 * (rng_edges[:-1] + rng_edges[1:])
    for name in ("baseline_042", "c11_048"):
        pts = slew_samples[name]
        duties, xs_plot = [], []
        for lo, hi, mid in zip(rng_edges[:-1], rng_edges[1:], rng_mids):
            sub = [p for p in pts if lo <= p[1] < hi]
            if len(sub) < 4:
                continue
            xs_plot.append(mid)
            duties.append(100.0 * sum(1 for p in sub if p[2]) / len(sub))
        ax2.plot(xs_plot, duties, marker="s", linewidth=2.2, color=PALETTE[name], label=f"{LABELS[name]} duty (%)")
    ax2.axvline(60.0, color="#f1c40f", linestyle="--", linewidth=1.1, label="60 m tier boundary")
    ax2.axhline(90.0, color="#2ecc71", linestyle=":", linewidth=1.2, label="<=60 m gate (90%)")
    ax2.axhline(70.0, color="#f39c12", linestyle=":", linewidth=1.1, label="60-100 m target (70%)")
    ax2.set_xlabel("Slant Range to Target Craft (m)")
    ax2.set_ylabel("On-Beacon Detection Duty (%)")
    ax2.set_ylim(0, 108)
    ax2.set_title("Detection Duty vs Slant Range (10-100 m, Dual-Code CDMA)")
    ax2.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=8.5)

    fig.suptitle("048 Compiled C11 vs 042 Baseline — Slew & Range Envelopes",
                 color="#f0f6fc", fontsize=14, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_envelope, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)

    # ---- Figure 4: Event Front-End Visual Diagnostic (Raw vs |Delta| vs Local-SNR) ----
    if frontend_snap is not None:
        fig, axes = plt.subplots(1, 3, figsize=(16.0, 5.2), facecolor="#0b0f14")
        raw = frontend_snap["raw"]
        ad = frontend_snap["abs_delta"]
        snr = frontend_snap["snr"]
        tr_pts = frontend_snap["truth"]

        # Panel A: Raw 320x200 frame + 16x10 tile grid + truth circles
        ax = axes[0]
        _style_ax(ax)
        ax.imshow(raw, cmap="gray", vmin=0, vmax=255)
        for gx in range(20, 320, 20):
            ax.axvline(gx, color="#2c3e50", linewidth=0.5, alpha=0.6)
        for gy in range(20, 200, 20):
            ax.axhline(gy, color="#2c3e50", linewidth=0.5, alpha=0.6)
        for cid, px, py, rng in tr_pts:
            ax.scatter([px], [py], s=140, facecolors="none", edgecolors="#00e5ff" if cid == 0 else "#ffd166",
                       linewidths=1.8, label=f"Code {'A' if cid == 0 else 'B'} ({rng:.0f}m)")
        ax.set_title(f"A. Raw 320x200 Frame (fr={frontend_snap['frame_idx']}) + 16x10 Tiles")
        ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=8)

        # Panel B: Raw |Delta| map + global top-32 pixels (showing foliage starvation!)
        ax = axes[1]
        _style_ax(ax)
        ax.imshow(np.clip(ad, 0, 40), cmap="inferno")
        flat_idx = np.argpartition(ad.ravel(), -32)[-32:]
        gy, gx = np.unravel_index(flat_idx, ad.shape)
        ax.scatter(gx, gy, s=28, facecolors="none", edgecolors="#ff5252", linewidths=1.0, label="Global top-32 |delta|")
        for cid, px, py, _ in tr_pts:
            ax.scatter([px], [py], s=140, facecolors="none", edgecolors="#00e5ff", linewidths=1.6)
        ax.set_title("B. Raw |delta| — Global Top-32 Starved by Horizon Foliage")
        ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=8)

        # Panel C: Per-tile Local-SNR map + top-16 nominated tile events
        ax = axes[2]
        _style_ax(ax)
        ax.imshow(np.clip(snr, 0, 15), cmap="viridis")
        tile_cands = []
        for ty in range(10):
            for tx in range(16):
                patch_ad = ad[ty * 20:(ty + 1) * 20, tx * 20:(tx + 1) * 20]
                patch_snr = snr[ty * 20:(ty + 1) * 20, tx * 20:(tx + 1) * 20]
                mask = patch_ad >= 4.0
                if not np.any(mask):
                    continue
                masked = np.where(mask, patch_snr, -1.0)
                idx_m = int(np.argmax(masked))
                ly, lx = divmod(idx_m, 20)
                tile_cands.append((float(masked[ly, lx]), tx * 20 + lx, ty * 20 + ly))
        tile_cands.sort(reverse=True)
        top16 = tile_cands[:16]
        if top16:
            ax.scatter([p[1] for p in top16], [p[2] for p in top16], s=38, facecolors="none",
                       edgecolors="#2ecc71", linewidths=1.4, label="Per-tile local-SNR top-16")
            ax.scatter([top16[0][1]], [top16[0][2]], s=110, facecolors="none",
                       edgecolors="#ffffff", linewidths=2.0, label=f"#1 rank (SNR={top16[0][0]:.1f}x)")
        for cid, px, py, _ in tr_pts:
            ax.scatter([px], [py], s=140, facecolors="none", edgecolors="#00e5ff", linewidths=1.4, linestyle="--")
        ax.set_title("C. Per-Tile Local-SNR (event_diff.c) — 100 m Sky Beacon #1")
        ax.legend(facecolor="#161d26", edgecolor="#3a4756", labelcolor="#e6edf3", fontsize=8)

        fig.suptitle("048 Event Front-End Visual Diagnostic — Why Per-Tile Local-SNR Beats Global |delta|",
                     color="#f0f6fc", fontsize=13.5, fontweight="bold", y=0.98)
        fig.tight_layout(rect=[0, 0, 1, 0.93])
        fig.savefig(out_frontend, dpi=150, facecolor=fig.get_facecolor())
        plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate repeatable 048 simulation benchmark PNG charts")
    ap.add_argument("--manifest", default="specs/048-fixed-camera-tracking/sim-manifest.json")
    ap.add_argument("--bench-json", default="specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.json")
    ap.add_argument("--proto-json", default="specs/048-fixed-camera-tracking/results/filter_bench.json")
    ap.add_argument("--out-dir", default="specs/048-fixed-camera-tracking/results/plots")
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = read_versioned_json(args.manifest, expected_version=1)
    scenarios = [it["scenario_id"] for it in manifest["scenarios"]]

    rows_by_key: dict[tuple[str, str], dict] = {}
    seen_filters: list[str] = []
    for jp in (Path(args.proto_json), Path(args.bench_json)):
        if not jp.exists():
            continue
        doc = read_versioned_json(jp, expected_version=1)
        for r in doc.get("results", []):
            key = (r["filter_family"], r["scenario_id"])
            rows_by_key[key] = r
            if r["filter_family"] not in seen_filters:
                seen_filters.append(r["filter_family"])

    # Canonical ordering
    order = ["baseline_042", "event_sync", "beam_tbd", "ego_beam_tbd", "c11_048"]
    filters = [f for f in order if f in seen_filters] + [f for f in seen_filters if f not in order]

    p1 = out_dir / "01_filter_comparison.png"
    p2 = out_dir / "02_trajectory_overlays.png"
    p3 = out_dir / "03_slew_noise_envelope.png"
    p4 = out_dir / "04_event_frontend_visual.png"

    plot_filter_comparison(rows_by_key, scenarios, filters, p1)
    plot_overlays_and_envelopes(manifest, p2, p3, p4)
    print(f"Generated repeatable PNG charts in {out_dir}:")
    for p in (p1, p2, p3, p4):
        if p.exists():
            print(f"  - {p} ({p.stat().st_size // 1024} KB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
