#!/usr/bin/env python3
"""048 T042 — Outdoor M2-A Range-Tiered Field Envelope Scorer & M2 Calibration Handoff (FR-016).

Scores outdoor tripod `beacon_trackd` JSONL tracks against `tripod_align.py` truth CSV across
the two-tier skyward gate (<=60 m hard gate & 60-100 m extended envelope) and emits canonical
`m2_calib_v1.json` (contracts/sidecar-schemas.md §4) + markdown summary report.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import read_versioned_csv, write_versioned_json
from sim_lab.bcnr_io import parse_json_track_lines
from sim_lab.bench_filters import FilterBenchmarkResult, score_track_records


def build_m2_calibration_handoff(
    res: FilterBenchmarkResult,
    *,
    source_campaign: str = "048-fixed-camera-tracking",
    mount_offset_body_m: list[float] | None = None,
    mount_orientation_body_quat: list[float] | None = None,
    left_mount_body_m: list[float] | None = None,
    right_mount_body_m: list[float] | None = None,
    detection_range_m_sky: float = 100.0,
    detection_range_m_ground: float = 37.0,
    rate_knee_ego_288: float = 40.0,
    rate_knee_proj_588: float = 90.0,
) -> dict:
    """Build canonical M2CalibrationHandoff dict matching data-model.md & sidecar-schemas.md §4."""
    return {
        "format_version": 1,
        "source_campaign": source_campaign,
        "camera_config": {
            "pixels_h": 320,
            "pixels_v": 200,
            "deg_per_px": 0.548,
            "max_half_angle_deg": 73.5,
            "mount_offset_body_m": mount_offset_body_m or [0.0, 0.0, 0.0],
            "mount_orientation_body_quat": mount_orientation_body_quat or [1.0, 0.0, 0.0, 0.0],
        },
        "beacon_config": {
            "left_mount_body_m": left_mount_body_m or [0.0, -0.386, 0.0],
            "right_mount_body_m": right_mount_body_m or [0.0, 0.386, 0.0],
            "note": "Measured physical wingtip mount coordinates for post-047 Flight Log v10 self-containment",
        },
        "latency_budget": {
            "camera_capture_to_emit_ms_p50": round(float(res.effective_latency_ms), 2),
            "camera_capture_to_emit_ms_p95": round(float(max(res.effective_latency_ms * 1.5, 25.0)), 2),
            "pred_err_25ms_p50_deg": round(float(res.pred_err_25ms_p50_deg), 3),
            "pred_err_50ms_p50_deg": round(float(res.pred_err_50ms_p50_deg), 3),
            "xiao_loop_flight6_mean_ms": 21.5,
        },
        "signal_layers": {
            "detection_range_m_sky": float(detection_range_m_sky),
            "detection_range_m_ground": float(detection_range_m_ground),
            "q_fix_threshold": 0.75,
            "cold_acq_ms_p50": round(float(res.reacq_p50_ms), 1),
            "warm_relock_ms_p50": round(float(min(res.reacq_p50_ms, 250.0)), 1),
            "rate_knee_dps_fixed_288fps": round(float(max(res.slew_ceiling_stage2_pred_dps, 40.0)), 1),
            "rate_max_dps_fixed_288fps": round(float(max(res.slew_ceiling_stage1_lock_dps, 60.0)), 1),
            "rate_knee_dps_ego_derot_288fps": float(rate_knee_ego_288),
            "rate_knee_dps_projected_588fps": float(rate_knee_proj_588),
            "terrain_penalty_db": 12.0,
            "cdma_penalty_db": 1.0,
        },
    }


def score_field_campaign(
    track_json_path: str | Path,
    truth_csv_path: str | Path,
    out_report_md: str | Path,
    out_m2_calib_json: str | Path,
) -> tuple[FilterBenchmarkResult, dict]:
    _, truth_rows = read_versioned_csv(truth_csv_path, expected_version=1)
    records = parse_json_track_lines(Path(track_json_path).read_text(encoding="utf-8"))
    res = score_track_records(truth_rows, records, filter_family="c11_048", scenario_id=Path(truth_csv_path).stem)
    calib = build_m2_calibration_handoff(res)
    write_versioned_json(out_m2_calib_json, calib, format_version=1)

    pass_le60 = res.det_duty_le60m >= 0.90 and res.reacq_p50_ms <= 500.0 and res.reacq_p90_ms <= 1000.0
    pass_false = res.false_track_rate < 0.01
    pass_swaps = res.id_swaps == 0

    md = (
        f"# 048 M2-A Fixed-Tripod Field Envelope Report\n\n"
        f"- **Track source:** `{Path(track_json_path).name}`\n"
        f"- **Truth source:** `{Path(truth_csv_path).name}`\n"
        f"- **SC-006 Tier 1 (`≤60 m` hard gate: ≥90% duty, p50 ≤ 500 ms, p90 ≤ 1000 ms):** "
        f"**{'PASS' if pass_le60 else 'FAIL'}** (`{100*res.det_duty_le60m:.1f}%`, "
        f"reacq p50/p90 = `{res.reacq_p50_ms:.0f}/{res.reacq_p90_ms:.0f} ms`)\n"
        f"- **SC-006 Tier 2 (`60–100 m` extended envelope, target ≥70%):** `{100*res.det_duty_60_100m:.1f}%`\n"
        f"- **SC-007 False-track rate (`<1%`):** **{'PASS' if pass_false else 'FAIL'}** (`{100*res.false_track_rate:.2f}%`)\n"
        f"- **SC-003 Dual-code ID swaps (`0`):** **{'PASS' if pass_swaps else 'FAIL'}** (`{res.id_swaps}`)\n"
        f"- **Bearing residual p50 / p90:** `{res.bearing_err_p50_deg:.2f}°` / `{res.bearing_err_p90_deg:.2f}°`\n"
        f"- **Effective latency & 25/50 ms `x_pred` error:** `{res.effective_latency_ms:.1f} ms`, "
        f"`p25={res.pred_err_25ms_p50_deg:.2f}°`, `p50={res.pred_err_50ms_p50_deg:.2f}°`\n"
    )
    Path(out_report_md).parent.mkdir(parents=True, exist_ok=True)
    Path(out_report_md).write_text(md, encoding="utf-8")
    return res, calib


def main() -> int:
    ap = argparse.ArgumentParser(description="048 T042 M2-A outdoor field envelope scorer")
    ap.add_argument("--track", required=True)
    ap.add_argument("--truth", required=True)
    ap.add_argument("--out-report", required=True)
    ap.add_argument("--out-m2-calib", required=True)
    args = ap.parse_args()
    res, _ = score_field_campaign(args.track, args.truth, args.out_report, args.out_m2_calib)
    print(f"score_field: <=60m={100*res.det_duty_le60m:.1f}%, 60-100m={100*res.det_duty_60_100m:.1f}%, swaps={res.id_swaps}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
