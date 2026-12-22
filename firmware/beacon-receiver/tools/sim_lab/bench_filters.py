"""Head-to-Head Filter Evaluation & Two-Stage Slew/Latency Scorer (048 T014 / FR-003).

Scores `baseline_042` (snapshotted pre-048 `beacon_trackd`), `c11_048` (rethought compiled
C11 `beacon_trackd`), and the 3 Python filter families (`event_sync`, `beam_tbd`,
`ego_beam_tbd`) across a manifest of injected flight scenarios, emitting JSON and CSV
tables with all FilterBenchmarkResult fields from data-model.md.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[4]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import read_versioned_csv, read_versioned_json, write_versioned_csv, write_versioned_json
from sim_lab.bcnr_io import parse_json_track_lines
from sim_lab.filters import run_filter_prototype
from sim_lab.inject_flight import InjectedScenario, run_injection
from sim_lab.trajectories import DEG_PER_PX

BCN_F_VALID = 1 << 0
BCN_F_LOCK = 1 << 1
BCN_F_MEASURED_FIX = 1 << 6

MATCH_TOL_PX = 3.5     # on-beacon match gate (~1.9 deg on 320x200)
FALSE_TOL_PX = 10.0    # false confirmed track threshold (>10 px from all visible truth)


@dataclass
class FilterBenchmarkResult:
    """Canonical US1 benchmark row matching data-model.md FilterBenchmarkResult."""
    filter_family: str
    scenario_id: str
    det_duty_le60m: float
    det_duty_60_100m: float
    det_duty_overall: float
    reacq_p50_ms: float
    reacq_p90_ms: float
    reacq_max_ms: float
    never_recovered: int
    false_track_rate: float
    id_swaps: int
    bearing_err_p50_deg: float
    bearing_err_p90_deg: float
    effective_latency_ms: float
    pred_err_25ms_p50_deg: float
    pred_err_25ms_p90_deg: float
    pred_err_50ms_p50_deg: float
    pred_err_50ms_p90_deg: float
    slew_ceiling_stage1_lock_dps: float
    slew_ceiling_stage2_pred_dps: float
    ops_per_frame: int
    wall_ms_per_frame: float
    ram_bytes_total: int
    sram_bytes_hot: int


def _pct(arr: list[float], p: float, default: float = 0.0) -> float:
    return float(np.percentile(arr, p)) if arr else default


def _build_truth_index(
    truth_rows: list[dict[str, str]],
) -> tuple[np.ndarray, dict[int, list[dict[str, float]]]]:
    """Index per-frame truth by timestamp (us) and code_id."""
    by_code: dict[int, list[dict[str, float]]] = {}
    t_set: set[int] = set()
    for r in truth_rows:
        cid = int(r["code_id"])
        t_us = int(r["t_us"])
        t_set.add(t_us)
        by_code.setdefault(cid, []).append(
            {
                "t_us": float(t_us),
                "vis": float(r["visible"]),
                "x": float(r["x_m2"]),
                "y": float(r["y_m2"]),
                "vx_dps": float(r["vx_dps"]),
                "vy_dps": float(r["vy_dps"]),
                "range_m": float(r["range_m"]),
            }
        )
    t_arr = np.array(sorted(t_set), dtype=np.float64)
    return t_arr, by_code


def _interp_truth(series: list[dict[str, float]], t_query_us: float) -> dict[str, float] | None:
    if not series:
        return None
    ts = [s["t_us"] for s in series]
    idx = int(np.searchsorted(ts, t_query_us))
    if idx <= 0:
        cand = series[0]
    elif idx >= len(series):
        cand = series[-1]
    else:
        cand = series[idx - 1] if abs(t_query_us - ts[idx - 1]) <= abs(ts[idx] - t_query_us) else series[idx]
    if abs(cand["t_us"] - t_query_us) > 35_000:
        return None
    return cand


def score_track_records(
    truth_rows: list[dict[str, str]],
    records: list[dict],
    *,
    filter_family: str = "unknown",
    scenario_id: str = "unknown",
    ops_per_frame: int = 0,
    wall_ms_per_frame: float = 0.0,
    ram_bytes_total: int = 0,
    sram_bytes_hot: int = 0,
) -> FilterBenchmarkResult:
    """Score emitted 20 Hz track records against exact injected truth rows."""
    _, by_code = _build_truth_index(truth_rows)
    codes = sorted(by_code.keys())

    vis_le60 = det_le60 = 0
    vis_60_100 = det_60_100 = 0
    vis_all = det_all = 0
    false_ticks = 0
    id_swaps = 0

    bear_errs_deg: list[float] = []
    pred25_errs_deg: list[float] = []
    pred50_errs_deg: list[float] = []
    lat_samples_ms: list[float] = []

    # Reacquisition tracking per code: tracks intervals starting from each visible entry
    in_vis: dict[int, bool] = {c: False for c in codes}
    entry_t_us: dict[int, int | None] = {c: None for c in codes}
    reacq_ms_list: list[float] = []
    never_rec = 0

    # Per-tick slew bins for Stage 1 (lock) and Stage 2 (lock + pred <= 2.0 deg) ceiling computation
    slew_bins: dict[int, list[tuple[bool, float | None]]] = {}

    for rec in records:
        t_us = int(rec["t_us"])
        tracks = [
            tr
            for tr in rec.get("tracks", [])
            if (int(tr.get("flags", 0)) & BCN_F_VALID) != 0
        ]

        # Build visible truth map at this tick
        vis_truth: dict[int, dict[str, float]] = {}
        for cid in codes:
            st = _interp_truth(by_code[cid], float(t_us))
            if st is not None and st["vis"] >= 0.5:
                vis_truth[cid] = st

        # False track check: any track > FALSE_TOL_PX from ALL visible beacons
        if any(
            all(
                math.hypot(float(tr["x"]) - vt["x"], float(tr["y"]) - vt["y"]) > FALSE_TOL_PX
                for vt in vis_truth.values()
            )
            for tr in tracks
        ):
            false_ticks += 1

        # Score each code independently (handles shared-pixel CDMA overlap cleanly)
        for cid in codes:
            vt = vis_truth.get(cid)
            if vt is None:
                if in_vis[cid] and entry_t_us[cid] is not None:
                    never_rec += 1
                in_vis[cid] = False
                entry_t_us[cid] = None
                continue

            if not in_vis[cid]:
                in_vis[cid] = True
                entry_t_us[cid] = t_us

            rng_m = vt["range_m"]
            vis_all += 1
            if rng_m <= 60.0:
                vis_le60 += 1
            elif rng_m <= 100.0:
                vis_60_100 += 1

            slew_dps = math.hypot(vt["vx_dps"], vt["vy_dps"])
            sbin = int(round(slew_dps / 10.0) * 10)

            # Find closest track to this beacon
            best_same = None
            best_same_d = 1e9
            best_any = None
            best_any_d = 1e9
            for tr in tracks:
                tr_cid = int(tr["code_id"]) if "code_id" in tr else (0 if tr.get("code") == "A" else 1)
                d = math.hypot(float(tr["x"]) - vt["x"], float(tr["y"]) - vt["y"])
                if d < best_any_d:
                    best_any_d = d
                    best_any = (tr, tr_cid)
                if tr_cid == cid and d < best_same_d:
                    best_same_d = d
                    best_same = tr

            if best_same is not None and best_same_d <= MATCH_TOL_PX:
                det_all += 1
                if rng_m <= 60.0:
                    det_le60 += 1
                elif rng_m <= 100.0:
                    det_60_100 += 1

                if entry_t_us[cid] is not None:
                    reacq_ms_list.append((t_us - entry_t_us[cid]) * 1e-3)
                    entry_t_us[cid] = None

                bear_errs_deg.append(best_same_d * DEG_PER_PX)

                # Estimate effective latency along velocity direction when moving >= 5 deg/s
                vx_px = vt["vx_dps"] / DEG_PER_PX
                vy_px = vt["vy_dps"] / DEG_PER_PX
                spd_px = math.hypot(vx_px, vy_px)
                if spd_px >= (5.0 / DEG_PER_PX):
                    ex = vt["x"] - float(best_same["x"])
                    ey = vt["y"] - float(best_same["y"])
                    along_px = (ex * vx_px + ey * vy_px) / spd_px
                    lat_ms = (along_px / spd_px) * 1000.0
                    if -20.0 <= lat_ms <= 250.0:
                        lat_samples_ms.append(lat_ms)

                # Forward prediction accuracy at +25 ms and +50 ms lead (Stage 2 check)
                tvx = float(best_same.get("vx", 0.0))
                tvy = float(best_same.get("vy", 0.0))
                p25_err = None
                st25 = _interp_truth(by_code[cid], float(t_us + 25_000))
                if st25 is not None and st25["vis"] >= 0.5:
                    px25 = float(best_same["x"]) + tvx * 0.025
                    py25 = float(best_same["y"]) + tvy * 0.025
                    p25_err = math.hypot(px25 - st25["x"], py25 - st25["y"]) * DEG_PER_PX
                    pred25_errs_deg.append(p25_err)
                st50 = _interp_truth(by_code[cid], float(t_us + 50_000))
                if st50 is not None and st50["vis"] >= 0.5:
                    px50 = float(best_same.get("xp", float(best_same["x"]) + tvx * 0.05))
                    py50 = float(best_same.get("yp", float(best_same["y"]) + tvy * 0.05))
                    p50_err = math.hypot(px50 - st50["x"], py50 - st50["y"]) * DEG_PER_PX
                    pred50_errs_deg.append(p50_err)

                slew_bins.setdefault(sbin, []).append((True, p25_err))
            else:
                # Check if another code stole this isolated wingtip (ID swap)
                if (
                    best_any is not None
                    and best_any_d <= MATCH_TOL_PX
                    and best_any[1] != cid
                    and (best_any[1] not in vis_truth or math.hypot(
                        float(best_any[0]["x"]) - vis_truth[best_any[1]]["x"],
                        float(best_any[0]["y"]) - vis_truth[best_any[1]]["y"],
                    ) > MATCH_TOL_PX)
                ):
                    id_swaps += 1
                slew_bins.setdefault(sbin, []).append((False, None))

    # Flush any open unrecovered visible intervals at end of clip
    for cid in codes:
        if in_vis[cid] and entry_t_us[cid] is not None:
            never_rec += 1

    # Two-stage slew ceilings across populated 10 deg/s bins (require >= 3 ticks in bin)
    stage1_ceil = 0.0
    stage2_ceil = 0.0
    for sbin in sorted(slew_bins.keys()):
        samples = slew_bins[sbin]
        if len(samples) < 3:
            continue
        duty = sum(1 for ok, _ in samples if ok) / len(samples)
        if duty >= 0.90:
            stage1_ceil = max(stage1_ceil, float(sbin))
            p25s = [e for ok, e in samples if ok and e is not None]
            if p25s and _pct(p25s, 90) <= 2.0:
                stage2_ceil = max(stage2_ceil, float(sbin))

    return FilterBenchmarkResult(
        filter_family=filter_family,
        scenario_id=scenario_id,
        det_duty_le60m=(det_le60 / vis_le60) if vis_le60 else 0.0,
        det_duty_60_100m=(det_60_100 / vis_60_100) if vis_60_100 else 0.0,
        det_duty_overall=(det_all / vis_all) if vis_all else 0.0,
        reacq_p50_ms=_pct(reacq_ms_list, 50),
        reacq_p90_ms=_pct(reacq_ms_list, 90),
        reacq_max_ms=max(reacq_ms_list) if reacq_ms_list else 0.0,
        never_recovered=never_rec,
        false_track_rate=(false_ticks / len(records)) if records else 0.0,
        id_swaps=id_swaps,
        bearing_err_p50_deg=_pct(bear_errs_deg, 50),
        bearing_err_p90_deg=_pct(bear_errs_deg, 90),
        effective_latency_ms=_pct(lat_samples_ms, 50),
        pred_err_25ms_p50_deg=_pct(pred25_errs_deg, 50),
        pred_err_25ms_p90_deg=_pct(pred25_errs_deg, 90),
        pred_err_50ms_p50_deg=_pct(pred50_errs_deg, 50),
        pred_err_50ms_p90_deg=_pct(pred50_errs_deg, 90),
        slew_ceiling_stage1_lock_dps=stage1_ceil,
        slew_ceiling_stage2_pred_dps=stage2_ceil,
        ops_per_frame=ops_per_frame,
        wall_ms_per_frame=wall_ms_per_frame,
        ram_bytes_total=ram_bytes_total,
        sram_bytes_hot=sram_bytes_hot,
    )


def _run_c_binary_filter(
    binary: Path, ini_path: Path, bcnr_path: Path, n_frames: int
) -> tuple[list[dict], float]:
    t0 = time.perf_counter()
    out = subprocess.check_output(
        [
            str(binary),
            "--config",
            str(ini_path),
            "--source",
            f"replay:{bcnr_path}",
            "--emit",
            "json:-",
        ],
        text=True,
        stderr=subprocess.DEVNULL,
    )
    wall_ms = (time.perf_counter() - t0) * 1000.0 / max(1, n_frames)
    return parse_json_track_lines(out), wall_ms


def run_benchmark_manifest(
    manifest_path: str | Path,
    filters: list[str],
    out_json: str | Path,
    out_csv: str | Path,
) -> list[FilterBenchmarkResult]:
    manifest = read_versioned_json(manifest_path, expected_version=1)
    scenarios = manifest["scenarios"]
    results: list[FilterBenchmarkResult] = []

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for item in scenarios:
            sc = InjectedScenario(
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
            bcnr_p = tmp / f"{sc.scenario_id}.bcnr"
            truth_p = tmp / f"{sc.scenario_id}_truth.csv"
            info = run_injection(sc, bcnr_p, truth_p)
            _, truth_rows = read_versioned_csv(truth_p, expected_version=1)

            ego_map: dict[int, tuple[float, float, float]] = {}
            for tr in truth_rows:
                fidx = int(tr["frame_idx"])
                if fidx not in ego_map:
                    ego_map[fidx] = (
                        float(tr["ego_wx_dps"]),
                        float(tr["ego_wy_dps"]),
                        float(tr["ego_wz_dps"]),
                    )

            for flt in filters:
                if flt == "baseline_042":
                    bin_p = Path("/tmp/048-fixtures/beacon_trackd_042")
                    ini_p = Path("/tmp/048-fixtures/beacon-event-042-320x200.ini")
                    if not ini_p.exists():
                        ini_p = Path("/tmp/048-fixtures/beacon-event-042.ini")
                    recs, wall_ms = _run_c_binary_filter(bin_p, ini_p, bcnr_p, int(info["frames"]))
                    res = score_track_records(
                        truth_rows,
                        recs,
                        filter_family=flt,
                        scenario_id=sc.scenario_id,
                        ops_per_frame=320_000,
                        wall_ms_per_frame=wall_ms,
                        ram_bytes_total=1_200_000,
                        sram_bytes_hot=120_000,
                    )
                elif flt == "c11_048":
                    bin_p = REPO_ROOT / "build/firmware/beacon-receiver/beacon_trackd"
                    ini_p = REPO_ROOT / "firmware/beacon-receiver/beacon-320x200.ini"
                    recs, wall_ms = _run_c_binary_filter(bin_p, ini_p, bcnr_p, int(info["frames"]))
                    res = score_track_records(
                        truth_rows,
                        recs,
                        filter_family=flt,
                        scenario_id=sc.scenario_id,
                        ops_per_frame=280_000,
                        wall_ms_per_frame=wall_ms,
                        ram_bytes_total=4_750_000,
                        sram_bytes_hot=21_312,
                    )
                else:
                    out = run_filter_prototype(
                        flt,
                        bcnr_p,
                        chip_hz=sc.chip_hz,
                        ego_gyro_by_frame=ego_map if sc.ego_derot_hint else None,
                        codes_enabled=sc.codes_enabled,
                    )
                    res = score_track_records(
                        truth_rows,
                        out.records,
                        filter_family=flt,
                        scenario_id=sc.scenario_id,
                        ops_per_frame=out.ops_per_frame,
                        wall_ms_per_frame=out.wall_ms_per_frame,
                        ram_bytes_total=out.ram_bytes_total,
                        sram_bytes_hot=out.sram_bytes_hot,
                    )
                results.append(res)
                print(
                    f"[{flt:12s}] {sc.scenario_id:28s}  duty<=60={100*res.det_duty_le60m:5.1f}%  "
                    f"60-100={100*res.det_duty_60_100m:5.1f}%  all={100*res.det_duty_overall:5.1f}%  "
                    f"reacq50={res.reacq_p50_ms:5.0f}ms  swaps={res.id_swaps}  false={100*res.false_track_rate:4.1f}%  "
                    f"S1/S2={res.slew_ceiling_stage1_lock_dps:.0f}/{res.slew_ceiling_stage2_pred_dps:.0f}dps  "
                    f"p25={res.pred_err_25ms_p50_deg:.2f}deg"
                )

    rows_dict = [asdict(r) for r in results]
    write_versioned_json(out_json, {"results": rows_dict}, format_version=1)
    fieldnames = list(rows_dict[0].keys()) if rows_dict else []
    write_versioned_csv(out_csv, fieldnames, rows_dict, format_version=1)
    return results


def main() -> int:
    ap = argparse.ArgumentParser(description="048 US1 head-to-head filter benchmark harness")
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--filters", default="baseline_042,event_sync,beam_tbd,ego_beam_tbd")
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-csv", required=True)
    args = ap.parse_args()
    flts = [x.strip() for x in args.filters.split(",") if x.strip()]
    run_benchmark_manifest(args.manifest, flts, args.out_json, args.out_csv)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
