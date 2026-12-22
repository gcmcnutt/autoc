"""US1 Contract & Determinism Tests for the Flight-Track Injector (048 T009)."""

from __future__ import annotations

import filecmp
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
TOOLS_DIR = REPO_ROOT / "firmware/beacon-receiver/tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import read_versioned_csv, read_versioned_json, write_versioned_json
from sim_lab.bcnr_io import BcnrHeader, BcnrWriter, iter_bcnr_frames, read_bcnr_header


def _make_synthetic_bg(path: Path, w: int = 320, h: int = 200, n_frames: int = 120, val: int = 0) -> None:
    hdr = BcnrHeader(width=w, height=h, nominal_fps=288, start_t_us=1_000_000)
    with BcnrWriter(path, hdr) as wr:
        img = np.full((h, w), val, dtype=np.uint8)
        for i in range(n_frames):
            wr.write_frame(img, seq=i, t_us=1_000_000 + i * 3472, exposure_us=150)


class TestSimLabInjector(unittest.TestCase):
    def test_sidecar_version_fail_loud(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.json"
            write_versioned_json(p, {"foo": 1}, format_version=99)
            with self.assertRaisesRegex(ValueError, "99.*1"):
                read_versioned_json(p, expected_version=1)

    def test_injector_determinism_and_truth_schema(self) -> None:
        from sim_lab.inject_flight import InjectedScenario, run_injection

        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            bg = tmp / "bg.bcnr"
            _make_synthetic_bg(bg, w=320, h=200, n_frames=160, val=0)
            f6_bin = REPO_ROOT / "flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin"
            self.assertTrue(f6_bin.exists(), "Flight 6 v9 binary log missing")

            sc = InjectedScenario(
                format_version=1,
                scenario_id="test_f6_tripod_det",
                background_bcnr=str(bg),
                source_dmp=None,
                source_flight_bin=str(f6_bin),
                span_or_scenario_index=1,
                camera_mode="FIXED_TRIPOD",
                tripod_pos_ned_m=(0.0, 0.0, 30.0),
                tripod_look_ned_m=(0.0, 0.0, 0.0),
                fps=288.0,
                exposure_us=150.0,
                emitter_flux_scale=1.2,
                codes_enabled=(0, 1),
                ego_derot_hint=False,
                seed=42,
                max_duration_s=0.5,
            )

            out1_bcnr, out1_csv = tmp / "a.bcnr", tmp / "a_truth.csv"
            out2_bcnr, out2_csv = tmp / "b.bcnr", tmp / "b_truth.csv"
            run_injection(sc, out1_bcnr, out1_csv)
            run_injection(sc, out2_bcnr, out2_csv)

            self.assertTrue(filecmp.cmp(out1_bcnr, out2_bcnr, shallow=False))
            self.assertTrue(filecmp.cmp(out1_csv, out2_csv, shallow=False))

            hdr = read_bcnr_header(out1_bcnr)
            self.assertEqual((hdr.width, hdr.height), (320, 200))

            cols, rows = read_versioned_csv(out1_csv, expected_version=1)
            expected_cols = [
                "frame_idx", "t_us", "code_id", "visible", "x_m2", "y_m2",
                "vx_dps", "vy_dps", "range_m", "sep_px", "flux_adu",
                "in_cdma_overlap", "ego_wx_dps", "ego_wy_dps", "ego_wz_dps",
            ]
            self.assertEqual(cols, expected_cols)
            self.assertGreater(len(rows), 100)
            self.assertEqual({int(r["code_id"]) for r in rows}, {0, 1})

    def test_injector_close_range_saturation_and_blooming(self) -> None:
        from sim_lab.inject_flight import InjectedScenario, run_injection

        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            bg = tmp / "bg.bcnr"
            _make_synthetic_bg(bg, w=320, h=200, n_frames=100, val=0)
            f6_bin = REPO_ROOT / "flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin"
            sc = InjectedScenario(
                format_version=1,
                scenario_id="test_close_sat",
                background_bcnr=str(bg),
                source_dmp=None,
                source_flight_bin=str(f6_bin),
                span_or_scenario_index=1,
                camera_mode="FIXED_TRIPOD",
                tripod_pos_ned_m=(0.0, 0.0, 10.0),
                tripod_look_ned_m=(0.0, 0.0, 0.0),
                fps=288.0,
                exposure_us=150.0,
                emitter_flux_scale=1.2,
                codes_enabled=(0, 1),
                ego_derot_hint=False,
                seed=7,
                max_duration_s=0.3,
            )
            out_bcnr, out_csv = tmp / "sat.bcnr", tmp / "sat_truth.csv"
            run_injection(sc, out_bcnr, out_csv)

            peaks = [int(img.max()) for _, _, img in iter_bcnr_frames(out_bcnr)]
            self.assertEqual(max(peaks), 255)
            self.assertLess(min(peaks), 255)


if __name__ == "__main__":
    unittest.main()
