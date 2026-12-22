"""US4 Unit Tests for Tripod 3-DOF Alignment & Field Envelope Scorer (048 T040)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
TOOLS_DIR = REPO_ROOT / "firmware/beacon-receiver/tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from score_field import score_field_campaign
from sidecar_io import read_versioned_json, write_versioned_csv
from sim_lab.inject_flight import TRUTH_COLUMNS
from sim_lab.trajectories import look_at_camera_R, project_point_equidistant
from tripod_align import R_to_quat_wxyz, m2_px_to_cam_unit, solve_alignment_and_clock


class TestFieldTools(unittest.TestCase):
    def test_tripod_3dof_pointing_and_clock_offset_recovery(self) -> None:
        # True upward-tilted tripod looking at (30, 10, -40) with +27 ms true clock offset
        cam_pos = np.zeros(3)
        R_true = look_at_camera_R(cam_pos, np.array([30.0, 10.0, -40.0]))
        true_off_ms = 27.0

        ft = np.linspace(0.0, 4000.0, 81)  # 20 Hz over 4 s
        fpos = np.column_stack([
            20.0 + 10.0 * np.sin(ft * 0.0015),
            -15.0 + 30.0 * (ft / 4000.0),
            -35.0 - 8.0 * np.cos(ft * 0.0012),
        ])

        trk_t, trk_rays = [], []
        for k in range(5, 75, 2):
            t_cam = ft[k] - true_off_ms
            vis, xm2, ym2, _ = project_point_equidistant(fpos[k], cam_pos, R_true)
            if vis:
                trk_t.append(t_cam)
                trk_rays.append(m2_px_to_cam_unit(xm2, ym2))

        R_est, off_est, rms_deg = solve_alignment_and_clock(
            np.array(trk_t), np.array(trk_rays), ft, fpos
        )
        self.assertLess(rms_deg, 0.5)
        self.assertAlmostEqual(off_est, true_off_ms, delta=5.0)
        # Angular error between true and recovered camera axes < 0.5 deg
        ang_err = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (float(np.trace(R_true.T @ R_est)) - 1.0)))))
        self.assertLess(ang_err, 0.5)
        q = R_to_quat_wxyz(R_est)
        self.assertAlmostEqual(sum(v * v for v in q), 1.0, places=5)

    def test_score_field_emits_valid_m2_calib_v1(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)
            truth_p = p / "truth.csv"
            track_p = p / "track.jsonl"
            rep_p = p / "report.md"
            cal_p = p / "m2_calib_v1.json"

            rows = []
            lines = []
            for k in range(20):
                t_us = 1_000_000 + k * 50_000
                rows.append({
                    "frame_idx": k, "t_us": t_us, "code_id": 0, "visible": 1,
                    "x_m2": "10.0", "y_m2": "-5.0", "vx_dps": "10.0", "vy_dps": "0.0",
                    "range_m": "45.0", "sep_px": "1.2", "flux_adu": "30.0", "in_cdma_overlap": 1,
                    "ego_wx_dps": "0.0", "ego_wy_dps": "0.0", "ego_wz_dps": "0.0",
                })
                lines.append(json.dumps({
                    "t_us": t_us, "tick": k,
                    "tracks": [{"code": "A", "code_id": 0, "x": 10.0, "y": -5.0, "vx": 18.0, "vy": 0.0, "xp": 10.9, "yp": -5.0, "q": 0.95, "flags": 0x43}],
                }))
            write_versioned_csv(truth_p, TRUTH_COLUMNS, rows, format_version=1)
            track_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

            res, _ = score_field_campaign(track_p, truth_p, rep_p, cal_p)
            self.assertAlmostEqual(res.det_duty_le60m, 1.0)
            self.assertEqual(res.id_swaps, 0)
            cal = read_versioned_json(cal_p, expected_version=1)
            self.assertEqual(cal["beacon_config"]["left_mount_body_m"], [0.0, -0.386, 0.0])
            self.assertEqual(cal["camera_config"]["pixels_h"], 320)
            self.assertTrue(rep_p.exists())


if __name__ == "__main__":
    unittest.main()
