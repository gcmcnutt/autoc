"""US1 Unit Tests for Filter Benchmark Scorer (048 T010)."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest

REPO_ROOT = Path(__file__).resolve().parents[4]
TOOLS_DIR = REPO_ROOT / "firmware/beacon-receiver/tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))


class TestBenchScorer(unittest.TestCase):
    def test_scorer_two_stage_slew_latency_and_id_swaps(self) -> None:
        from sim_lab.bench_filters import score_track_records

        truth_rows = []
        for k in range(40):
            t_us = 1_000_000 + k * 50_000
            vis = 0 if (15 <= k < 20) else 1
            x = -20.0 + k * 1.0  # 20 px/s = 10.96 deg/s
            truth_rows.append(
                {
                    "frame_idx": str(k * 14),
                    "t_us": str(t_us),
                    "code_id": "0",
                    "visible": str(vis),
                    "x_m2": f"{x:.3f}",
                    "y_m2": "0.000",
                    "vx_dps": "10.96",
                    "vy_dps": "0.0",
                    "range_m": "40.0",
                    "sep_px": "1.5",
                    "flux_adu": "40.0",
                    "in_cdma_overlap": "1",
                    "ego_wx_dps": "0.0",
                    "ego_wy_dps": "0.0",
                    "ego_wz_dps": "0.0",
                }
            )

        records = []
        for k in range(40):
            t_us = 1_000_000 + k * 50_000
            x_true = -20.0 + k * 1.0
            tracks = []
            if k < 15 or k >= 22:
                cid = 1 if k == 5 else 0
                x_meas = x_true - 0.5  # 25 ms effective lag
                vx = 20.0
                tracks.append(
                    {
                        "code": "A" if cid == 0 else "B",
                        "code_id": cid,
                        "x": x_meas,
                        "y": 0.0,
                        "vx": vx,
                        "vy": 0.0,
                        "xp": x_meas + vx * 0.05,
                        "yp": 0.0,
                        "q": 0.95,
                        "flags": 0x43,
                    }
                )
            elif k == 17:
                tracks.append(
                    {
                        "code": "A",
                        "code_id": 0,
                        "x": 80.0,
                        "y": 50.0,
                        "vx": 0.0,
                        "vy": 0.0,
                        "xp": 80.0,
                        "yp": 50.0,
                        "q": 0.85,
                        "flags": 0x43,
                    }
                )
            records.append({"t_us": t_us, "tick": k, "tracks": tracks})

        res = score_track_records(
            truth_rows,
            records,
            ops_per_frame=50_000,
            wall_ms_per_frame=0.5,
            ram_bytes_total=65_536,
            sram_bytes_hot=18_944,
        )
        self.assertAlmostEqual(res.det_duty_le60m, 32 / 35, delta=0.04)
        self.assertEqual(res.id_swaps, 1)
        self.assertAlmostEqual(res.false_track_rate, 1 / 40, places=6)
        self.assertAlmostEqual(res.reacq_p50_ms, 50.0, delta=1.0)  # median of [0 ms cold, 100 ms warm]
        self.assertAlmostEqual(res.reacq_max_ms, 100.0, delta=1.0)
        self.assertAlmostEqual(res.effective_latency_ms, 25.0, delta=5.0)
        self.assertLess(res.pred_err_25ms_p50_deg, 0.3)
        self.assertLess(res.pred_err_50ms_p50_deg, 0.5)
        self.assertGreaterEqual(res.slew_ceiling_stage1_lock_dps, 10.0)
        self.assertGreaterEqual(res.slew_ceiling_stage2_pred_dps, 10.0)


if __name__ == "__main__":
    unittest.main()
