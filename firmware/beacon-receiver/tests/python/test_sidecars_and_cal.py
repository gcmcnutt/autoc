"""US3 Unit Tests for Sidecars & Lens Calibration LUT (048 T031)."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[4]
TOOLS_DIR = REPO_ROOT / "firmware/beacon-receiver/tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from calibrate_lens import build_radial_lut
from sidecar_io import read_versioned_csv, read_versioned_json, write_versioned_csv, write_versioned_json


class TestSidecarsAndCal(unittest.TestCase):
    def test_meta_and_thermal_sidecar_contracts(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)
            meta_p = p / "clip.meta.json"
            write_versioned_json(
                meta_p,
                {
                    "bcnr_file": "clip.bcnr",
                    "build_id": "a728731",
                    "config_hash": "deadbeef",
                    "sensor_mode": "640x400",
                    "output_mode": "320x200",
                    "start_wall_utc_ms": 1797919200123,
                    "ntp_synced": True,
                    "start_sensor_t_us": 1000000,
                    "tripod": {"lat_deg": 37.419, "lon_deg": -121.997, "alt_m": 4.2, "rough_az_deg": 180.0, "rough_el_deg": 45.0},
                    "offline_fit": None,
                },
                format_version=1,
            )
            loaded = read_versioned_json(meta_p, expected_version=1)
            self.assertEqual(loaded["tripod"]["rough_el_deg"], 45.0)
            self.assertIsNone(loaded["offline_fit"])

            th_p = p / "clip.thermal.csv"
            write_versioned_csv(
                th_p,
                ["t_wall_utc_ms", "t_mono_us", "soc_temp_c", "nvme_temp_c", "throttled_hex", "newly_throttled"],
                [
                    {"t_wall_utc_ms": 1000, "t_mono_us": 100, "soc_temp_c": 41.2, "nvme_temp_c": 35.0, "throttled_hex": "0x0", "newly_throttled": 0},
                    {"t_wall_utc_ms": 2000, "t_mono_us": 1100, "soc_temp_c": 81.0, "nvme_temp_c": 40.0, "throttled_hex": "0x50000", "newly_throttled": 1},
                ],
                format_version=1,
            )
            cols, rows = read_versioned_csv(th_p, expected_version=1)
            self.assertEqual(cols[-1], "newly_throttled")
            self.assertEqual(int(rows[1]["newly_throttled"]), 1)

    def test_radial_lut_is_monotone_and_accurate(self) -> None:
        lut = build_radial_lut(104.6, 104.5, [0.01, -0.002, 0.0, 0.0], r_max_px=160.0, n_entries=128)
        self.assertEqual(len(lut), 128)
        self.assertEqual(lut[0], 0.0)
        for i in range(1, len(lut)):
            self.assertGreaterEqual(lut[i], lut[i - 1])
        self.assertGreater(lut[-1], 65.0)


if __name__ == "__main__":
    unittest.main()
