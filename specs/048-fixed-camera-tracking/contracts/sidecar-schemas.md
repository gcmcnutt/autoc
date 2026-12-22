# Contract: Versioned Sidecar Schemas (`048` US3 & US4)

**Constitution V:** Every sidecar file embeds an explicit `format_version = 1`. Readers MUST verify
`format_version == 1` and fail loudly naming both expected and actual versions on mismatch. Existing
binary `.bcnr` v1 and `.bcn1` v1 formats are untouched.

---

## 1. Recording Metadata Sidecar (`<clip>.meta.json`)

Written automatically by `beacon_record` / `beacon_trackd --record` at capture start (alongside `<clip>.bcnr`):

```json
{
  "format_version": 1,
  "bcnr_file": "field2_pass01.bcnr",
  "build_id": "a978853d5cf16f51",
  "config_hash": "74f6a82693b89be8",
  "sensor_mode": "640x400",
  "output_mode": "320x200",
  "start_wall_utc_ms": 1797919200123,
  "ntp_synced": true,
  "start_sensor_t_us": 159768770,
  "tripod": {
    "lat_deg": 37.419200,
    "lon_deg": -121.997100,
    "alt_m": 4.2,
    "rough_az_deg": 180.0,
    "rough_el_deg": 45.0
  },
  "offline_fit": null
}
```

After offline alignment (`tools/tripod_align.py`), `offline_fit` is populated with:
`{ "flight_log": "...", "clock_offset_ms": 12.4, "cam_quat_ned": [w, x, y, z], "fit_rms_deg": 0.65, "n_fit_samples": 180 }`.

---

## 2. Host Thermal & Undervoltage Sidecar (`<clip>.thermal.csv`, FR-014)

Logged at ~1 Hz during capture/tracking. State transitions on `throttled_hex` (any new bit set vs previous
sample) also print an immediate `WARNING: thermal/throttle state changed` line to `stderr`.

```csv
# format_version=1
t_wall_utc_ms,t_mono_us,soc_temp_c,nvme_temp_c,throttled_hex,newly_throttled
1797919200500,160268770,41.1,36.0,0x0,0
1797919201500,161268770,41.6,36.2,0x0,0
```

- `soc_temp_c`: `/sys/class/thermal/thermal_zone0/temp` ÷ 1000.0 (fallback `vcgencmd measure_temp`).
- `nvme_temp_c`: `/sys/class/hwmon/*/temp1_input` for `nvme` (`-1.0` if absent).
- `throttled_hex`: sticky hex mask from `vcgencmd get_throttled` (`0x0` = healthy).

---

## 3. Wide-Angle Lens Calibration (`lens_cal_v1.json`, FR-012 / T075)

Produced by `tools/calibrate_lens.py` from checkerboard captures (`targets/checkerboard_8x11sq_20mm_inner7x10.png`):

```json
{
  "format_version": 1,
  "lens_id": "1.26mm_m12_ov9281_850nm",
  "image_w": 320,
  "image_h": 200,
  "model": "equidistant_fisheye",
  "cx_px": 160.2,
  "cy_px": 99.8,
  "fx_px": 104.6,
  "fy_px": 104.5,
  "k": [0.012, -0.004, 0.001, 0.0],
  "max_half_angle_deg": 73.5,
  "reproj_rms_px": 0.21,
  "radial_lut_r_max_px": 160.0,
  "radial_lut_theta_deg": [0.0, "... 128 monotone values ..."]
}
```

---

## 4. M2 Perception Realism Calibration Handoff (`m2_calib_v1.json`, FR-016)

Consumed by M2 `autoc-basic-m2.ini` (`REALISTIC` mode, L1–L4) and documented in `048/outcome.md`:

```json
{
  "format_version": 1,
  "source_campaign": "048-fixed-camera-tracking",
  "camera_config": {
    "pixels_h": 320,
    "pixels_v": 200,
    "deg_per_px": 0.548,
    "max_half_angle_deg": 73.5,
    "mount_offset_body_m": [0.0, 0.0, 0.0],
    "mount_orientation_body_quat": [1.0, 0.0, 0.0, 0.0]
  },
  "beacon_config": {
    "left_mount_body_m": [0.0, -0.386, 0.0],
    "right_mount_body_m": [0.0, 0.386, 0.0],
    "note": "Measured physical wingtip mount coordinates for post-047 Flight Log v10 self-containment"
  },
  "latency_budget": {
    "camera_capture_to_emit_ms_p50": 15.0,
    "camera_capture_to_emit_ms_p95": 25.0,
    "pred_err_25ms_p50_deg": 0.4,
    "pred_err_50ms_p50_deg": 1.5,
    "xiao_loop_flight6_mean_ms": 21.5
  },
  "signal_layers": {
    "detection_range_m_sky": 100.0,
    "detection_range_m_ground": 37.0,
    "q_fix_threshold": 0.75,
    "cold_acq_ms_p50": 350.0,
    "warm_relock_ms_p50": 100.0,
    "rate_knee_dps_fixed_288fps": 45.0,
    "rate_max_dps_fixed_288fps": 75.0,
    "rate_knee_dps_ego_derot_288fps": 40.0,
    "rate_knee_dps_projected_588fps": 90.0,
    "terrain_penalty_db": 12.0,
    "cdma_penalty_db": 3.0
  }
}
```
