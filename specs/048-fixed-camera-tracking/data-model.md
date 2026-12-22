# Data Model: 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink

**Date:** 2026-12-21 | **Spec:** [spec.md](spec.md) | **Research:** [research.md](research.md)

All new on-disk artifacts carry explicit `format_version` fields with fail-loud readers (Constitution V).
All new receiver core structs remain zero-dependency C11, fixed-size (no heap allocation after `open`),
and fixed-point integer in hot paths. Existing `.bcnr` v1 and `.bcn1` v1 binary wire formats remain
unchanged so all archived `042` clips and golden vectors continue to work cleanly.

---

## 1. Core Receiver Entities (`firmware/beacon-receiver/src/core/`)

### `GlobalClock` (Receiver-Global Timing & Phase State — FR-006)
Promotes the T083 emitter-period estimator in `Engine` to a first-class temporal state machine shared by
all acquisition passes and track slots.

| Field | Type | Unit / Meaning |
|---|---|---|
| `state` | `uint8_t` | `CLK_UNSYNCED (0)`, `CLK_PHASE_LOCKED (1)`, `CLK_RATE_LOCKED (2)` |
| `epoch_us` | `uint64_t` | Reference monotonic sensor timestamp (µs) |
| `chip_hz_q8` | `uint32_t` | Estimated emitter chip rate (Hz × 256; nominal `120.75 * 256`) |
| `chip_phase` | `uint8_t` | Global absolute Gold-31 chip phase `0..30` (`0xFF` = unknown) |
| `last_sync_us` | `uint64_t` | Timestamp of last confirmed high-`q` phase witness (µs) |
| `holdover_max_us` | `uint64_t` | Configured max blind holdover before reverting to `CLK_UNSYNCED` |
| `rate_acc_chips` | `int32_t` | Accumulated wrapped phase steps in current T083 estimation window |
| `rate_obs` | `uint16_t` | Valid witness ticks in current window |

**State Transitions:**
- `CLK_UNSYNCED → CLK_PHASE_LOCKED`: First confirmed track locks `chip_phase` (`q >= q_fix`).
- `CLK_PHASE_LOCKED → CLK_RATE_LOCKED`: T083 window completes with `|drift| <= deadband` (or after first converged rate correction).
- `CLK_PHASE_LOCKED / CLK_RATE_LOCKED → CLK_UNSYNCED`: `(now_us - last_sync_us) > holdover_max_us` OR sustained confirmed-track phase disagreement.

### `DiffEvent` & `EventRing` (Every-Frame `320×200` Differential Front End — FR-005, FR-007)
Lightweight, MCU-portable sparse representation of per-frame temporal changes (`cur - prev`) above a
locally tracked noise floor.

| Field | Type | Unit / Meaning |
|---|---|---|
| `x`, `y` | `uint16_t` (or `uint8_t`/`uint16_t` packed) | `320×200` pixel coordinate |
| `delta` | `int16_t` | Signed frame-to-frame luminance delta (`cur - prev`, saturating) |
| `t_us` | `uint64_t` | Per-frame monotonic timestamp (stored once per ring slot, not per event) |
| `local_floor_q8` | `uint16_t` | Per-tile (`16×10` grid of `20×20` px tiles) slew-limited noise floor |

**Memory Bounds:**
- Sparse ring: `74 frames × 64 max events/frame × 4 B` = **`18.5 KB`** (on-chip SRAM friendly).
- Optional dense ring (`320×200` u8 frames for weak sub-threshold integration at 100 m): `74 × 64,000 B` = **`4.52 MB`** (Pi 5 / CM5 / PSRAM).

### `BeamHypothesis` (Many-Candidate Track-Before-Detect Search — FR-004, FR-007)
Evaluated per tick for **each unacquired code identity** (Code A and/or Code B independently), or for
high-slew recovery of a HOLD track.

| Field | Type | Unit / Meaning |
|---|---|---|
| `code_id` | `uint8_t` | `0` = Code A (PORT/red), `1` = Code B (STARBOARD/green) |
| `x_q8`, `y_q8` | `int32_t` | Endpoint position on M2 `320×200` centre-origin grid (q8 px) |
| `vx_q8`, `vy_q8` | `int32_t` | Velocity hypothesis (M2 px/s q8, covering `±vmax` at step `vstep`) |
| `phase` | `uint8_t` | Tested Gold-31 phase (`GlobalClock.chip_phase` if synced; `0..30` if cold) |
| `q_q8` | `uint16_t` | Normalized correlation quality `|corr|*256 / energy` |
| `energy` | `int64_t` | Along-trail temporal/differential energy (guard against flat noise) |

**Validation & Dual-Code Rules:**
- **Always-on dual-code acquisition:** Acquisition runs whenever *any* enabled code (`code_mask & (1 << code_id)`) has no `CONFIRMED` precision track — never gated on `!have_confirmed`.
- **Per-code clash suppression:** Spatial deduplication (`dx, dy < 8 px`) checks only tracks of the **same `code_id`**, so Code A and Code B can acquire and track at the exact same pixel during 25–100 m shared-pixel CDMA overlap.
- **Weak-but-located scale-ladder rule (FR-008 / T084):** Scale widening is gated on **high localization uncertainty (`cep_q8 > widen_cep_q8`) or consecutive missed fixes**, NOT on low `q_q8` alone — a weak track with tight `cep` holds its narrow aperture and extends `t_int_chips` (31 → 62 → 124).

---

## 2. Offline Simulation & Injection Entities (`tools/sim_lab/`)

### `InjectedScenario` (FR-001, FR-002)
Deterministic test scenario compositing 1–2 Gold-31 beacons along an M1/M2 trajectory onto a real
recorded `.bcnr` background clip.

| Field | Type | Description |
|---|---|---|
| `format_version` | `int` | `1` (fail-loud on mismatch) |
| `scenario_id` | `string` | Unique scenario label (e.g. `m1_s00_tripod35m_sky_288fps`) |
| `background_bcnr` | `string` | Path to real recorded `.bcnr` background clip |
| `source_dmp` | `string` | Path to M1/M2 `.dmp.zst` (or extracted `.srctraj.zst`) + `scenario_index` (nullable when `source_flight_bin` is set) |
| `source_flight_bin` | `string` | Path to real recorded v9 flight log (`flight_log_*.bin`) + `span_id` (nullable when `source_dmp` is set) |
| `camera_mode` | `enum` | `FIXED_TRIPOD` or `CHASE_MOUNTED` |
| `tripod_pos_ned_m` | `float[3]` | Virtual tripod position in arena NED frame (for `FIXED_TRIPOD`) |
| `tripod_look_ned_m` | `float[3]` | Virtual tripod aim point in arena NED frame |
| `fps` | `float` | Simulated capture frame rate (`288.0`, `588.0`, etc.) |
| `exposure_us` | `float` | Simulated shutter (`45.0`, `200.0`, etc.; scales flux & optional cap at high fps) |
| `emitter_flux_scale` | `float` | Multiplier relative to Field Session 1 anchor (`1.2` = 300 mA 1-die/face) |
| `codes_enabled` | `list[int]` | `[0, 1]` (Code A + Code B on wingtips `±0.386 m` body Y) |
| `ego_derot_hint` | `bool` | Whether exact/noisy chase angular rate is supplied to the filter (`049` preview) |
| `seed` | `uint32_t` | Deterministic PRNG seed for photon shot/read noise |

### `InjectedTruthRow` (Per-Frame Ground Truth CSV)
Columns: `frame_idx, t_us, code_id, visible, x_m2, y_m2, vx_dps, vy_dps, range_m, sep_px, flux_adu, in_cdma_overlap, ego_wx_dps, ego_wy_dps, ego_wz_dps`.

### `FilterBenchmarkResult` (FR-003)
JSON/CSV summary per `(filter_family, scenario_id)` recording:
- `det_duty_le60m`, `det_duty_60_100m`, `det_duty_overall`
- `reacq_p50_ms`, `reacq_p90_ms`, `reacq_max_ms`, `never_recovered`
- `false_track_rate`, `id_swaps`
- `bearing_err_p50_deg`, `bearing_err_p90_deg`
- `effective_latency_ms`, `pred_err_25ms_p50_deg`, `pred_err_25ms_p90_deg`, `pred_err_50ms_p50_deg`, `pred_err_50ms_p90_deg`
- `slew_ceiling_stage1_lock_dps`, `slew_ceiling_stage2_pred_dps`
- `ops_per_frame`, `wall_ms_per_frame`, `ram_bytes_total`, `sram_bytes_hot`

---

## 3. Field Ops, Calibration & M2 Handoff Sidecars

### `RecordingMetaSidecar` (`<clip>.meta.json`, `format_version: 1` — FR-015)
Written at recording start without altering `.bcnr` v1 (canonical JSON structure in `contracts/sidecar-schemas.md` §1):
- `format_version`: `1`
- `bcnr_file`, `build_id`, `config_hash`, `sensor_mode`, `output_mode`
- `start_wall_utc_ms` (`int64`, NTP-synced UTC epoch ms), `ntp_synced` (`bool`), `start_sensor_t_us` (`uint64`)
- `tripod.lat_deg`, `tripod.lon_deg`, `tripod.alt_m`, `tripod.rough_az_deg`, `tripod.rough_el_deg`
- `offline_fit.flight_log` (matched INAV blackbox CSV or Xiao v9 `.bin`), `offline_fit.clock_offset_ms`, `offline_fit.cam_quat_ned`, `offline_fit.fit_rms_deg`, `offline_fit.n_fit_samples` (populated offline by `tripod_align.py`; `null` at record time).

### `ThermalLogRow` (`<clip>.thermal.csv`, `format_version: 1` — FR-014)
1 Hz sidecar logged by `beacon_record` / `beacon_trackd` (canonical CSV in `contracts/sidecar-schemas.md` §2):
- `t_wall_utc_ms, t_mono_us, soc_temp_c, nvme_temp_c, throttled_hex, newly_throttled`

### `LensCalibration` (`lens_cal_v1.json`, `format_version: 1` — FR-012)
Canonical JSON structure in `contracts/sidecar-schemas.md` §3:
- `format_version`: `1`, `lens_id`, `image_w`, `image_h`, `model`: `"equidistant_fisheye"`
- `cx_px`, `cy_px`, `fx_px`, `fy_px`, `k` (4-element distortion vector `[k1, k2, k3, k4]`), `max_half_angle_deg`, `reproj_rms_px`
- `radial_lut_r_max_px`, `radial_lut_theta_deg` (128 monotone `r_px → theta_deg` LUT entries; used by offline `tripod_align.py`/`score_field.py` in `048`).

### `M2CalibrationHandoff` (`m2_calib_v1.json`, `format_version: 1` — FR-016)
Maps measured `048` sim + tripod field envelopes directly onto `autoc`'s `SignalConfig` + `SignalLayerConfig` (`L1–L4`), plus measured physical camera/beacon mounts for post-`047` Flight Log v10 (canonical JSON structure in `contracts/sidecar-schemas.md` §4):
- `format_version`: `1`, `source_campaign`
- `camera_config.pixels_h`, `camera_config.pixels_v`, `camera_config.deg_per_px`, `camera_config.max_half_angle_deg`, `camera_config.mount_offset_body_m`, `camera_config.mount_orientation_body_quat`
- `beacon_config.left_mount_body_m`, `beacon_config.right_mount_body_m`
- `latency_budget.camera_capture_to_emit_ms_p50`, `latency_budget.camera_capture_to_emit_ms_p95`, `latency_budget.pred_err_25ms_p50_deg`, `latency_budget.pred_err_50ms_p50_deg`, `latency_budget.xiao_loop_flight6_mean_ms`
- `signal_layers.detection_range_m_sky`, `signal_layers.detection_range_m_ground`, `signal_layers.q_fix_threshold`, `signal_layers.cold_acq_ms_p50`, `signal_layers.warm_relock_ms_p50`, `signal_layers.rate_knee_dps_fixed_288fps`, `signal_layers.rate_max_dps_fixed_288fps`, `signal_layers.rate_knee_dps_ego_derot_288fps`, `signal_layers.rate_knee_dps_projected_588fps`, `signal_layers.terrain_penalty_db`, `signal_layers.cdma_penalty_db`
