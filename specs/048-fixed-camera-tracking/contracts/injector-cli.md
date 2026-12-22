# Contract: Synthetic Flight-Track Injector & Filter Benchmark CLI (`048` US1)

**Format Version:** `1` | **Constitution V & VII:** fail-loud on version mismatch or missing keys.

## 1. Injector CLI (`firmware/beacon-receiver/tools/sim_lab/inject_flight.py`)

Composites 1 or 2 Gold-31 coded beacons driven by an M1/M2 `.dmp.zst` trajectory **or** a real recorded
v9 flight log (`--flight-bin flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin --span 1`,
decoded via `src/analytics/flightlog_decode.py`) onto a real recorded `.bcnr` background clip (or a
calibrated synthetic sky noise floor when sweeping frame rates >288 fps), emitting a standard `.bcnr` v1
clip plus an exact per-frame truth CSV.

```bash
python3 firmware/beacon-receiver/tools/sim_lab/inject_flight.py \
  --dmp /tmp/autoc-dmp-cache/autoc-m1/<run>/gen9200.dmp.zst \
  --scenario 0 \
  --bg /data/rng71ft_c.bcnr \
  --camera-mode fixed_tripod \
  --tripod-pos 0,-35,25 --tripod-look 0,0,0 \
  --fps 288 --exposure-us 200 --flux-scale 1.2 \
  --codes 0,1 --chip-hz 120.75 --phase 11 --seed 42 \
  --out-bcnr /tmp/sim_m1_s0.bcnr \
  --out-truth /tmp/sim_m1_s0_truth.csv

# Or from a real v9 flight log (Flight 5 M1 / Flight 6 M2):
python3 firmware/beacon-receiver/tools/sim_lab/inject_flight.py \
  --flight-bin flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin \
  --span 1 --camera-mode chase_mounted \
  --bg /data/rng71ft_c.bcnr --fps 288 --exposure-us 200 \
  --out-bcnr /tmp/sim_f6_s1.bcnr --out-truth /tmp/sim_f6_s1_truth.csv
```

### Contract Guarantees
- **Determinism:** Identical CLI arguments + input files MUST produce byte-identical `.bcnr` and truth CSV outputs.
- **Output geometry:** Always emits `320×200` u8 frames (`stride = 320`) in standard `.bcnr` v1 format (downsampling `640×400` real backgrounds via 2×2 box average to match PiSP silicon downscaling).
- **Physical photometry & close-in saturation:** Beacon flux scales by `flux_scale * (exposure_us / 45.0) * (14.02 / range_m)^2 * emission_cube(aspect)` anchored to Field Session 1 (`85 ADU` 5×5 sum at `14.02 m` @ 50 mA / 45 µs), distributed with a sub-pixel Gaussian PSF (`sigma ≈ 0.55 px` on `320×200`, widening under high-flux bloom) and Poisson shot noise, clipped to `[0, 255]` so `~5–15 m` close passes under pinned `100–200 µs` skyward exposure explicitly test saturated dual-code decoding.
- **Dual-code geometry:** Code A (`0x6D45F2B1` / config `code_a_bits`) on left wingtip `(0, -0.386, 0)` body frame; Code B (`code_b_bits`) on right wingtip `(0, +0.386, 0)` body frame.
- **Chase ego-motion mode (`--camera-mode chase_mounted`):** Renders background shift/warp from chase angular velocity `(p, q, r)` and logs exact `ego_wx_dps, ego_wy_dps, ego_wz_dps` per frame in truth CSV for `049` preview studies.
- **Truth CSV header (v1):**
  `# format_version=1`
  `frame_idx,t_us,code_id,visible,x_m2,y_m2,vx_dps,vy_dps,range_m,sep_px,flux_adu,in_cdma_overlap,ego_wx_dps,ego_wy_dps,ego_wz_dps`

---

## 2. Filter Benchmark Harness (`firmware/beacon-receiver/tools/sim_lab/bench_filters.py`)

Runs the `042` baseline (`beacon_trackd`) and candidate filter families across a manifest of injected
scenarios and produces a unified comparison table (`JSON` + `CSV`).

```bash
python3 firmware/beacon-receiver/tools/sim_lab/bench_filters.py \
  --manifest specs/048-fixed-camera-tracking/sim-manifest.json \
  --filters baseline_042,event_sync,beam_tbd,ego_beam_tbd \
  --out-json specs/048-fixed-camera-tracking/results/filter_bench.json \
  --out-csv  specs/048-fixed-camera-tracking/results/filter_bench.csv
```

### Required Output Fields per `(filter, scenario)`
- `det_duty_le60m`, `det_duty_60_100m`, `det_duty_overall` (fraction of in-FOV ticks with on-beacon fix within `3.0 px` / `1.6°`)
- `reacq_p50_ms`, `reacq_p90_ms`, `reacq_max_ms`, `never_recovered` (measured from FOV re-entry or occlusion end to first confirmed fix)
- `false_track_rate` (fraction of emitted ticks with any confirmed track `>10 px` from all visible beacons)
- `id_swaps` (count of confirmed tracks reporting wrong `code_id` for their matched wingtip)
- `bearing_err_p50_deg`, `bearing_err_p90_deg`
- `effective_latency_ms` (measured temporal phase lag between truth trajectory and emitted `(x, y)`), `pred_err_25ms_p50_deg`, `pred_err_25ms_p90_deg`, `pred_err_50ms_p50_deg`, `pred_err_50ms_p90_deg` (evaluating 20 Hz delivered `x_pred, y_pred` against future truth at `25 ms` / `50 ms` lead, bridging Flight 6's `21.5 ms` Xiao loop budget)
- `slew_ceiling_stage1_lock_dps` (highest angular slew sustaining `≥90%` frame-rate lock duty & `<1%` false rate), `slew_ceiling_stage2_pred_dps` (highest angular slew additionally sustaining `p90 ≤ 2.0°` predicted-bearing error at effective capture-to-Xiao latency)
- `ops_per_frame`, `wall_ms_per_frame`, `ram_bytes_total`, `sram_bytes_hot` (explicit lightweight-hardware portability metrics)
