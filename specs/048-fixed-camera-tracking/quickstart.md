# Quickstart Validation Guide: 048 Fixed-Camera Ground-to-Air Tracking (100 m)

End-to-end validation steps for all four user stories. For bench hardware safety guardrails, load
`.agents/skills/beacon-bench/SKILL.md` first.

---

## 1. US1 — Real-Flight-Track Simulation & Filter Lab (Offline, Dev Box)

**Prerequisites:** Built `./build/dmp-dump`, `./build/firmware/beacon-receiver/beacon_trackd`, cached `047`
M1/M2 `.dmp.zst` in `/tmp/autoc-dmp-cache`, and outdoor background clips pulled from `beaconpi5:/data`.

```bash
# 1. Generate deterministic dual-code injected clip from a real 047 M1 flight (offset 35 m tripod)
python3 firmware/beacon-receiver/tools/sim_lab/inject_flight.py \
  --dmp /tmp/autoc-dmp-cache/autoc-m1/autoc-9223370239304048180-2026-12-17T23:38:47.627Z/gen9200.dmp.zst \
  --scenario 0 --bg /tmp/rng71ft_c.bcnr \
  --camera-mode fixed_tripod --tripod-pos 0,-35,25 --tripod-look 0,0,0 \
  --fps 288 --exposure-us 200 --flux-scale 1.2 --codes 0,1 --seed 42 \
  --out-bcnr /tmp/sim_m1_s0.bcnr --out-truth /tmp/sim_m1_s0_truth.csv

# 2. Verify bit-exact determinism (generate twice and cmp)
# 3. Run head-to-head filter benchmark across manifest (fixed-tripod + M2 chase ego + 288 vs 588 fps)
python3 firmware/beacon-receiver/tools/sim_lab/bench_filters.py \
  --manifest specs/048-fixed-camera-tracking/sim-manifest.json \
  --filters baseline_042,event_sync,beam_tbd,ego_beam_tbd \
  --out-json specs/048-fixed-camera-tracking/results/filter_bench.json \
  --out-csv  specs/048-fixed-camera-tracking/results/filter_bench.csv
```
**Expected outcome:** Quantitative comparison table showing detection duty (`≤60 m` & `60–100 m`),
reacquisition `p50/p90`, false-track rate, dual-code ID swaps (`0`), and per-frame ops/RAM footprint
across all 4 filter families.

---

## 2. US2 — Rethought C11 Receiver Core & Regression Gate (Dev Box + Pi 5)

```bash
# Dev box clean build & full test suite (includes new test_acquire + dual-code + T084 tests)
cmake --build build --target beacon_core beacon_tools beacon_tests beacon_trackd -j$(nproc)
ctest --test-dir build -R beacon --output-on-failure

# Automated regression entry point (T068: unit + equivalence + golden + pend4 zero-regression)
python3 firmware/beacon-receiver/tools/regression.py

# Sync to beaconpi5 and clean-rebuild with libcamera 0.8 (C++20)
PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go
ssh pi@10.42.0.153 'cmake --build ~/autoc-beacon/build -j4 && ctest --test-dir ~/autoc-beacon/build --output-on-failure'
```
**Expected outcome:** 100% CTest pass on both dev box and Pi 5; `pend4` zero regression (`≥4,277`
on-beacon fixes, `0.0%` false, `100%` ≥8 °/s decode, `100%` relock); PiSP `640×400 → 320×200` live capture
runs at `~288 fps` with `0` drops and `<0.1%` deadline misses.

---

## 3. US3 — Tabletop Bench Pre-Work (`beacon-bench` Skill Required)

1. **Lens calibration (`T075`):** Capture `targets/checkerboard_8x11sq_20mm_inner7x10.png` across the
   147° cone on `beaconpi5`, run `tools/calibrate_lens.py` → `lens_cal_v1.json` (`reproj_rms_px < 0.5`).
2. **Static UART on/off gating & phase-immune weak-SNR ladder:** Verify PSU (`4.200 V`), toggle emitter `'D' 31` ↔ `'R'` at varied blind durations (`0.3 s`–`65 s`) + `'F'` skew to verify `GlobalClock` phase capture and warm re-entry; step OV9281 camera `exposure_us` down (and/or add ND attenuation / indoor hallway range) to `Δ ≈ 2–10 ADU` (`100 m`-equivalent flux, avoiding `'P'` pulse-width shutter-beating per `firmware/beacon-pod/src/main.c:L17-24`), plus verify close-in saturation under `150–200 µs` exposure.
3. **Live pendulum enhancement gate:** Mount beacon on the pendulum stand, stream live `320×200` through `ascii_scope.py`, record a `320×200` pendulum benchmark clip, and verify reacquisition & occlusion relock beat the prior `042` `pend4` baseline.
3. **Real-mirror multipath (`T055`):** Place a mirror beside the bench beacon, record `.bcnr`, verify primary
   keeps `CONFIRMED` and reflection is flagged `MULTIPATH_SUSPECT`.
4. **Clutter false-alarm (`T058`) & Two-code near-far (`T054`/`T057`):** Slew over cluttered room (`<1%`
   false tracks); once Code A emitter arrives, verify simultaneous Code A + Code B lock with `0` swaps.
5. **Thermal/throttle sidecar (`FR-014`):** Run 5 min continuous capture on `beaconpi5`, verify
   `<clip>.thermal.csv` logs 1 Hz SoC/NVMe temps and `throttled_hex == 0x0`.

---

## 4. US4 — Fixed-Tripod Ground-to-Air Field Campaign (100 m)

1. **Field pre-flight:** Re-enable `GregPhone` hotspot (`sudo nmcli con mod GregPhone connection.autoconnect yes`),
   verify `timedatectl` shows `System clock synchronized: yes` (NTP UTC), record tripod GPS + rough az/el.
2. **Sortie execution:** Mount `beaconpi5` on tripod tilted ~30–45° skyward; fly instrumented craft carrying
   **both** Code A + Code B 300 mA wingtip beacons on intentional passes across the FOV at varied headings,
   bank angles, and ranges from `15 m` out to `100 m`. Record continuous `320×200` `.bcnr` + `.meta.json`
   + `.thermal.csv` to NVMe `/data`.
3. **Offline alignment & scoring (INAV blackbox CSV primary across HB1 & Holybro; Xiao v9 `.bin` optional):**
   ```bash
   python3 firmware/beacon-receiver/tools/tripod_align.py \
     --bcnr /data/field2_pass01.bcnr --meta /data/field2_pass01.meta.json \
     --flight-log flight-results/flight-YYYYMMDD/blackbox_log_*.csv \
     --lens-cal specs/048-fixed-camera-tracking/results/lens_cal_v1.json \
     --out-truth /data/field2_pass01_truth.csv
   python3 firmware/beacon-receiver/tools/score_field.py \
     --track /data/field2_pass01_track.json --truth /data/field2_pass01_truth.csv \
     --out-report specs/048-fixed-camera-tracking/results/field2-envelope.md \
     --out-m2-calib specs/048-fixed-camera-tracking/results/m2_calib_v1.json
   ```
**Expected outcome:** Passes two-tier skyward gate (`≤60 m`: `≥90%` duty, `p50 ≤ 0.5 s` / `p90 ≤ 1.0 s`
reacq; `60–100 m`: characterized envelope targeting `≥70%` duty; `<1%` false tracks; `0` ID swaps) and
emits `m2_calib_v1.json` for M2 `REALISTIC` L1–L4 calibration.
