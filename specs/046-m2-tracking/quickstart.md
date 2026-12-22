# Quickstart Validation Guide — 046 M2 Tracking

**Feature**: `046-m2-tracking` · **Date**: `2026-12-07` · **Spec**: [spec.md](spec.md) · **Contracts**: [camera-signal-contract.md](contracts/camera-signal-contract.md), [nn-layout-v5.md](contracts/nn-layout-v5.md)

---

## 1. Track A — Article 1 Flight 2 (Tuned INAV) & Plant Alignment

### Article 1 Pre-Flight & Flight 2 (`fw_ff_pitch: 70 → 50` + Mechanical Trim)
1. Adjust mechanical up-elevon reflex / CG on Article 1 to clear the `−78 µs` manual glide bias (`PILOT_MANUAL`).
2. Over INAV CLI (`diff all` before/after reboot read-back):
   - Set `fw_ff_pitch = 50` (optionally gentle `tpa_rate = 20–25`, `tpa_breakpoint = 1500`).
   - Keep `045-t3 g800` flashed on Xiao (`weight_id = f9e3217988972c2e`, `firmware_id = 1df4f73961057bd5`) unchanged.
   - Erase FC SPIFLASH + Xiao QSPI flash (`ERASE:ALL`); verify gyro zero.
3. Fly Flight 2 card: manual glide trim check → `PILOT_ACRO` `±30 °/s` pitch pulses at cruise and fast speed → ≥ 4 engaged autoc spans → box/circle straight segments for heading check.
4. Post-flight verification:
   ```bash
   ~/blackbox-tools/obj/blackbox_decode flight-results/flight-YYYYMMDD/blackbox_log_*.TXT
   python3 src/analytics/flightlog_decode.py flight-results/flight-YYYYMMDD/flight_log_*.bin -o flight-results/flight-YYYYMMDD/flight_log.csv
   python3 specs/044-m1-craft-history/flight_gates.py \
     10-18:flight-results/flight-20261018/flight_log_2026-10-18T19-56-02_flight_001.csv,flight-results/flight-20261018/flight_log_2026-10-18T20-20-32_flight_002.csv \
     12-06:flight-results/flight-20261206/flight_log_2026-12-06T19-24-44_flight_001.csv \
     flt2:flight-results/flight-YYYYMMDD/flight_log.csv
   python3 specs/045-m2-tracking/nav_span_scan.py --blackbox --bb flight-results/flight-YYYYMMDD/blackbox_log_*.01.csv --xiao flight-results/flight-YYYYMMDD/flight_log.csv --eph-cap-cm 3000
   python3 specs/045-m2-tracking/nav_accel_fit.py flight-results/flight-YYYYMMDD --log blackbox_log_*.01 --air <T0> <T1>
   python3 specs/045-m2-tracking/nav_heading_check.py flight-results/flight-YYYYMMDD
   ```
   **Expected:** `pitch 2–3 Hz` drops ≥ 25% from `79.0 °/s` (targeting `≤ 51 °/s`), `az_osc_m` drops toward `< 1.88 g`, `roll35 < 82 °/s`, `dist ≤ 10 m`, `0` nav/safety faults, `nav_heading_check.py` succeeds directly on `59 Hz` blackbox.
5. Sync confirmed `fw_ff_pitch = 50` into `xiao/inav-hb1.cfg` and apply the 2-line update to `crrcsim/models/hb1_streamer.xml` (`Cm_a="-0.85"`, `Cm_de="-0.52"`, `kFF="1.613"`).

---

## 2. Track B/C — Clean Rebuild, Unit Gates & M2 `PERFECT` Smoke

1. Clean performance build (Constitution IV — required after `CMakeLists.txt` / Layout v5 / new tests) and full test suite:
   ```bash
   bash scripts/rebuild-perf.sh
   ctest --test-dir build --output-on-failure
   ```
   **Expected:** 100% tests pass (incl. new `TrackerSignalMode` fail-loud tests, `1.26 mm` + `CameraMaxHalfAngleDeg` projection tests, Layout v5 `nn_layout_tests` & `input_layout_literals`, and L1–L4 deterministic signal-layer tests).
2. Constitution VI raw-type audit on touched eval/nn headers and sources:
   ```bash
   grep -nE '\b(float|double)\b' src/eval/ src/nn/ include/autoc/eval/ include/autoc/nn/ | grep -v -E '// raw-ok:'
   ```
   **Expected:** zero unannotated violations in all `046`-touched files.
3. Fast M2 `PERFECT` smoke + full 17-panel PNG suite + `input_domain.py` + `tracker_dmp_inspect` + renderer check:
   ```bash
   bash scripts/train.sh autoc-basic-m2.ini logs/autoc-046-smoke-m2.log
   bash scripts/generate_pngs.sh m2 logs/autoc-046-smoke-m2.log --out /tmp/m2_smoke_pngs
   ./build/tracker_dmp_inspect <cached-smoke-dmp.zst> -i autoc-basic-m2.ini
   ./build/dmp-dump <cached-smoke-dmp.zst> --csv-only > /tmp/m2_smoke_ticks.csv
   python3 specs/046-m2-tracking/input_domain.py /tmp/m2_smoke_ticks.csv
   ./build/renderer -i autoc-eval-tracker-visual.ini <cached-smoke-dmp.zst>
   ```
   **Expected:** 0 schema/cache errors, all 17 PNG panels (`11` common M1 + `6` M2) render cleanly with 0 missing-column crashes, `tracker_dmp_inspect` resolves `autoc-m2` and reads `.dmp.zst`, `input_domain.py` prints spread/bounds/sentinels for all 70 M2 slots, renderer HUD matches `1.26 mm` (`0.548°/px`, `73.5°` half-angle) FOV & obstruction cleanly.

---

## 3. Track D — Large-Scale M2 Bake, Layered Sensitivity & Dual Xiao Bench

1. Launch Phase 3 `PERFECT`-camera 800-gen M2 bake (Constitution IX — detached via `scripts/train.sh`):
   ```bash
   bash scripts/train.sh autoc-tracker.ini logs/autoc-046-t1-m2-perfect.log
   ```
2. Evaluate bitwise tier-0 repro + unseen targets + `0.8×/1.0×/1.2×` sensitivity via `autoc-eval-tracker.ini`; pin milestone checkpoint `retain=keep` in `autoc-m2` (Constitution VIII).
3. Run Phase 4 per-layer `REALISTIC` sensitivity sweep (`PERFECT`, `+L1`, `+L2 (7s vs 0.7s coast)`, `+L3 (35/60 vs 70/120 °/s)`, `+L4 (8 vs 12 dB terrain)`, combined) → write `specs/046-m2-tracking/camera-gaps.md` hardware-pushback table, then run one targeted mild-to-moderate realistic-layer M2 bake via `scripts/train.sh`.
4. Build both separated Xiao images and run props-off M2 virtual-target bench verification:
   ```bash
   pio run -e xiaoblesense_arduinocore_mbed -d xiao
   pio run -e xiaoblesense_m2_sim -d xiao
   ```
   **Expected:** both images compile within RAM/flash budgets; Xiao M2 bench log v7 (`70` inputs / `3` outputs) decodes cleanly with `0` overruns/drops and matches desktop synthetic-camera projections within `1e-5`.
