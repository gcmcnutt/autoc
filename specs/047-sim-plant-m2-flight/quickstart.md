# Quickstart Validation Guide — 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Feature**: `047-sim-plant-m2-flight` · **Date**: `2026-12-16` · **Spec**: [spec.md](spec.md) · **Data Model**: [data-model.md](data-model.md)

Use this checklist to validate each stage end-to-end before advancing to the next stage.

---

## Stage 1 — Sim Plant, Stall Damping, Layout v7 & Unified Pathgen (`US1` + `US2`)

1. **Clean performance build & full test suite (Constitution II & IV):**
   ```bash
   bash scripts/rebuild-perf.sh
   ctest --test-dir build --output-on-failure
   ```
   - Expected: 100% pass, including new tests for multi-flight cruise throttle sweep (`FR-001`/`FR-003`), LaRCSim `Cn_r2` deep-stall yaw-rate bound (`FR-002`/`FR-003`), Layout v7 fail-loud signature rejection (`FR-004`), unified desktop-vs-embedded 6-course pathgen parity (`FR-010`), and `RabbitSpeedNominal == kDefaultRabbitSpeedMps` consistency (`FR-009`).
2. **Index-free layout & Constitution VI type-domain gates:**
   ```bash
   python3 scripts/check_input_layout_literals.py
   grep -nE '\b(float|double)\b' src/eval/ src/nn/ include/autoc/eval/ include/autoc/nn/ | grep -v -E '// raw-ok:'
   ```
   - Expected: zero violations on touched files.
3. **Plant & Bode verification:**
   - Run steady-flight throttle sweep + closed-loop pitch/roll Bode check against Article 1 Flights 1/2/4 (`SC-001`: idle ~12 m/s, mid ~15–16 m/s, Vmax ~19–21 m/s within `±10%`, pitch/roll Bode within `±15%`, deep-stall yaw rate bounded `< 1,000 °/s`).
4. **Coordinate conventions audit (`FR-006`):**
   - Confirm `docs/COORDINATE_CONVENTIONS.md` matches Layout v7, `kCruiseSpeed_mps`, `1.26 mm` circular optic, estimated airspeed, `fw_ff_pitch = 50`, `rc_expo = 65`, `msp_override_channels = 175`, and Flight Log v9.

---

## Stage 2 — Improved M1 Training, Eval, Article 1 Flight & Source Export (`US3`)

1. **Pre-run gate & detached M1 bake (Constitution IX):**
   ```bash
   bash scripts/train.sh autoc.ini logs/autoc-047-m1.log
   ```
2. **M1 analytics, 11-tier eval & PIO stress gate (`SC-003`):**
   ```bash
   bash scripts/generate_pngs.sh m1 logs/autoc-047-m1.log --out specs/047-sim-plant-m2-flight/
   build/nnextractor -k <m1-run-id> -g 800 -o nn_weights_047_m1.dat -i autoc.ini
   build/autoc -i autoc-eval.ini
   ```
   - Expected: bit-exact `tier0-repro`, `≥ 99%` completion across nominal/unseen tiers, high-gain `+30%` pitch PIO stress gate PASS.
3. **Export M1 weights to Xiao, bench-check & fly Article 1 (`FR-013`):**
   ```bash
   build/nn2cpp -w nn_weights_047_m1.dat -i autoc.ini -o xiao/src/generated/nn_program_generated.cpp
   pio run -e xiaoblesense_arduinocore_mbed -d xiao
   ```
   - Flash Xiao, verify props-off bench gate (v9 log decode, `LOITER → AUTOC` wind latch, RC9 escape, `ERASE:ALL`), fly Article 1 acceptance sortie, decode via `src/analytics/flightlog_decode.py`, verify `SC-003` (`p23 ≤ 25 °/s`, `r35 ≤ 40 °/s`, fewer idle chops / S-loops than Flight 4).
4. **Pin M1 elite & export fresh `.srctraj.zst` libraries (`FR-014`, Constitution VIII):**
   - Pin M1 `gen9200.dmp.zst` `retain=keep`, run `build/extract-source-traj` on the 294-train and 49-novel (`7×7`) runs, upload & pin both `.srctraj.zst` archives `retain=keep`, and update `TrackerSourceRun` in `autoc-tracker*.ini`.

---

## Stage 3 — Big `PERFECT`-Vision M2 Training & Validation (`US4`)

1. **Fast smoke + detached 800-gen M2 bake (Constitution IX):**
   ```bash
   bash scripts/train.sh autoc-basic-m2.ini logs/autoc-047-m2-smoke.log
   bash scripts/train.sh autoc-tracker.ini logs/autoc-047-m2-perfect.log
   ```
2. **M2 analytics, 7×7 unseen-target eval, PIO stress & visual review (`SC-004`):**
   ```bash
   bash scripts/generate_pngs.sh m2 logs/autoc-047-m2-perfect.log --out specs/047-sim-plant-m2-flight/
   build/nnextractor -k <m2-run-id> -g <best-gen> -o nn_weights_047_m2.dat -i autoc-tracker.ini
   build/autoc -i autoc-eval-tracker.ini
   build/renderer -i autoc-eval-tracker-visual.ini
   ```
   - Expected: hard gates PASS (`≥ 98%` train & unseen completion, `0` hull strikes, `≥ 90%` unseen retention, PIO stress check PASS) + operator advisory sign-off on spectral smoothness and 3D/HUD playback. Pin checkpoint `retain=keep` in `autoc-m2`.

---

## Stage 4 — Dual Xiao M2 Export, MCO Parity, Bench Gate & Real-Air M2 Flight (`US5`)

1. **Unified mode-switched export & dual compile gate (`FR-017`, `FR-018`):**
   ```bash
   build/nn2cpp --mode m2 \
     -w nn_weights_047_m2.dat \
     -i autoc-tracker.ini \
     --source <pinned-047-m1-294-train.srctraj.zst> \
     -o xiao/src/generated/nn_program_m2.cpp
   pio run -e xiaoblesense_arduinocore_mbed -d xiao
   pio run -e xiaoblesense_m2_sim -d xiao
   ```
   - Confirm build log prints all 6 selected `source_scenario_index` IDs and both builds fit cleanly in Flash/RAM.
2. **Desktop-vs-Xiao MCO parity & Flight Log v9 tests (`FR-020`, `FR-021`):**
   ```bash
   ctest --test-dir build -R "xiao_m2_synthetic_cam|flightlog_roundtrip|pathgen_unified" --output-on-failure
   ```
   - Expected: `≤ 1e-5` projection parity across all attitudes/occlusions/FOV edges; v9 M1 (`49`-in) and M2 (`70`-in) round-trip PASS.
3. **Powered props-off bench gate (`FR-022`, `SC-005`):**
   - Flash `xiaoblesense_m2_sim` to Article 1 Xiao; verify `mspOK=Y drops=0`, `LOITER → AUTOC=Y` wind latch, RC9 pilot escape, TX-off failsafe lockout, end-of-trajectory clean stop frames, `0` tick overruns, and self-contained v9 decode via `src/analytics/flightlog_decode.py` showing `source_scenario_index`, `source_library_id`, `70` inputs, `3` outputs, `target_qw/x/y/z`, and `virtual_hull_contact`. Clear FC blackbox + `ERASE:ALL` Xiao.
4. **First real-air virtual-target M2 flight (`FR-023`, `SC-006`):**
   - Fly Article 1 (≥ 2 engaged M2 spans from LOITER), pull v9 log + blackbox, verify zero overruns/MSP drops/failsafes, verify wind latch + RC9 recovery, and replay chase-vs-virtual-target 3D geometry directly in `build/renderer -x <flight_log.bin>` without any external S3 archive fetch.
