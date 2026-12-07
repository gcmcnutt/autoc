# 046 — M2 Tracking (Seed)

> **Created 2026-11-30** when [045](../045-m2-tracking/spec.md) was rescoped to finish M1 platform cleanup, sim-to-real parity (audit findings F-01–F-17), the safety ladder, hardware calibration, and a clean fresh M1 baseline flight. All M2-specific phases (former 045 US8–US11) and M2 audit/backlog items moved here cleanly so M2 launches on top of the verified **045 M1 baseline** rather than pre-parity `044-t1 g800`.
>
> **Status:** Ready to start (`2026-12-06`). **045 prerequisite MET:** [`045-t3 g800`](../045-m2-tracking/outcome.md) is pinned **`retain=keep`** in `s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst` (`weight_id = f9e3217988972c2e`, `0/294` crashes, bit-exact `tier0-repro`) and platform-validated in flight (`2026-12-06`).

---

## 1. Goal, Scope & Near-Term Flight/Training Roadmap

Answer the core M2 question — **"does M2 work on vision-limited sensors with the current camera architecture?"** — using **`045-t3` M1 as the source flight library** while keeping the underlying ACRO flight-control interface closely aligned across M1, M2, Article 1, and Article 2.

- **Flight hardware track (parallel to / supporting M2 training):**
  - **Article 1 Flight 2 — Tuned INAV & Trim (immediate next Article 1 work):**
    1. Mechanical pitch-up reflex / CG check to remove the `−78 µs` (`~16%`) manual glide pitch trim and reclaim pull-up servo headroom (`servoSat` was `34.6%` in AUTOC).
    2. Tune INAV ACRO **`fw_ff_pitch: 70 → 50`** (optionally add gentle `tpa_rate = 20–25` at `tpa_breakpoint = 1500`).
    3. Verify in `PILOT_ACRO` first (`±30 °/s` pulses should drop from `~2.2×` toward `~1.4–1.5×` while steady turns remain solid), then re-fly the **same flashed `045-t3 g800` genome** (`f9e3217988972c2e`) to confirm `SC-002` (`pitch 2–3 Hz`) and `SC-005` (`az_osc_m`) clear in the air.
    4. Once confirmed in flight, sync `fw_ff_pitch = 50` (and `tpa_rate`, if kept) into `xiao/inav-hb1.cfg` and `crrcsim/models/hb1_streamer.xml` (`kFF = 1.613`).
  - **Article 2 (`HGLRCF722LITE`, M10Q-5883) calibration & initial flight (carried from `045` `T050`/`T067`):** Bring Article 2 (`xiao/inav-hb1-art2.cfg`) onto the same calibrated + tuned ACRO + `GPS_ONLY` + `AIR_4G` + external-mag baseline for an initial M1 flight (building toward two-aircraft / target-chaser operations).
  - **In-flight camera simulations & real-flight-like M1 sources:** Bridge sim-to-real M2 by running synthetic/in-flight camera simulations on Xiao and training M2 on source trajectories closer to real M1 flights.
- **M2 simulation & training track (`046` core — ease into realism in layers):**
  - **Stage 0 — Branch merge & dust-off:** Merge `origin/042-camera-receiver` (`99ad56a7`, identical to `~/autoc-beacon`) into `046-m2-tracking` so `specs/042-camera-receiver/` and `firmware/beacon-receiver/` live in-repo; repoint `autoc-tracker*.ini` to pinned `045-t3 g800`; fix `F-13a` + `tracker_dmp_inspect` + `renderer.cc` camera sync; run first M2 smoke since `040`.
  - **Phase 1–3 (`PERFECT` camera geometry first, `100 m` range):** Land consolidated `042` equidistant lens geometry (`CameraDegPerPixel` 5 → 1, configurable `1.26 mm` vs `1.8 mm`), clean airframe obstruction, Layout v5 input pruning (`-SPECIFIC_ENERGY`, `-SCORE_GRAD_*`, keeping `craft_hist_8`), and run the full M2 training baseline on `045-t3` M1 sources (`retain=keep` in `autoc-m2`). This clean-camera M2 baseline is sufficient to prove the M2 plumbing end-to-end and even **fly against a virtual target + synthetic camera on Xiao** (*M2 Flight Phase 1*) while real camera hardware gathers moving-field data in parallel.
  - **Phase 4 (Stepped / layered realistic signal — iterated as field data arrives):** Treat `042` bench/field1 results as **directional, not final** — real camera frame rates (`>300 fps` timing), emitter/receiver clock sync (restoring **`5–10 s` phase-kept coast across LOS**), ego-motion registration (`T071`), and moving-field measurements (fixed ground → fixed target → both moving) are still evolving. Build realistic camera degradation as **composable, toggleable layers** on top of the `100 m` geometric baseline (`1/r²` quality → acquisition/coast timing → angular-rate smear → sky-vs-ground backdrop clutter/noise) so we can ease in one layer at a time and re-anchor parameters as real hardware data matures:
    - *M2 Flight Phase 1:* Virtual target + synthetic camera on Xiao (identity-stable port/starboard mapping, no second aircraft needed; `SCORE_GRAD_*` removed in Layout v5; can start directly from the clean-camera M2 baseline).
    - *M2 Flight Phase 2:* Real target with beacons + real camera receiver (real optical link budget; no `SCORE_GRAD_*` oracle).

---

## 2. Phases & User Stories (Moved from 045 US8–US11)

| Phase | Former 045 Ref | Content | Exit Gate |
|---|---|---|---|
| **Phase 1 — Branch Merge, Camera Geometry & Renderer Sync** | 045 US8 (FR-020, FR-020b, SC-008) | Merge `origin/042-camera-receiver` into `046-m2-tracking`; consolidate `CameraDegPerPixel` (5 defs → 1 in `camera_config.h`); make `042` equidistant lens geometry configurable (`1.26 mm` `0.548°/px` vs `1.8 mm` `0.304°/px`) at `100 m` detection envelope; sync `tools/renderer.cc` HUD & `tracker_dmp_inspect`; review 040 camera variations & airframe obstruction (`hb1AirframeObstruction()` + unused prop attenuation); document open `042` hardware measurements needed (higher fps, `5–10 s` phase-kept coast across LOS, moving-field sky/ground tests). | **G1 — Camera geometry & merge landed** |
| **Phase 2 — `PERFECT`-Camera M2 Dust-Off, Layout v5 Pruning & Input Audit** | 045 US9 (FR-020a, FR-022, SC-009) | Add explicit `TrackerSignalMode = PERFECT \| REALISTIC` (with layered degradation toggles for Phase 4; no default, logged at startup, recorded in as-run ini); in `PERFECT` mode every geometrically visible beacon (`≤ 100 m`, in FOV, unobstructed) is `TRACKING`, `q=9`, no CDMA penalty, `CEP=0.02`; fix `F-13a` & settle predictor E1/E2 (`7 ↔ 3` outputs); apply `T112e`-verified **Layout v5** pruning (§3.7: cut `SPECIFIC_ENERGY` + `SCORE_GRAD_X/Y/Z`, **keep `craft_hist_8`**); repoint `autoc-tracker*.ini` to pinned `045-t3 g800`; create `autoc-basic-m2.ini` smoke; run FR-022 `input_domain.py` across all M2 slots. | **G2 — M2 smoke green** |
| **Phase 3 — Large-Scale `PERFECT`-Camera M2 Training (& Virtual-Target Flight Prep)** | 045 US10 (FR-023, FR-024, SC-010) | Full M2 bake (`autoc-tracker.ini`, `PERFECT` signal, `100 m` range, `042` lens geometry, updated `hb1_streamer.xml` plant); fixed-eval report (tracking occupancy, per-step error, reacquire time, crash rate); pin `retain=keep` in `autoc-m2` as baseline for both Phase 4 signal layering and *M2 Flight Phase 1* (virtual target + synthetic camera on Xiao). | **G3 — Clean-camera M2 baseline** |
| **Phase 4 — Layered Realistic Signal *(stepped as `042` field data matures)*** | 045 US11 (FR-021, SC-011) | Ease realistic noise/degradation in **one composable layer at a time** onto the Phase 3 baseline: (1) `1/r²` SNR quality & honest `q_fix`/`HOLD`, (2) acquisition & warm-coast timing (tracking `042` clock-sync progress toward `5–10 s` phase-kept coast across LOS), (3) angular-rate smear / motion knee (`042` trail-search vs higher fps), (4) sky-vs-foliage backdrop clutter & estimator parity (N5). Compare each layer against Phase 3; optionally run step-by-step NN history cleanup A/B (`craft_hist_8` / older lags) once M2 is solid. | **Layered signal-cost verdict** |

*(Detailed design notes from 045 research R12–R15 remain in [`../045-m2-tracking/research.md`](../045-m2-tracking/research.md) and [`../045-m2-tracking/data-model.md`](../045-m2-tracking/data-model.md).)*

---

## 3. M2-Specific Audit Findings & Carried Backlog Items

These items were deliberately held out of the 045 M1 cleanup sweep so 045 stays strictly M1-focused. Every one of them belongs at the front of 046 before launching a full M2 bake:

### 3.1 F-13a — Aux `SPAN_RATE` Predictor `tanh` Clipping ([`coordinate-audit.md`](../045-m2-tracking/coordinate-audit.md) §3)
- **Bug:** In `src/eval/fitness_decomposition.cc:93-98`, aux output `out[6]` passes through `fast_tanh ∈ [-1, +1]`, yet `computeSpanPredictionError()` compares it directly against unscaled `realRate = (span[t+1] - span[t]) / 0.05` in `rad/s`. Close-in closure (`< 3 m`) and beacon visibility transitions easily exceed `±1 rad/s`, making the true target mathematically unreachable. *(Also update stale `NDC/s` comment at `:33`.)*
- **Fix:** Scale `realRate` by a fixed constant (e.g., `kSpanRatePredScale_radps`) or apply `tanh(realRate / scale)` before MAE — or retire `out[3..6]` altogether depending on §3.2 below.

### 3.2 041 Predictor Hand-Over: E1/E2 Verdict & Topology Decision (`7 ↔ 3` Outputs)
From [`specs/BACKLOG.md`](../BACKLOG.md) (§ 041 predictor / alignment bugs) — **verified 2026-12-06 against `src/eval/fitness_decomposition.cc`:**
1. *(Already fixed in `041` T022)* The 1-tick alignment bug between `aircraftStateList` and `cameraViewList` is **already gone** (`EvalTick` unified series, `fitness_decomposition.cc:48-60`). Only `F-13a` (§3.1) remains live.
2. **E1 / E2 offline verdict:** Run E1 (ablate `EnablePredictorHead` 0 vs 1 — the unscaled head previously consumed 1/3 of lexicase pressure with `r² ≈ 0`) and E2 (offline ridge/MLP on Δspan learnability after fixing F-13a). Decide whether 046 trains a **3-output** controller or a **7-output** (re-targeted Δspan predictor + optional `FR-005a` innovation channels) controller.
3. **Blind-gap re-measure:** Re-evaluate 041 T082's blind-gap distribution on the actual `042` flight optics (`1.26 mm` wide-FOV `0.548°/px` vs `1.8 mm` `97.3°×60.8°`).

### 3.3 FR-022 Tracker Input-Domain Check & Scale Audit (Former 045 Gate 2)
- `CraftCommonInputs` (28 slots, layout v4) is shared and already normalized identically to M1.
- The **46 tracker-specific slots** were never audited under 041 P2-8: `beacon_pair_span` (`0.011–0.154 rad`, implied spread ~0.02–0.03) and `span_rate` (raw `rad/s`) sit in the quiet danger band that stalled 041 t4–t6.
- **First action in Phase 2:** Run `input_domain.py` on a fresh tracker `--csv-only` dump from the M2 smoke to measure actual spreads, bounds, and saturation fractions across all 74 slots before changing any constant.
- **Two traps to respect** (carried from 045 README):
  - *Trap 1 (Isotropy):* Never normalize `beacon_*_x` and `beacon_*_y` by different half-FOVs — that breaks isotropic angular separation. If scaling bearings, divide both axes by ONE constant (e.g., larger half-FOV `0.849` rad).
  - *Trap 2 (`1/r` compression on span):* Linear rescaling of `span` spends half its dynamic range inside 10 m (`14.7×` non-uniformity). If rescaling is forced by measurements, evaluate **Proposal C (`log(span)` normalized, `1.5×` uniformity)** with an explicit invisible sentinel rather than linear scaling alone — and change ONE representation variable at a time.

### 3.4 `tracker_dmp_inspect` Bucket & `.zst` Warts (`BACKLOG.md` lines 2555–2575)
- Honour `S3Bucket` (`autoc-m2`) instead of `TrackerSourceBucket` (`autoc-m1`) when inspecting an M2 run's own gen dmp.
- Sniff zstd magic on local `*.dmp.zst` files and decompress instead of feeding compressed bytes to cereal and printing a misleading version-mismatch error.

### 3.5 Airframe Obstruction & `042` Signal Realism Roadmap (Layered, Pending Moving-Field Data)
- **Airframe obstruction:** `hb1AirframeObstruction()` (`include/autoc/eval/airframe_occlusion.h`) already replaced the degenerate single-AABB brick with measured 3-primitive geometry (`wing` thin slab + `nose` box + `prop` disc). Verify it is enabled in `autoc-tracker*.ini` and wire the computed `prop` attenuation (`camera_projection.cc:152-156`) if needed.
- **`042` directional findings & open hardware measurements (for Phase 4 layers):** `042-camera-receiver` (`99ad56a7`) measured the flight `1.26 mm + 850 nm` bandpass optics (`0.548°/px` M2 binned, wider ~`147°` field), `258 ms` code word (`120.75 Hz`), honest 64-bit `q_fix = 0.75` / `HOLD` (`150 ms`), trail-search tracking to `~35–40 °/s`, clear-sky black (`0–1.2 ADU`) vs sunlit-foliage NIR clutter (`49–68 ADU`), and sun saturation non-issue — **but** real camera hardware is still actively evolving (higher frame rates `>300 fps`, emitter/receiver clock sync to achieve **`5–10 s` phase-kept coast across LOS**, ego-motion registration `T071`, and moving-field trials: fixed ground → fixed target → both moving). Therefore keep `100 m` geometric range in Phase 1–3 and expose realistic degradation as **independent, tunable Phase 4 layers** rather than hardcoding today's bench snapshot.

### 3.6 Renderer Camera Geometry Sync (`coordinate-audit.md` F-14 note)
- `tools/renderer.cc` currently hardcodes `kCamOffsetY = 0.2032`, `kCamOffsetZ = -0.03175`, `kBeaconSepM = 0.772`, and default `CameraConfig{}`. Wire it to the consolidated `camera_config.h` / active config when Phase 1 updates the lens or mount so HUD overlays never silently drift from the sim.

### 3.7 Layout v5 Input Pruning (Signed Off by `045` `T112e` Ablation)
Updated with the completed **`045` `T112e` zero-bake `--zero-input` ablation** on `045-t3 g800` ([`t3-m1-eval.md`](../045-m2-tracking/t3-m1-eval.md) §4, [`outcome.md`](../045-m2-tracking/outcome.md) §4):
- **Cut unconditionally:** **`SPECIFIC_ENERGY`** (`−1` slot — zeroing it actually scored **`+2.0%` BETTER** with `0/294` crashes!).
- **Cut with fresh training in `046` Phase 2:** **`SCORE_GRAD_X/Y/Z`** (`−3` slots, `−12.5%` zero-shot) — closes the M2 Phase 2 oracle hazard (real beacons carry no ground-truth score gradient) and deletes `fitness_computer.cc`, `ConeConstants`, and `EnvelopeState` (~55 LOC) from Xiao `msplink.cpp` + `nn2cpp` + flight log. Also drop **`ACCEL_X/Y`** (`−2`; `ACCEL_XYZ` combined was `−5.3%`, check `ACCEL_Z` G-load before dropping).
- **KEEP (crucial `T112e` reversal of 1-tick Jacobian):** **`044` craft history (`craft_hist_8`: `p/q/r/az` @ −50/−100 ms)** caused a **`−38.6%` fitness drop** when ablated under `25 ± 6 ms` latency + gyro bias (`TARGET_TM5/TM4` caused `−16.6%`). **Do NOT prune `craft_hist_8` or `-800/-400 ms` target lags** unless a dedicated 200-gen retrain A/B proves zero regression under `25 ± 6 ms` latency.
- **Expected Layout v5 M2 shape:** `74 → ~68` inputs (and `7 → 3` outputs if §3.2 E1 retires the dead predictor; keep `16r` recurrent width).
- **Never prune:** `DIST_TO_BOUNDARY`, `BOUNDARY_CLOSURE_RATE`, `INWARD_BODY_X/Y/Z`, `035` `energy_score`, `037` 20 Hz + servo v2, `041` P2-8 scaling, or honest sim physics.

### 3.8 Unified `Surface 2` Objective (Already Landed in `045` Phase 0d)
- `FitGoalAlong = -3.0 m` (`S2B` smooth dome peaked 3 m behind target/rabbit) and `TrailDistance = 0.0` in `autoc-tracker*.ini` (with `effectiveTrail_m` spawn) **already landed in `045` Phase 0d (`5b692bb` / `582ac9d`)**, unifying M1 and M2 scoring geometry ahead of `046` Phase 2.

### 3.9 Optional Post-`045` Control-Loop A/B (`MANUAL` vs `ACRO + rc_expo=65`)
- Before locking `046`'s control loop, consider running the one cheap **200-gen sim A/B** (`BACKLOG.md` § `045 deferrals`) comparing Phase 0d in `MANUAL` vs `ACRO + rc_expo=65` under full `045` gusts/CG/trim/`25±6 ms` latency. Keep `ACRO + rc_expo=65` unless `MANUAL` matches **both** tracking and `2–5 Hz` gust rejection (`~86–95 ms` 20 Hz outer-loop lag = `81°–97°` at `2.5–3 Hz`, `162°` at `5 Hz`).

### 3.10 Slight INAV ACRO Tuning & Subtle Sim Plant Tweak (From `045` Flight 1 `2026-12-06`)
See [`../045-m2-tracking/outcome.md`](../045-m2-tracking/outcome.md) §3 for the full blackbox FRF, airframe ID, and 294-scenario sim A/B:
- **Flight hardware (slight ACRO tune only — same `rc_expo = 65` control interface):**
  - On Article 1 with fresh wing bands, `fw_ff_pitch = 70` (`tpa_rate = 0`) overshot **`1.8–2.4×`** in `PILOT_ACRO` (even at idle glide) and drove a `2.5 Hz` closed-loop pitch PIO under Xiao (`|H_cl(2.73 Hz)| = 2.20`, `pitch 2–3 Hz = 79.0 °/s`).
  - Sim A/B on `045-t3 g800` across both nominal and `12-06`-stiff plants proves **`fw_ff_pitch = 50` (`kFF = 1.613`)** is the sweet spot (`0/294` crashes, `pitch 2–3 Hz −32%`, `pitch 3–5 Hz −54%`, `az_osc −29%`, fitness `−2.6%`), whereas `ff = 40` under-gains steady turns (`H(0.5) = 0.41`, crashes `1–2/294` even with higher P/I).
  - **Action for next Article 1 flight (and Article 2 initial setup):** add slight mechanical up-elevon reflex (clearing the `−78 µs` manual trim), set **`fw_ff_pitch = 50`** (optionally gentle `tpa_rate = 20–25` at `tpa_breakpoint = 1500`), verify in `PILOT_ACRO`, and re-fly `g800`. Once confirmed in the air, sync `fw_ff_pitch = 50` (`kFF = 1.613`) into `xiao/inav-hb1.cfg` and `crrcsim/models/hb1_streamer.xml`.
- **Exact 2-line `crrcsim/models/hb1_streamer.xml` tweak before the next `046` bake (no rebuild, no schema break):**
  - `CraftCmQSigma = 0.5` (center `−2.25`, clamp `[−3.5, −1.0]`) and `CraftClPSigma = 0.10` (center `−0.36`, ~3 Hz roll corner) already cover pitch damping (`12-06` fit `−1.92`) and roll corner variation per scenario. The remaining gap is static pitch stiffness `Cm_a`, which is not varied and sits at `−0.55` (`f_n = 2.2–2.4 Hz`) against all three flights (`10-18`: `−0.70 / 2.70 Hz`, `11-08`: `−0.90 / 2.68 Hz`, `12-06` fresh bands: `−0.95 / 3.22 Hz`).
  - **Line 49 (`<m ... />`):** change `Cm_a="-0.55" ... Cm_de="-0.36"` → **`Cm_a="-0.85" ... Cm_de="-0.52"`** (centers short-period at `f_n ≈ 2.9–3.05 Hz` across all three flights while preserving the flight-verified steady-turn ratio `Cm_de / Cm_a ≈ 0.61–0.65`; keep `Cm_q="-1.0"` as XML base since `CraftCmQSigma` overrides it).
  - **Line 197 (`<InavFwRate><pitch ... />`):** change `kFF="2.258"` → **`kFF="1.613"`** (`fw_ff_pitch = 50 / 31.0`), synced with `xiao/inav-hb1.cfg` once Article 1 Flight 2 confirms `fw_ff_pitch = 50` in the air.
  - Keep `ComputeLatencyMsec = 25` (v7 flight verified `26.6 ms` mean, true jitter `σ ≈ 0.6–2.0 ms`, so `25 ± 6 ms` is conservative and honest).
- **Tooling note:** Lower `specs/045-m2-tracking/nav_heading_check.py`'s `m.sum() < 50` gate to `≥ 15` so straight-and-level compass checks run cleanly on `59 Hz` (`blackbox_rate_denom = 32`) logs.
- **M1 source trajectories for `046`:** Repoint `TrackerSourceRun` to pinned `045-t3` (`s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`) — and consider supplementing with smoother / closer-to-real-flight M1 target trajectories as `046` moves toward in-flight camera simulations and actual M2 flight.

---

## 4. Known Traps & Sequencing Rules

- **No M2 bake before 045 M1 baseline lands:** All tracker `.ini` files must repoint `TrackerSourceRun` to the fresh 045 M1 baseline (`autoc-m1`), verifying 1:1 seed-table parity under `TrackerChaseUseSourceScenarioSeed = 1`.
- **No M2 bake before 042 camera constants land (Gate G1):** Do not spend a full M2 bake on retired 040 lens assumptions.
- **No dmp schema break without extracting retained baselines first (FR-026):** `TrackerSignalMode` belongs in the as-run `.ini` / startup log unless a deliberate schema break extracts the 045 M1 source first.
- **Constitutional identity-stable beacon ordering:** `beacon_l_*` = port (`-y`), `beacon_r_*` = starboard (`+y`) always — never sort by image-plane `x`.
