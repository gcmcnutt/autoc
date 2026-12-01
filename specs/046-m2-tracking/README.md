# 046 — M2 Tracking (Seed)

> **Created 2026-11-30** when [045](../045-m2-tracking/spec.md) was rescoped to finish M1 platform cleanup, sim-to-real parity (audit findings F-01–F-17), the safety ladder, hardware calibration, and a clean fresh M1 baseline flight. All M2-specific phases (former 045 US8–US11) and M2 audit/backlog items moved here cleanly so M2 launches on top of the verified **045 M1 baseline** rather than pre-parity `044-t1 g800`.
>
> **Status:** Seeded — not started. **Prerequisite:** 045 closes with a clean, parity-verified M1 800-gen source dmp (`retain=keep` in `autoc-m1`) and flight validation.

---

## 1. Goal & Scope

Answer the core M2 question — **"does M2 work at all on the current camera architecture?"** — in simulation first (perfect signal, field-measured camera geometry, on the fresh 045 M1 baseline), before layering realistic optical signal degradation and hardware flight.

M2 continues to follow the two-phase field roadmap (`BACKLOG.md` § Post-041 direction):
- **046 (Simulation first, never flown):** Field-measured camera geometry + perfect-signal M2 bake (US1–US3 below), followed by realistic-signal M2 (US4) once perfect-signal M2 proves out.
- **Later flight phases:**
  - *M2 Flight Phase 1:* Virtual target + synthetic camera on Xiao (exact `SCORE_GRAD_*`, identity-stable port/starboard mapping, no second aircraft needed).
  - *M2 Flight Phase 2:* Real target with beacons + real camera/FPGA (camera-proxy score gradient, real optical link budget).

---

## 2. Phases & User Stories (Moved from 045 US8–US11)

| Phase | Former 045 Ref | Content | Exit Gate |
|---|---|---|---|
| **Phase 1 — Camera Model & Variations** | 045 US8 (FR-020, FR-020b, SC-008) | Consolidate `CameraDegPerPixel` (5 defs → 1 in `camera_config.h`); land 031/042 field-measured lens geometry; review every 040 camera variation (boresight, roll, mount translation, wing thickness, ambient, ideal projection vs aberration/centroid noise); record signal measurements for Phase 4; publish `camera-record.md` and `camera-gaps.md` for 042/031 hardware; replay a recorded field geometry through the sim. | **G1 — Camera parameters landed** |
| **Phase 2 — Perfect-Signal M2 Sim & Input Audit** | 045 US9 (FR-020a, FR-022, SC-009) | Add explicit `TrackerSignalMode = PERFECT \| REALISTIC` config key (no default, logged at startup, recorded in as-run ini); in `PERFECT` mode every visible beacon is `TRACKING`, `q=9`, no CDMA penalty, `CEP=0.02`, signal gates off while FOV / behind-camera / airframe occlusion / shared-element stay ON; repoint `autoc-tracker.ini` / `autoc-eval-tracker.ini` to the fresh **045 M1 source dmp**; run the FR-022 quick input-domain check (`input_domain.py`); run `autoc-basic-m2.ini` smoke. | **G2 — M2 smoke green** |
| **Phase 3 — Simulation-Only Perfect-Signal M2 Run** | 045 US10 (FR-023, FR-024, SC-010) | Full simulation-only M2 bake (`autoc-tracker.ini`, perfect signal, perfect nav state); fixed-eval report on 040/041 definitions (tracking occupancy, per-step error, reacquire time, crash rate) with signal-mode caveat; pin `retain=keep` in `autoc-m2` as the comparison baseline for Phase 4. Never flown. | **046 Outcome (perfect signal)** |
| **Phase 4 — Realistic Signal *(later, after Phase 3)*** | 045 US11 (FR-021, SC-011) | Layer measured optical signal realism onto the Phase 3 baseline: acquisition latency, lock retention/loss (rotation rate, range, sun), warm relock, occlusion variations, and estimator-error parity (N5). Compare directly against Phase 3 to isolate the cost of the signal. | **Signal-cost verdict** |

*(Detailed design notes from 045 research R12–R15 remain in [`../045-m2-tracking/research.md`](../045-m2-tracking/research.md) and [`../045-m2-tracking/data-model.md`](../045-m2-tracking/data-model.md).)*

---

## 3. M2-Specific Audit Findings & Carried Backlog Items

These items were deliberately held out of the 045 M1 cleanup sweep so 045 stays strictly M1-focused. Every one of them belongs at the front of 046 before launching a full M2 bake:

### 3.1 F-13a — Aux `SPAN_RATE` Predictor `tanh` Clipping ([`coordinate-audit.md`](../045-m2-tracking/coordinate-audit.md) §3)
- **Bug:** In `src/eval/fitness_decomposition.cc:93-98`, aux output `out[6]` passes through `fast_tanh ∈ [-1, +1]`, yet `computeSpanPredictionError()` compares it directly against unscaled `realRate = (span[t+1] - span[t]) / 0.05` in `rad/s`. Close-in closure (`< 3 m`) and beacon visibility transitions easily exceed `±1 rad/s`, making the true target mathematically unreachable. *(Also update stale `NDC/s` comment at `:33`.)*
- **Fix:** Scale `realRate` by a fixed constant (e.g., `kSpanRatePredScale_radps`) or apply `tanh(realRate / scale)` before MAE — or retire `out[3..6]` altogether depending on §3.2 below.

### 3.2 041 Predictor Hand-Over: 1-Tick Alignment Bugs, E1/E2 Verdict & Topology Decision (`7 ↔ 3` Outputs)
From [`specs/BACKLOG.md`](../BACKLOG.md) (§ 041 predictor / alignment bugs):
1. **Fix the two 1-tick alignment bugs first** (`fitness_decomposition.cc`): `inputdev_autoc.cpp` pushes the initial aircraft state before tick 1, so `aircraftStateList` has `N+1` entries against `N` entries in `cameraViewList` and `targetTrajectoryList` (`states[j+1] ↔ cams[j] / targets[j]`). Fix both `computeSpanPredictionError` (`prediction_score` shifted 1 tick) and the main M2 objective (`fitness_decomposition.cc:205`, target shifted 1 tick = ~0.85 m / 28% trail-distance shrinkage).
2. **E1 / E2 offline verdict:** Run E1 (ablate `EnablePredictorHead` 0 vs 1 — the unscaled head previously consumed 1/3 of lexicase pressure with `r² ≈ 0`) and E2 (offline ridge/MLP on Δspan learnability after fixing the 1-tick shift and F-13a). Decide whether 046 trains a **3-output** controller or a **7-output** (re-targeted Δspan predictor + optional `FR-005a` innovation channels) controller.
3. **Blind-gap re-measure:** Re-evaluate 041 T082's blind-gap distribution (which was a lower bound measured at 120°×90°) on the actual 042 field-measured lens (1.8 mm 97.3°×60.8° vs 1.56 mm ~120°).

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

### 3.5 Airframe Self-Occlusion Calibration & `SignalAmbientKnee` Field Measurements
- **Airframe occlusion (`BACKLOG.md` lines 1964–1975):** `kAirframeOcclusionEnabled` is currently `false` in `include/autoc/eval/camera_projection.h` because the single-AABB placeholder proxy clipped forward-down rays at the camera mount. Replace with measured hb1 multi-shape fuselage + wing geometry and camera mount clearance, then flip `kAirframeOcclusionEnabled = true` so M2 cannot exploit X-ray vision.
- **`SignalAmbientKnee` (`040-camera-redo/optics-record.md`, `config.h:171`):** Currently anchored to a 1-pixel photodiode (`2.16e-3 µA`) with `CameraAmbientSigmaFrac = 0.0`. Pin with real array-sensor + lens + bandpass-filter field trials in direct sun before enabling ambient variation in Phase 4 (US11).

### 3.6 Renderer Camera Geometry Sync (`coordinate-audit.md` F-14 note)
- `tools/renderer.cc` currently hardcodes `kCamOffsetY = 0.2032`, `kCamOffsetZ = -0.03175`, `kBeaconSepM = 0.772`, and default `CameraConfig{}`. Wire it to the consolidated `camera_config.h` / active config when Phase 1 updates the lens or mount so HUD overlays never silently drift from the sim.

---

## 4. Known Traps & Sequencing Rules

- **No M2 bake before 045 M1 baseline lands:** All tracker `.ini` files must repoint `TrackerSourceRun` to the fresh 045 M1 baseline (`autoc-m1`), verifying 1:1 seed-table parity under `TrackerChaseUseSourceScenarioSeed = 1`.
- **No M2 bake before 042 camera constants land (Gate G1):** Do not spend a full M2 bake on retired 040 lens assumptions.
- **No dmp schema break without extracting retained baselines first (FR-026):** `TrackerSignalMode` belongs in the as-run `.ini` / startup log unless a deliberate schema break extracts the 045 M1 source first.
- **Constitutional identity-stable beacon ordering:** `beacon_l_*` = port (`-y`), `beacon_r_*` = starboard (`+y`) always — never sort by image-plane `x`.
