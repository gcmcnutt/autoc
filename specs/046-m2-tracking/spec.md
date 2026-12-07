# Feature Specification: 046 M2 Tracking — Tuned Airframe, Camera-Updated M2 Dust-Off & Layered Vision Realism

**Feature Branch**: `046-m2-tracking`

**Created**: 2026-12-06

**Status**: Draft

**Input**: Dust off M2 vision-limited tracking on top of the verified `045-t3` M1 baseline and updated ACRO plant: (1) apply the slight Article 1 INAV pitch-FF (`70 → 50`) and mechanical pitch-reflex trim tweak for a second Article 1 M1 flight (plus optional Article 2 calibration & initial M1 flight) and mirror the flight-verified pitch stiffness/FF into the aircraft model; (2) dust off M2 training, eval, inspection, and renderer tooling using `045-t3` M1 elite trajectories as the target rabbit and `042` field-measured single-camera wing-leading-edge geometry; (3) train and validate a clean-camera (`PERFECT`, `100 m` range) M2 baseline that is plausible for virtual-target / synthetic-camera flight; (4) ease into realistic camera signal degradation via composable layers (signal quality, acquisition/coast timing toward `5–10 s` phase-kept coast across LOS, angular-rate smear, sky/terrain clutter) as `042` hardware moving-field data matures, feeding quantitative hardware requirements back into `042`; and (5) stage NN input cleanups step-by-step (cutting dead/oracle slots first, deferring history removal to controlled A/Bs).

---

## Clarifications

### Session 2026-12-07

- Pre-clarify scope confirmations: (1) new Xiao firmware + NN layout for M2 testing is acceptable (`045-final` stays pinned for M1 flights on Article 1/Article 2); (2) M2 eval suite can be tuned/finalized after initial M2 training runs; (3) M2 target trajectories come from `045-t3` M1 elite trajectories (realistic aircraft-flown speed variations), NOT real flight logs; (4) `firmware/beacon-receiver/` is reference-only inside `046`, with `046` M2 training/signal-layer results feeding quantitative requirements back onto hardware; (5) single camera mounted on the wing leading edge outside the prop circle is locked for `046` and the next phases.
- Q: Which single-camera lens configuration should serve as the primary optic for the Phase 3 clean-camera (`PERFECT`) M2 training bake? → A: The `042` Field Session 1 flight optic currently on the Raspberry Pi (`1.26 mm` ultra-wide + `850 nm` bandpass, `0.548°/px` M2-binned equidistant), keeping lens parameters configurable for future optics.
- Q: Should we cut the dead/oracle inputs (`SPECIFIC_ENERGY`, `SCORE_GRAD_*`) and settle the auxiliary span-predictor outputs (`7` vs `3` outputs) before the full Phase 3 `PERFECT` M2 bake, or keep Layout v4 first? → A: Direction is Option B (cut to oracle-free Layout v5 and retire the auxiliary predictor to `3` control-only outputs before the Phase 3 bake), gated on a planning-phase historical audit of why the auxiliary side-channel outputs were originally added (`038`/`040`/`041`) before finalizing deletion vs fixed-scale retention.
- Q: Should `046` include building and bench-verifying the Xiao virtual-target plus synthetic-camera flight path so an M2 controller can fly in `046`, or keep `046` simulation-only on M2? → A: Option C — implement and bench-verify the Xiao virtual-target + synthetic-camera M2 prototype in `046` (deferring the actual M2 flight to `047`), with cleanly separated Xiao build images for M1 vs M2 going forward as flights transition from M1 → M2-virtual → M2-real.
- Q: How should Layout v5 represent short tracking dropouts (`HOLD`) and target angular separation (`beacon_pair_span`) at the camera-to-controller interface? → A: Option B now (run `input_domain.py` on the first smoke and rescale `beacon_pair_span` / isotropic bearings only if a quiet dead band is measured; keep `HOLD` = blind sentinel in Layout v5/Phase 3), while keeping Phase 4's `HOLD` layer extensible toward an expanding-CEP uncertainty cone (Option C direction) once all-attitude coasting is evaluated.
- Q: What should be the concrete stopping bar for Phase 4's layered realistic camera signal track inside `046`? → A: Option A — start with math-perfect camera acquisition (`PERFECT`) to nail M2 fundamentals, then deliver a per-layer sensitivity matrix on the Phase 3 elite + quantitative `042` hardware-pushback table + one targeted mild-to-moderate realistic-layer M2 bake; richer environmental variations (e.g., daylight/sun-angle acquisition effects) remain future layers added as `042` field knowledge matures.

---

## Execution Order (Read Before Priorities)

The user stories below are ordered by **standalone value (P1–P3)**, while physical dependencies run in two coordinated tracks:

- **Hardware / Plant Track (parallel with Stage 1 M2 dust-off):** US1 (Article 1 Flight 2 tuned INAV + pitch-reflex trim; optional Article 2 cal/initial M1 flight; 2-line aircraft-model pitch stiffness & FF sync).
- **M2 Simulation & Training Track:** US2 (M2 dust-off, `045` source repoint, input-domain audit, Layout v5 / predictor decision) → US3 (consolidated `042` camera geometry, explicit `PERFECT` signal mode, renderer sync) → US4 (large-scale `PERFECT`-camera M2 bake on `045-t3` source + updated plant) → US5 (stepped, composable `REALISTIC` signal layers as `042` field measurements mature) → US6 (virtual-target / in-flight camera simulation readiness & optional step-by-step NN history cleanup A/B).

---

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Article 1 Tuned-ACRO Flight, Plant Sync & Optional Article 2 First Flight (Priority: P1)

An operator applies the slight pitch-axis tuning identified from the 2026-12-06 acceptance flight to Article 1 — mechanical pitch-up reflex/CG trim to clear the `−78 µs` manual glide bias and a lower pitch feed-forward gain (`fw_ff_pitch: 70 → 50`, with optional mild throttle-linked attenuation) — verifies calm pulse response in pilot ACRO first, and re-flies the existing `045-t3` M1 controller without retraining to eliminate the `2–3 Hz` pitch oscillation. Once verified in flight, the operator mirrors the confirmed pitch feed-forward and measured airframe pitch stiffness into the simulator aircraft model for `046` M2 training, and optionally brings Article 2 onto the same calibrated, tuned M1 flight baseline.

**Why this priority**: The M2 tracker inherits M1's inner ACRO loop and airframe dynamics directly. Closing the remaining `2–3 Hz` pitch / vertical-load gap on Article 1 with a minor INAV tweak and aligning the simulator's pitch stiffness prevents every `046` M2 bake from over-fitting to a `2.2 Hz` plant that is softer than the real aircraft (`2.7–3.2 Hz`).

**Independent Test**: Can be fully tested in a single Article 1 flight session (pilot ACRO pulse check + ≥ 4 engaged spans on the unchanged `045-t3` genome) evaluated with the canonical flight-gate and frequency-response tools, plus a 294-scenario sim regression check confirming the updated aircraft model preserves steady-turn response while matching the flight-measured short-period band.

**Acceptance Scenarios**:

1. **Given** Article 1 with mechanical pitch-reflex trim adjusted and `fw_ff_pitch` lowered from `70` to `50`, **When** the pilot flies manual glide and crisp pilot-ACRO pitch pulses at cruise and fast airspeeds, **Then** manual glide pitch stick offset is reduced toward neutral (`|trim| ≤ 30 µs`) and pilot-ACRO `±30 °/s` pitch pulses track closer to `1.0–1.5×` without `2.2–2.6×` overshoot while sustained turns remain responsive.
2. **Given** the same `045-t3` M1 controller engaged over ≥ 4 spans on tuned Article 1, **When** post-flight gate metrics are computed, **Then** roll `3–5 Hz` remains passing (`< 82 °/s`), tracking remains in-band (`≤ 10 m` median to rabbit), and `pitch 2–3 Hz` RMS and `1.5–5 Hz` normal load drop materially from `79.0 °/s` / `2.21 g` toward the `SC-002` (`≤ 51 °/s`) and `SC-005` (`< 1.88 g`) targets with zero safety or navigation faults.
3. **Given** the flight-confirmed pitch feed-forward and updated pitch stiffness applied to the simulator aircraft model, **When** the regression eval suite runs on `045-t3`, **Then** all builds and unit tests remain green and closed-loop pitch frequency response matches real flight in both the `0.5 Hz` steady-turn band and the `2.5–3.2 Hz` short-period band.
4. **Given** Article 2 calibrated to the same accelerometer, external compass, `GPS_ONLY`, `AIR_4G`, 2-GNSS, and tuned-ACRO standard, **When** Article 2 completes its initial M1 flight, **Then** its flight logs pass the same navigation-integrity, heading-alignment, and safety-flag checks independently of Article 1.

---

### User Story 2 - M2 Pipeline Dust-Off, `045` Source Repoint & Input/Predictor Readiness (Priority: P1)

An engineer brings the M2 tracker training, evaluation, and inspection pipeline up to full parity with the `045` M1 baseline after being dormant since `040`: repointing tracker configs to the pinned `045-t3` M1 source library, creating a fast M2 smoke configuration, fixing broken inspection and span-rate prediction scaling defects, auditing all M2 sensor input domains, and resolving the predictor-head and safe input-pruning decisions before committing compute to a full M2 bake.

**Why this priority**: M2 currently fails on startup due to a stale pre-schema-6 source pointer, carries an empirically dead (`r² ≈ 0`) auxiliary span-predictor head (`out[3..6]`) stealing ⅓ of lexicase pressure, has un-audited scaling across its 46 tracker-specific input slots, and retains ground-truth `SCORE_GRAD_*` slots that constitute an oracle hazard for real-sensor flight. Fixing these before training prevents wasting multi-day bakes on broken plumbing or silent dead inputs.

**Independent Test**: Can be fully tested on the desktop training host via unit/contract tests, a fast M2 smoke run against the pinned `045-t3` source library (verifying 1:1 scenario-seed parity and clean inspection output), and an automated input-domain report over all M2 sensor slots.

**Acceptance Scenarios**:

1. **Given** tracker training, eval, and smoke configurations repointed to the pinned `045-t3` M1 source run, **When** a fast M2 smoke run executes with local dump caching active, **Then** it completes with zero schema/version errors, zero S3 cache-miss errors on cached inputs, and 1:1 scenario-seed alignment between target trajectories and chase evaluations.
2. **Given** a tracker evaluation dump produced by the smoke run, **When** the tracker inspection tool reads either an S3 run in `autoc-m2` or a local zstd-compressed dump, **Then** it resolves the tracker bucket correctly and decompresses `.dmp.zst` transparently without version-mismatch errors.
3. **Given** a fresh M2 smoke tick dump, **When** the input-domain audit inspects every M2 input slot, **Then** every slot's spread, saturation fraction, and sentinel behavior is reported, and any dead-band or unscaled tracker slot (`beacon_pair_span`, `span_rate`, bearings) is either confirmed well-conditioned or normalized with isotropic angular preservation.
4. **Given** the historical predictor-head audit (`research.md` R1: `r² = 0.00%–0.06%`, `4.6–8.5×` worse than persistence), **When** Layout v5 is locked for training, **Then** `SPECIFIC_ENERGY`, ground-truth `SCORE_GRAD_X/Y/Z`, and the 4 dead auxiliary span-predictor outputs (`out[3..6]` + `EnablePredictorHead`) are cleanly removed (`49` M1 / `70` M2 inputs, `3` control-only outputs), `craft_hist_8` is retained per `045` `T112e` evidence, and matching unit tests and Layout v5 signatures pass.

---

### User Story 3 - Consolidated Field-Measured Camera Geometry, `PERFECT` Signal Mode & Renderer Sync (Priority: P1)

An engineer updates the simulator's camera geometry and visual renderer using the merged `042` optical measurements: consolidating angular pixel scale to a single authoritative configuration, supporting the measured equidistant lens geometry at a clean `100 m` geometric detection envelope with verified airframe obstruction, introducing an explicit `TrackerSignalMode` (`PERFECT` vs `REALISTIC`, with no silent default), and synchronizing the renderer's camera HUD to the active configuration so simulated vision can be inspected accurately.

**Why this priority**: Training M2 on retired `040` lens assumptions or with hardcoded renderer overlays hides real geometry failures (field-of-view exits, occlusion blind spots, shared-pixel ambiguities). An explicit `PERFECT` mode cleanly isolates geometric observability and control from optical signal noise, giving a trustworthy reference baseline.

**Independent Test**: Can be fully tested via projection/obstruction/config contract tests (including Mars Climate Orbiter sign-and-magnitude checks), startup fail-loud checks on missing `TrackerSignalMode`, and rendering a tracker smoke dump to visually verify FOV boundaries, mount offset, airframe occlusion, and beacon lock/hold overlays match the simulator exactly.

**Acceptance Scenarios**:

1. **Given** camera angular resolution consolidated to a single configuration source, **When** a user configures either the `042` `1.26 mm` wide-field optics (`0.548°/px`, equidistant) or the `1.8 mm` optics (`0.304°/px`, `97.3° × 60.8°`), **Then** simulator projection, pixel quantization, obstruction checks, and renderer HUD all reflect the exact configured lens without duplicated hardcoded constants.
2. **Given** `TrackerSignalMode` omitted from a tracker configuration file, **When** training or evaluation starts, **Then** startup fails loudly rather than silently defaulting to a signal mode; when set to `PERFECT`, startup logs and records the mode, and every geometrically visible, unobstructed beacon within `100 m` reports locked high-confidence observations (`CEP = 0.02`, no CDMA penalty, signal drop gates off) while FOV limits, behind-camera culling, airframe obstruction, and shared-element geometry remain active.
3. **Given** measured chase-airframe obstruction geometry enabled (`wing` thin slab, `nose`, and `prop` disc), **When** rays pass through the wing or nose vs clear forward sectors, **Then** opaque structures block beacons accurately without false blocking at the leading-edge camera mount, and the renderer displays matching obstruction/FOV boundaries.

---

### User Story 4 - Large-Scale `PERFECT`-Camera M2 Training & Flight-Plausibility Validation (Priority: P1)

A researcher runs a full-scale M2 neuroevolution bake in `PERFECT` camera mode on the pinned `045-t3` M1 source library and updated ACRO plant, evaluates the resulting controller across tracking, reacquisition, smoothness, and generalization/brittleness tiers, visually verifies behavior in the renderer, and pins the resulting baseline in `autoc-m2` as the reference for both realistic signal layering and future virtual-target flight.

**Why this priority**: This directly answers the core `046` question — whether vision-limited M2 tracking achieves plausible, flight-worthy pursuit and blind-gap reacquisition on the honest `045` ACRO plant before adding optical signal noise — and establishes the pinned baseline every subsequent camera-realism experiment is measured against.

**Independent Test**: Can be fully tested by executing the detached M2 bake via `scripts/train.sh`, running the M2 eval suite (including bitwise tier-0 replay, novel/random target paths, and `0.8×/1.0×/1.2×` environmental sensitivity), inspecting rendered trajectories, and verifying the S3 `retain=keep` pin and evaluation report.

**Acceptance Scenarios**:

1. **Given** the `PERFECT`-camera M2 configuration on the pinned `045-t3` source library and updated plant, **When** a full M2 bake runs to convergence via `scripts/train.sh`, **Then** training runs cleanly on the local dmp cache with zero worker crashes/hangs and converges to a low-crash, smooth tracking policy.
2. **Given** the elite M2 controller evaluated on the fixed eval suite, **When** tier-0 reproduction, unseen target scenarios, and `0.8×/1.0×/1.2×` environmental sensitivity tiers complete, **Then** tier-0 reproduces bitwise identically (`Δ = 0`), crash rate stays near-zero across nominal and unseen target flights, ACRO control smoothness remains comparable to `045-t3` M1, and blind-gap reacquisition behavior looks physically plausible in the renderer.
3. **Given** the validated `PERFECT`-camera M2 elite, **When** promoted as the Phase 3 baseline, **Then** its checkpoint is explicitly pinned `retain=keep` in `autoc-m2` and recorded in `046` documentation alongside tracking occupancy, per-step error, reacquire time, and smoothness metrics.

---

### User Story 5 - Composable Layered Realistic Camera Signal (Easing Toward `042` Hardware Reality) (Priority: P2)

A researcher layers realistic optical signal behavior onto the `PERFECT`-camera M2 baseline **one independent, configurable layer at a time** — reflecting `042` measurements as directional guidance while keeping parameters tunable as real camera frame rates, clock sync (`5–10 s` phase-kept coast across LOS), and moving-field hardware tests mature — so each degradation's exact impact on M2 tracking and reacquisition can be isolated and understood without prematurely over-constraining training to today's bench snapshot.

**Why this priority**: Real flight cameras will experience finite acquisition latency, coast expiration, motion smear, and sky-vs-terrain clutter, yet `042` hardware is still actively evolving (higher fps, improved clock sync, moving-field trials). Composable layers let us measure the exact cost of each optical effect cleanly, iterate parameters as new field data arrives, and train progressively harder M2 policies without blocking clean-camera progress.

**Independent Test**: Can be fully tested via deterministic unit tests for each signal layer in isolation, zero-bake evaluation of the Phase 3 `PERFECT` elite across individual layers (measuring sensitivity per layer), and at least one targeted realistic-layer training/eval comparison against the pinned Phase 3 baseline.

**Acceptance Scenarios**:

1. **Given** `TrackerSignalMode = REALISTIC` with independent per-layer configuration knobs, **When** each layer is enabled individually on top of the `100 m` geometric baseline — (a) `1/r²` SNR quality + `q_fix`/HOLD semantics, (b) acquisition word length & warm-coast window (supporting `5–10 s` phase-kept coast scenarios as well as shorter coast windows), (c) image-plane angular-rate lock knee, and (d) sky-vs-terrain (look-down elevation) backdrop clutter — **Then** each layer behaves deterministically (preserving bitwise replay) and can be turned on or off cleanly via config without code edits.
2. **Given** the pinned Phase 3 `PERFECT` elite evaluated across each single layer and combined mild-to-moderate realistic presets, **When** evaluation metrics are compared against the Phase 3 baseline, **Then** a clear per-layer cost table reports the delta in tracking occupancy, reacquire time, and crash rate, identifying which hardware improvements (e.g., `5–10 s` coast sync vs higher fps vs emitter power) buy the largest closed-loop M2 gain.
3. **Given** a realistic-signal M2 training run with selected layers enabled, **When** evaluated against the Phase 3 baseline on the same realistic suite, **Then** the trained policy measurably adapts to the active signal constraints (e.g., gentler turn rates during reacquire or better blind-coast recovery) and is documented with explicit signal-layer provenance.

---

### User Story 6 - Xiao Virtual-Target + Synthetic-Camera Bench Prototype & Optional NN Cleanup (Priority: P3)

An engineer implements and bench-verifies a cleanly separated M2 Xiao firmware image running an onboard virtual-target + synthetic-camera path (independent of the M1 Xiao build image, relying on zero ground-truth `SCORE_GRAD_*` oracle inputs) so the M2 flight harness is bench-ready for `047` test flights without requiring a second live aircraft or flight camera yet, and optionally runs controlled step-by-step ablations on candidate NN input cleanups (such as removing craft history or oldest lag slots) once a working M2 baseline exists.

**Why this priority**: Cleanly separating M1 and M2 Xiao images and bench-verifying the virtual-target synthetic-camera path in `046` de-risks the transition from M1 flights → M2-virtual flights (`047`) → M2-real flights while physical `042` camera tests run in parallel. Keeping NN history pruning strictly optional and gated by controlled retrain A/Bs protects `046` from destabilizing M2 during bring-up.

**Independent Test**: Can be tested independently via (a) building both cleanly separated M1 and M2 Xiao images (`pio run`) within RAM/flash/20 Hz cycle budgets and running a powered bench verification of the M2 synthetic-camera + virtual-target loop (checking projection signs, identity-stable port/starboard mapping, and flight-log capture), and (b) running a bounded 200-gen retrain A/B if any candidate history/lag pruning is explored.

**Acceptance Scenarios**:

1. **Given** a trained `046` M2 genome using Layout v5 and cleanly separated M1/M2 Xiao firmware build targets, **When** both images compile and the M2 image runs a bench verification with a virtual target + synthetic camera (props off), **Then** both images build cleanly within Xiao RAM/flash/20 Hz timing budgets, the M2 path produces Mars-Climate-Orbiter-verified synthetic beacon observations with zero dependency on `SCORE_GRAD_*` or `FitnessComputer`, and the harness is ready for `047` flight testing.
2. **Given** a working Phase 3 M2 baseline, **When** an optional step-by-step NN input cleanup (e.g., pruning `craft_hist_8` or oldest beacon lag slots) is tested via a controlled retrain A/B, **Then** any pruned layout is adopted only if it matches or beats the baseline across tracking, reacquisition, smoothness, and crash rate under full latency/noise variations.

---

### Edge Cases

- **Missing or ambiguous `TrackerSignalMode`:** Any tracker training or eval config that omits `TrackerSignalMode` (or sets an unknown value) MUST fail loudly at startup rather than silently falling back.
- **Stale or mismatched `TrackerSourceRun`:** Pointing at a pre-schema-6 dump, missing S3 object (with cache-miss fail-fast active), or mismatched scenario count MUST fail loudly with the exact version/key diagnostic (Constitution V & VIII.6).
- **Single-beacon vs dual-beacon visibility & shared pixel:** When only one beacon is visible, or both land on the same pixel (`shared_element_px`), pair-derived features (`beacon_pair_span`, `span_rate`, `target_tilt_sin/cos`) MUST cleanly apply their defined gating/sentinels without NaNs, sign flips, or silently feeding stale values as fresh.
- **Beacon identity under crossing or inverted target roll:** Port (`-y`, Code A) and starboard (`+y`, Code B) MUST remain identity-stable regardless of image-plane left/right ordering (never sorted by screen `x`).
- **Extreme image-plane angular rates & prolonged blind gaps:** When angular rate exceeds the active realistic layer's tracking knee or target exits FOV beyond the coast window, state transitions (`TRACKING → HOLDING → SEARCHING`) MUST remain bounded, deterministic, and cleanly reset across scenario boundaries with zero cross-scenario state leakage.
- **Mixed hardware articles (Article 1 vs Article 2) & 59 Hz blackbox tooling:** Post-flight compass/heading analysis MUST handle `59 Hz` (`blackbox_rate_denom = 32`) logs without returning false "no straight & level samples", and Article 2 logs MUST be evaluated against Article 2's own configuration of record.

---

## Requirements *(mandatory)*

### Functional Requirements

#### Track A — Hardware Flight Tuning & Plant Parity
- **FR-001**: Article 1 Flight 2 MUST evaluate mechanical pitch-up reflex/CG trim (clearing the `−78 µs` manual glide bias) and tuned INAV pitch feed-forward (`fw_ff_pitch: 70 → 50`, with optional mild throttle attenuation) in pilot ACRO before engaging the unchanged `045-t3` M1 controller, and record all read-back configuration diffs and post-flight gate metrics.
- **FR-002**: Once Flight 2 confirms the tuned ACRO parameters in the air, the aircraft simulation model (`hb1_streamer.xml`) MUST be updated with the measured pitch stiffness alignment (`Cm_a: −0.55 → −0.85`, `Cm_de: −0.36 → −0.52`, preserving steady-turn gain) and confirmed pitch feed-forward (`kFF: 2.258 → 1.613`), synced 1:1 with `xiao/inav-hb1.cfg`, with automated unit/regression verification.
- **FR-003**: Post-flight heading analysis tooling (`nav_heading_check.py`) MUST support `59 Hz` (`denom = 32`) blackbox sample rates accurately so Article 1 Flight 2 and Article 2 initial flights verify compass alignment without manual threshold edits.
- **FR-004**: Article 2 (`HGLRCF722LITE`) calibration and configuration (`xiao/inav-hb1-art2.cfg`), when executed during `046`, MUST follow the same read-back verification, bench gate, and independent flight-report discipline established in `045`.

#### Track B — M2 Pipeline Dust-Off, Layout v5 & Input/Predictor Integrity
- **FR-005**: All tracker training, evaluation, and new smoke configurations (`autoc-tracker.ini`, `autoc-eval-tracker.ini`, `autoc-eval-tracker-visual.ini`, `autoc-basic-m2.ini`) MUST repoint `TrackerSourceRun` to the pinned `045-t3` M1 baseline (294 train + 49 novel eval trajectories) with full `045` Phase 0c/0d parity settings intact (`OobCrashPenaltyWeight = 10.0`, `ExpectedScenarioCount = 294`, `AeroStandardPath3 = randomA`, `RandomPathSeedA = 12345`, `VariationRampStep = 0`).
- **FR-005a (Topology-independent source library)**: Before cutting over Layout v4 → v5 (which fail-loud rejects v4 `AircraftState` dumps per Constitution V), `045-t3`'s trajectories MUST be exported into a compact, topology-independent `SourceTrajectoryLibrary` artifact (`.srctraj.zst`, carrying only `{scenarioList, trajectories[simTimeMsec, pos, quat, vel], runConfig}` with zero `NNInputs`/`NNOutputs`), and `loadSourceDmp` MUST load `.srctraj.zst` natively alongside current-layout `.dmp.zst` so future M1 input-layout changes never orphan M2 source libraries.
- **FR-005b (M2-vs-M1 plumbing parity — shared airspace, independent chase, unified IMU/camera frames, source-length crash padding)**:
  1. When `TrackerChaseUseSourceScenarioSeed = 1`, chase MUST share **only `subseeds.wind`** (same wind speed, direction, turbulence, gusts, and thermals) with the M1 source while drawing **independent** chase `entry`, `craft`, `camera`, `rabbit` (crash-hull), and `simNoise` from the M2 scenario seed; nominal chase spawn MUST anchor `1.5 × effectiveTrail_m` (`4.5 m`) behind `source[0]` along target velocity plus chase's independent entry dither, clamped inside `computeEntrySafeBounds(flightArena)`.
  2. M2 MUST apply the exact same `applyBoardAlignToQuat(q)` to `aircraftState.orientation` as M1 (removing the `trackerActiveTick ?` special-case that caused IMU-vs-attitude frame mismatch and dead `CraftCompassYawSigmaDeg` in M2), while passing true airframe `q_true` explicitly into `CrrcsimTrackerHelper` for wing-mounted camera raycasting and `lastCameraView_`.
  3. Crash-safe padding (`E1a` + `control_effort`) and `steps_total` in `computeSingleScenarioScore` MUST use each scenario's true `sourceTickCount` (capped at `maxSimTicks`) in tracker mode instead of dummy `pathList[i]` length, with verified bitwise parity between `EvalResultsLite` and full `computeScenarioScores`.
- **FR-006**: `tracker_dmp_inspect` MUST honour `S3Bucket` (`autoc-m2`) rather than `TrackerSourceBucket` when inspecting M2 dumps, and MUST transparently detect and decompress zstd-compressed local `.dmp.zst` files (Constitution V).
- **FR-007**: Per the planning-phase historical audit (`research.md` R1: `040` t1 `r²(Δspan) = 0.00%–0.06%`, `4.6–8.5×` worse than persistence), the auxiliary span-predictor side-channel outputs (`out[3..6]`), `computeSpanPredictionError`, `prediction_score` lexicase axis, and `EnablePredictorHead` config key MUST be retired cleanly (`7 → 3` control-only outputs) in Layout v5 before Phase 3 training (Constitution III).
- **FR-008**: The system MUST provide an automated input-domain audit (`input_domain.py`) reporting min/max/spread/p05/p95/saturation/sentinel rates for every M2 input slot from a tracker tick dump; rescaling of `beacon_pair_span` (e.g., normalized `log(span)`) or bearings MUST be data-gated on measured dead bands, preserve angular isotropy (single shared scale for `x` and `y`), and evaluate `1/r` span compression explicitly.
- **FR-009**: Before the full Phase 3 `PERFECT`-camera bake, Layout v5 input cleanup MUST remove `SPECIFIC_ENERGY` and ground-truth `SCORE_GRAD_X/Y/Z` (eliminating the M2 oracle hazard and unused Xiao cone-gradient code) while keeping `craft_hist_8` per `045` `T112e` evidence and keeping `HOLD` as the blind sentinel for Phase 3, updating the layout signature and all consumers atomically with zero compatibility shims (Constitution III & V).

#### Track C — Camera Geometry, Layered Signal Model & Renderer Sync
- **FR-010**: Camera angular scale (`CameraDegPerPixel`) and mount/beacon geometry MUST be consolidated to a single authoritative configuration definition consumed by simulation projection, airframe obstruction, and the visual renderer (`tools/renderer.cc`), eliminating duplicate hardcoded constants.
- **FR-011**: The camera model MUST remain single-camera (`CameraCount = 1`) mounted on the wing leading edge outside the propeller disc, supporting equidistant (`f·θ`) projection with `042`'s Field Session 1 flight optic currently on the Raspberry Pi (**`1.26 mm` ultra-wide + `850 nm` bandpass, `0.548°/px` M2-binned**) as the primary `046` training optic (while keeping pixel pitch and resolution configurable for other optics such as `1.8 mm` `0.304°/px`), an explicit geometric detection envelope (`100 m` default), and verified 3-primitive chase-airframe obstruction (`wing`, `nose`, `prop` disc), verified by sign-and-magnitude unit tests (Mars Climate Orbiter rule).
- **FR-012**: Tracker simulation MUST require an explicit `TrackerSignalMode = PERFECT | REALISTIC` configuration key (no silent default, logged at startup, recorded in as-run config; Constitution VII). In `PERFECT` mode, every geometrically visible, unobstructed beacon within range MUST report locked high-confidence quality (`TRACKING`, `q = 9`, `CEP = 0.02`, no CDMA penalty) while geometric gates (FOV, behind-camera, airframe obstruction, shared-element) stay active.
- **FR-013**: In `REALISTIC` mode, signal degradation MUST be decomposed into independent, deterministic, config-driven layers that can be enabled one at a time on top of the geometric baseline: (1) `1/r²` SNR quality & `q_fix`/HOLD behavior (defaulting to blind sentinel during `HOLD`, with an extensible option for expanding-CEP coasting uncertainty cones under all-attitude motion), (2) acquisition word length & warm-coast window (supporting `5–10 s` phase-kept coast across LOS as well as tighter coast values), (3) image-plane angular-rate motion smear / lock knee, and (4) sky-vs-terrain (look-down elevation) backdrop clutter. Every layer MUST preserve bitwise replay determinism (Constitution I & VI) and reset cleanly at every scenario boundary.
- **FR-014**: The visual renderer (`tools/renderer.cc`) MUST display the active configured camera FOV, mount/obstruction geometry, and per-beacon tracking/hold/blind state accurately from the recorded dump and configuration.

#### Track D — M2 Training, Evaluation & Virtual-Target Flight Readiness
- **FR-015**: Full M2 training runs MUST launch exclusively via `scripts/train.sh` after passing the pre-run build and unit-test gate (Constitution II, IV, IX), write through the local dmp cache, tag ephemeral dumps `retain=expire`, and explicitly pin milestone baselines `retain=keep` in `autoc-m2` with repo-recorded provenance (Constitution VIII).
- **FR-016**: M2 evaluation MUST produce a standardized report covering bitwise tier-0 replay, unseen/random target generalization, `0.8×/1.0×/1.2×` environmental sensitivity, tracking occupancy, per-step error, blind-gap reacquire time, crash rate, and ACRO control smoothness — explicitly recording active lens and signal-layer configuration.
- **FR-016a (Full M1+M2 PNG & analytics parity)**: `tools/dmp_dump.cc` tracker `--csv-only` MUST retire `spP1..spdR` and emit `dist,along,mult` (matching M1's common columns while retaining unscaled `Es_m,Ps_mps,bClR_ms`), and `scripts/generate_pngs.sh m2` + `src/analytics/` (`regime_control.py`, `g_load.py`, `tracking_by_wind.py`, `tracking_by_path_progress.py`, `input_investment.py`, `intercept_analysis.py`, `score_by_path.py`, `plot_gen_diag.py`) MUST run cleanly end-to-end on Layout v5 M2 runs (retiring `predictor_analysis.py`, fixing `TimeLimit` non-crash classification, parsing `kTrackerInputMeta`, and updating `3.0 m` `FitGoalAlong` refs).
- **FR-017**: The Xiao build MUST support two cleanly separated firmware images — M1 (for Article 1/Article 2 M1 flights) and M2 virtual-target + synthetic-camera (for M2 bench verification in `046`, deferring actual M2 flight to `047`) — so M2 synthetic-camera projection, identity-stable port/starboard mapping, and Layout v5 inference can be compiled and bench-verified without disturbing M1 flights, while optional NN history-cleanup ablations remain strictly non-blocking to Phase 3 M2 training.

### Key Entities

- **Source Flight Library (`045-t3` M1 `.srctraj.zst` exported from `gen9200.dmp.zst`)**: Topology-independent pinned target-aircraft trajectories and scenario wind seeds (`294` train + `49` novel eval) driving M2 pursuit scenarios without coupling to M1's `NNInputs` layout version.
- **Camera & Obstruction Configuration**: Single-source optical geometry (equidistant pixel pitch, sensor resolution, mount offset/orientation, `100 m` detection envelope, and 3-primitive chase-airframe obstruction geometry) shared across simulator and renderer.
- **Layered Signal Profile (`TrackerSignalMode` + Layer Knobs)**: Explicit, recorded perception fidelity profile separating `PERFECT` geometry from composable `REALISTIC` layers (SNR/`q_fix`/HOLD, acquisition & `5–10 s` coast window, angular-rate knee, sky-vs-terrain backdrop clutter).
- **M2 Tracker Policy & Layout v5**: Oracle-free recurrent NN controller mapping identity-stable port/starboard beacon history + shared craft state (retaining `craft_hist_8`, removing `SPECIFIC_ENERGY` and `SCORE_GRAD_*`) to 20 Hz ACRO rate commands.
- **Flight Article Baseline (Article 1 / Article 2)**: Calibrated aircraft + tuned INAV ACRO config (`fw_ff_pitch`, trim, `rc_expo = 65`, `GPS_ONLY`, `AIR_4G`, external compass) verified by blackbox + Xiao v7 flight logs.

---

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001 (Article 1 Flight 2 pitch calming)**: On tuned Article 1 (`fw_ff_pitch = 50` + mechanical pitch-reflex trim) flying the unchanged `045-t3` M1 controller, `pitch 2–3 Hz` RMS drops by ≥ 25% from `79.0 °/s` (targeting `≤ 51 °/s`), `1.5–5 Hz` normal load drops toward `< 1.88 g`, roll `3–5 Hz` remains `< 82 °/s`, median rabbit distance remains `≤ 10 m`, and zero nav/safety faults occur.
- **SC-002 (Plant parity)**: Updated aircraft model matches real flight closed-loop pitch gain within `±15%` across both the `0.5 Hz` steady-turn band and `2.5–3.2 Hz` short-period band while keeping `0/294` crashes on `045-t3`.
- **SC-003 (M2 pipeline health)**: End-to-end M2 smoke run, `input_domain.py` audit, `tracker_dmp_inspect`, renderer playback, and 100% of unit/contract tests pass with zero stale source errors, zero unannotated type-domain violations (Constitution VI), and verified fail-loud behavior on missing `TrackerSignalMode`.
- **SC-004 (`PERFECT`-camera M2 baseline quality)**: The pinned Phase 3 `PERFECT`-camera M2 controller achieves bitwise tier-0 reproduction (`Δ = 0`), `≤ 2%` crash rate across nominal and unseen target scenarios, smooth ACRO commands (comparable to `045-t3` M1 without rail-slamming), reliable blind-gap reacquisition, and visually plausible pursuit behavior in the renderer.
- **SC-005 (Layered signal-cost visibility & hardware pushback)**: Evaluating the pinned Phase 3 baseline across each individual `REALISTIC` signal layer produces a complete, deterministic per-layer cost table (tracking occupancy, reacquire time, crash rate) plus a concrete `042` hardware-pushback summary (quantifying coast-sync, rate-ceiling, and backdrop levers), and one targeted mild-to-moderate realistic-layer M2 bake measurably recovers performance under active signal constraints.
- **SC-006 (Zero-oracle Xiao M2 bench readiness)**: Both cleanly separated M1 and M2 Xiao firmware images compile within existing RAM, flash, and 20 Hz timing budgets, the M2 image uses zero ground-truth `SCORE_GRAD_*` inputs, and the onboard virtual-target + synthetic-camera prototype passes powered bench verification (sign/magnitude parity with simulator projection) ready for `047` flight testing.

---

## Assumptions

- **M1 source baseline is fixed (no flight-log target ingestion):** `045-t3 g800` (`s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`, `weight_id = f9e3217988972c2e`), exported pre-break to topology-independent `SourceTrajectoryLibrary` `.srctraj.zst` artifacts (`FR-005a`), is the authoritative M1 target-trajectory library for `046`, providing realistic aircraft-flown speed and maneuver variations compared to synthetic pathgen rabbits.
- **Single wing-leading-edge camera & reference-only receiver firmware:** `046` stays single-camera (`CameraCount = 1`, leading edge outside the prop circle) and treats merged `firmware/beacon-receiver/` as read-only reference; `046` M2 training and signal-layer sensitivity results may publish quantitative requirements pushing back onto `042` hardware (e.g., coast sync duration, rate ceiling, FOV).
- **Separate M1 vs M2 Xiao firmware:** Article 1 Flight 2 and Article 2 initial M1 flights run the pinned `045-final` Layout v4 Xiao firmware (`045-t3 g800`); M2 testing on Xiao is permitted a clean new Layout v5 firmware and NN binary without M1 backward compatibility.
- **M2 eval suite refined post-training:** Initial M2 training uses the repointed `autoc-eval-tracker.ini` and `dmp-dump` / `tracker_dmp_inspect` metrics; full multi-tier M2 eval-suite tuning happens once the Phase 3 `PERFECT` M2 bake produces real trajectories to calibrate against.
- **ACRO + `rc_expo = 65` remains the shared control interface:** Both M1 and M2 (and both Article 1 and Article 2) fly the same 20 Hz ACRO rate interface; the optional `MANUAL` vs `ACRO` 200-gen sim A/B from `BACKLOG.md` is not a prerequisite to starting `046`.
- **`042` hardware measurements are evolving:** Real camera frame rates, clock-sync stability (`5–10 s` phase-kept coast across LOS), ego-motion registration, and moving-field sky/terrain measurements will continue maturing in parallel with `046`; `046` models math-perfect dots-and-error-circles on the ego-centered camera sphere (`100 m` range) cleanly first, keeps all realistic signal knobs parameterized so new measurements drop in as config updates rather than code rewrites, and defers richer environmental variations (such as daylight/sun-angle variation affecting acquisition) to post-`046` iterations once real camera field data warrants them.
- **Shadow IMU stays deferred:** Per `045` `T069` / `outcome.md`, INAV `GPS_ONLY` + `AIR_4G` + 2-GNSS + external mag satisfies navigation integrity for `046` flights; US6 shadow IMU remains in `specs/BACKLOG.md`.
- **Two-aircraft live-beacon flight is post-`046`:** Real optical closed-loop flight with two live aircraft (*M2 Flight Phase 2*) follows moving-field `042` camera validation in a later feature; `046` prepares the controller, plant, and optional virtual-target path so that transition is clean.
