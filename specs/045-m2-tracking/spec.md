# Feature Specification: 045 — M1 Platform Cleanup, Sim-Real Parity, Safety & Fresh M1 Baseline

**Feature Branch**: `045-m2-tracking` *(branch name kept for continuity; M2 tracking phases moved to [046](../046-m2-tracking/README.md) on 2026-11-30)*
**Created**: 2026-11-10 | **Rescoped**: 2026-11-30 | **Updated**: 2026-12-03 *(Phase 0d pre-`t3` objective & control-interface cleanup)*
**Status**: In Progress (Phase 0c parity/safety sweep & T111b latency/perf upgrade landed; Phase 0d objective & control-interface cleanup active before `045-t3`)
**Input**: Operator scoping 2026-11-08 → 2026-11-12, the 2026-11-30 end-to-end audit ([`coordinate-audit.md`](coordinate-audit.md)), the 2026-12-03 `045-t2-m1` postmortem ([`t2-m1-postmortem.md`](t2-m1-postmortem.md)), and the seed in [README.md](README.md). This document is *what*, and governs where they differ.

---

## READ-FIRST — document order

| document | role |
|---|---|
| **spec.md** (this) | **governs.** Scope, execution order, requirements, acceptance. |
| [`coordinate-audit.md`](coordinate-audit.md) | 2026-11-30 end-to-end coordinate, unit, polarity & sim-real parity audit (F-01–F-17 + 9 doc findings). |
| [`t2-m1-postmortem.md`](t2-m1-postmortem.md) | 2026-12-03 `045-t2-m1` Gen-367 postmortem diagnosing the `smix`-PWM rail-slamming regime and motivating Phase 0d. |
| [README.md](README.md) | derivation of record: the front tasks, the N1–N6 / B1 pre-tasks, the INAV setting inventory by class. |
| [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md) | **M2 tracking (deferred from 045 on 2026-11-30):** former 045 US8–US11 + M2 audit/backlog items (F-13a, FR-022, 041 predictor, occlusion/`SignalAmbientKnee`). |
| [`../044-m1-craft-history/outcome.md`](../044-m1-craft-history/outcome.md) | what 044 established; prior flight baseline (`044-t1 g800`). |
| [`../044-m1-craft-history/flight-analysis-20261108.md`](../044-m1-craft-history/flight-analysis-20261108.md) | § 6–7: the faulted nav estimate Phase 0 responds to. |

---

## Why this feature exists

The policy flies a path defined in the navigation frame fixed at engage. **INAV's navigation estimate failed under the policy on every ACRO-era flight**: vertical divergence of 58–101 m, and on 11-08 a 2.3 s horizontal freeze followed by a 105 m reset, with attitude off 10–25° in hard manoeuvres. Phase 0 addressed the infrastructure, download workflow, drift measurement, blackbox visibility, and initial bench calibration.

On **2026-11-30**, a full-stack coordinate, unit, polarity, and sim-vs-real parity audit ([`coordinate-audit.md`](coordinate-audit.md)) uncovered 1 critical flight-safety bug (**F-01**: truncated `BOXFAILSAFE` bit on Xiao), 3 high-severity defects (**F-02** external compass board-alignment hazard, **F-03** 12 dead IMU craft-variation globals, **F-04** sibling `.ini` drift), masked CRRCSim sign/unit bugs (**F-05**, **F-06**, **F-07**, **F-11**), sim-vs-real dynamics parity gaps (**F-08** throttle deadzone/idle-step & `craftThrustTau`, **F-09** elevon `smix ±100` saturation, **F-10** ACRO 25 Hz gyro LPF placement), diagnostic/renderer bugs (**F-14**–**F-17**), and major drift in `docs/COORDINATE_CONVENTIONS.md`.

Rather than layering M2 tracking onto a pre-parity simulator and pre-fix safety stack, **045 is rescoped to finish the M1 foundation cleanly**:
1. Close remaining Article 1 hardware calibration & config items (including **F-02** external compass alignment and outdoor GNSS/mag cal) **before flight**.
2. Land the full M1 sim-real parity, config hygiene, entry position dither, INAV/Xiao safety (F-01, L2/L3/L4/L6/L8/C1 — L9 INAV IWDG reverted/deferred, flight log v7 `timestamp_us`), renderer, and documentation fixes — every coordinate/sign/unit/polarity tweak proven by an automated unit/sim cross-check test AND every hardware-facing tweak gated by an explicit bench check ("Mars Climate Orbiter rule").
3. Train and fly a **fresh parity-verified M1 800-gen baseline** (`retain=keep` in `autoc-m1`) as the clean source for **[`046-m2-tracking`](../046-m2-tracking/README.md)**, where all M2 phases (former US8–US11) now live.

### Decisions already made (not reopened)

- **2026-11-30 rescope (operator):** 045 is now M1 platform cleanup, sim-real parity, safety hardening, hardware calibration, and a fresh M1 baseline + flight. Former M2 phases (US8–US11) move to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).
- **Mars Climate Orbiter rule (operator 2026-11-30):** Every coordinate, sign, unit, or polarity tweak MUST have an automated unit/sim cross-check test proving BOTH sign and unit magnitude, and every hardware-facing tweak MUST have an explicit bench verification check before flight.
- **Safety ladder & staged hardware roll-out:** Code changes for F-01, L2/L3/L4/L6/L8/C1 (L9 INAV IWDG reverted/deferred; watchdog lives on Xiao L6 only), and flight log v7 are built and compile/test-verified now; on real hardware they are **bench-tested and flashed/flown in staged steps** (never flashing untested structural changes together without bench sign-off). Pilot escape during autoc remains **RC9 override OFF** (`BOXMSPRCOVERRIDE`), NOT RC6 MANUAL.
- **Estimator fault detection remains advisory** (blackbox + offline flags; flight log v7 also records `timestamp_us` + semantic `status_flags` for direct transport-delay and failsafe visibility).
- **The 044 SC-002 pitch 2–3 Hz miss** is carried in [BACKLOG](../BACKLOG.md) § 044 deferrals; the fresh 045 M1 bake on the parity-fixed sim (F-08/F-09/F-10/F-11 + F-03 IMU variations + entry dither) will provide a clean re-read.
- Article 2 flies only if it is ready and the weather allows. Its absence does not block any gate.

---

## Execution order *(governs task ordering — not the story priorities)*

| phase | content | stories | exits through |
|---|---|---|---|
| **0a — front tasks** *(done)* | write-through dmp cache; fast, resumable BLE v2 log download + USB dump | US1, US2 | — (merged) |
| **0b — pre-tasks & Article 1 cal** *(in progress)* | N1 drift report (done); INAV config review & role study (done); remaining Article 1 hardware cal (gyro scale, **F-02 external compass alignment**, outdoor GNSS/mag cal, mount/EMI checks, `inav-hb1.cfg` writeback); blackbox B1 fields + sat-block test; safety before-record & pilot brief (done) | US3, US4, US5, US7-A | **G1 — hardware cal & pre-flight readiness** |
| **0c — M1 parity, config, safety & doc sweep** *(done, 2026-11-30 → 12-02)* | CRRCSim/ACRO parity (F-03, F-05–F-11, F-13c, F-16–F-17); `.ini` sync (F-04), entry position dither, `inih` hardening, renderer/protocol fixes (F-14, F-15); INAV/Xiao safety (F-01 semantic flags, L2/L3/L4/L6/L8/C1 — L9 INAV IWDG reverted/deferred, F-13b, boot-hang fix, `embedded_pathgen_selector.h`, flight log v7 `timestamp_us`, `inav-bench.cfg` `smix ±100`); `COORDINATE_CONVENTIONS.md` rewrite; latency/IMU parity & ~2× speedup (`T111b`); automated sign/unit tests | US8, US9 | **G1b — desktop build/ctest + Xiao/INAV compile green** *(done)* |
| **0d — Objective & control-interface cleanup** *(active, 2026-12-03)* | Post-`t2-m1` redesign before `045-t3`: INAV native `rc_expo` on `control_profile 1` (modeled bit-for-bit in `inav_fw_rate.h` + `hb1_streamer.xml`, zero INAV/Xiao firmware change, pilot MANUAL stays linear); Unified Surface 2 (`S2B` smooth dome peaked 3 m behind target/rabbit, configurable to `S2A` flat ball via `.ini`) + offset apex + gentle outer funnel + asymmetric leaky streak in shared `fitness_computer.cc` / `envelope_state.h`; all-attitude-safe composite control-effort conditional tie-break + crash-safe `energy_score` + lexicographic elitism + mild L2 `NNWeightDecay`; 150–200 gen diagnostic smoke gate | US8, US10 | **G1c — pre-bake diagnostic smoke gate green** |
| **1 — bench verification & M1 baseline bake** | Bench-verify all hardware-facing tweaks (F-01 failsafe TX-off, F-02 compass, F-08/F-09 throttle/elevon, `rc_expo` ACRO curve + linear MANUAL stick, L2/L3/L4/L6/L8/C1, log v7 decode) on bench/flight FCs; clean `rebuild-perf.sh` + regression gate; run **fresh M1 800-gen `045-t3` bake** after G1c and pin `retain=keep` in `autoc-m1` | US8, US9, US10 | **G2 — fresh M1 baseline pinned & bench-proven** |
| **1b — staged flights & acceptance** | Staged flight validation (g800 config re-fly and/or staged safety-ladder flights per operator order, then **fresh 045 M1 baseline acceptance flight** on Article 1; Article 2 optional); analysis + `outcome.md` handoff to 046 | US7, US10 | **045 Outcome (handoff to 046)** |
| **1c — shadow IMU** *(optional, post-flight decision)* | Companion inertial frame (US6): decided with US3 + flight data; if adopted, flies on its own step | US6 | — |
| ➡️ **M2 tracking (deferred)** | Camera model, `TrackerSignalMode=PERFECT`, sim-only M2 bake on the 045 M1 baseline, realistic signal | *(moved to 046)* | See [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md) |

- **G1 (hardware cal & pre-flight readiness):** US3 reported (done); US4 Article 1 hardware calibrations complete — specifically gyro scale (T037), **F-02 external QMC5883 compass alignment** (T038) before outdoor compass cal (T044), outdoor GNSS/EPV check (T043), mount/EMI checks (T039–T042), `inav-hb1.cfg` writeback (T049); US5 blackbox rate (T051) and outdoor sat-block test (T054); US2 BLE v2 bench-verified (done); US7-A before-record, timelines, and pilot brief complete.
- **G1b (M1 parity & safety code gate):** All US8 and US9 code, config, and doc changes merged; clean build + full `ctest` (including every Mars Climate Orbiter sign/unit test) green; Xiao `pio run` and INAV target builds compile-clean; `inih` unknown-key & `#` comment checks pass across all 8 `autoc*.ini` files.
- **G1c (Pre-bake diagnostic smoke gate, 2026-12-03):** All Phase 0d changes (`rc_expo`, Unified Surface 2 `S2B` + leaky streak, composite control-effort tie-break, crash-safe `energy_score`, lexicographic elitism, `NNWeightDecay`) pass full `ctest` + Xiao `pio run`, AND a 150–200 gen diagnostic smoke passes explicit calm-control + tracking gates (SC-008a) before committing ~2.5 days of compute to the 800-gen `045-t3` bake.
- **G2 (fresh M1 baseline & bench gate):** Fresh M1 800-gen `045-t3` bake completes and is pinned `retain=keep` in `autoc-m1`; every hardware-facing US9/Phase 0d tweak (including `rc_expo` ACRO curve + linear MANUAL verification) passes its explicit bench verification check (motor disconnected / restrained prop as required) before flight.

---

## Clarifications

### Session 2026-11-10 (at specify)

- Q: Is the tracker input-scale audit (README Gate 2) in scope? → A: Yes, but light, and the M1 inputs stay roughly as they are
  (refined in clarify, below; FR-022).
- Q: What does "signal" mean in FR-024? → A: The beacon optical link (detection, quality, lock, acquire/hold/reacquire timing), as
  distinct from field-of-view and occlusion geometry. Defined in FR-021.
- Q: How is the cost of realistic signal separated? → A: Not in this run. The 045 M2 run is a perfect-signal training run that asks
  "does M2 work at all" on the field-measured camera (FR-020a, US10). Realistic signal (acquisition, lock, dropout, occlusion
  variations) comes later (phase 5, US11), with the phase 4 run as its comparison point. The camera field data is recorded now.
- Operator note: the 040 camera variations (lens aberration, signal quality, mounting and so on) need re-evaluating against the
  field data. Modelling real camera performance, then improving the real camera, is the hardest part of getting to a real target
  (FR-020b, US8).

### Session 2026-11-10 (clarify)

- Q: If the companion inertial frame (US6) is adopted at G1, does the policy fly on it during the re-fly? → A: **Shadow.** It runs
  and is logged next to INAV's estimate, and g800 keeps flying on INAV. *(2026-11-12: US6 flies after the re-fly, as its own
  step; the shadow principle stands.)* Plan/research also estimates the attitude drift of the
  candidate sources under the measured flight load, as the attitude-stability budget (target < 1° over a span) (FR-006a).
- Q: Formal normalization changes M1's shared inputs — re-bake M1, or not? → A: Keep M1 inputs roughly the same. Do a quick
  domain-stats check of every input from the latest training and the latest flight; aim for roughly the same range as a secondary
  effort; change a constant only if forced (saturated or dead input). The tracker's camera inputs replace direction-to-target and
  are small integers anyway (FR-022). This supersedes "formal normalization pulled in".
- Q: If article 1's receiver turns out GPS-only, what then? → A: It is believed to be a Matek **M8Q-5883** (u-blox M8 class), which
  should support the other constellations. Confirm on the bench, update its firmware if that is possible and needed, and if it
  still cannot, swap in one of the other receivers on hand before the re-fly (FR-008).
- Q: Is navigation state perfect in the phase 4 M2 run? → A: **Yes.** Perfect navigation state, like the perfect signal. Estimator
  errors (N5) come in with phase 5 realism (FR-020a).
- Operator addition: the investigation should consider turning off INAV's automatic accelerometer calibration in favour of a bench
  calibration (FR-007a).
- Q: Does the re-fly fly with INAV in its reduced role (N6)? → A: **No, B.** The re-fly flies the tuned configuration for this use
  case: estimator error bounds, sample rates, the questionable barometer, more satellites, the calibration policy, plus
  fallback/gate settings that don't touch the rate loop or what the policy observes. The reduced-role design is written before G1
  and built after G2 (FR-010).
- Q: Failure behaviour during autoc (research R16) — which changes before the re-fly? → A (operator 2026-11-11): **B-1** neutral
  (zero-rate) frames on every stop: yes. **B-3** map mode bits by permanent id: yes. **B-4** a control-loop watchdog: yes. A wedged
  xiao is recoverable as long as INAV is in control. **B-5** failsafe logging and awareness: yes. **B-2** is reframed: rather than
  only blocking re-engage, recovery and re-arm after a transmitter reboot, an INAV reboot or LOS are to be designed deliberately
  (R17). **B-6** loss-of-signal procedure: **DROP stays for now** ("generally the safest"); revisit RTH-with-climb (trees around
  the park) later. GPS at 10 Hz confirmed. ⭐ Direction: **rapid recovery from any of these faults** (TX reset, RX glitch, INAV
  wedge). Tests fly at 300–400 ft, and the current setup does not leave enough time to recover from a dive at that height. Each
  policy change is delicate: the system works, and there has been no intentional fault testing on this field. A large open space
  is wanted for that in the future.
- Operator direction (2026-11-11): worries include the xiao going wrong and **flooding INAV with MSP traffic**, and **brownouts**
  (flight controller, GPS, companion). Shorten recovery in every case, even if it stays above the ~4.2 s dive-to-ground figure.
  **In-flight re-arm is definitely wanted.** An earlier approach was a transmitter-side flag: re-assert arm when motion is detected,
  held in the transmitter's global variables. A GPS brownout or restart is the least clear case. ⭐ **Principle: in every fault,
  throttle goes to 0 first.** That is the key to minimising a powered fly-away. (FR-015b, research R17.)
- Operator (2026-11-11): yes to all the control manipulations above. **This is all-attitude flight**, so "levelling the wings" vs
  "centring the surfaces" vs "zero rate" is not obviously safe at an arbitrary attitude (inverted, vertical). **The first goal is:
  no continued powered flight.** Surface behaviour after a fault is secondary and is decided with care, per attitude.
- Q: MANUAL during autoc (R16 B-8)? → A: **Keep it as is.** The companion forcing ACRO through RC6 during `autoc=y` is intended,
  so the pilot escape is **RC9 override off** (then MANUAL is available again). No channel move.
- Q: FC watchdog (R-4), and when? → A: **Before the re-fly** (INAV fork change, with R-7: ignore non-MSP bytes on the companion's
  UART).
- Q: After a companion reboot in flight, what may the companion do? → A: **It must not resume control, whatever the autoc switch
  position. Control stays with INAV until a disarm → arm cycle** (stronger than an RC9-cycle latch). B-2b (skip the boot delay
  without USB) and B-2c (short watchdog from first arm) were not selected for the re-fly.
- Q: `failsafe_delay` to bench-test first? → A: **5** (stage-1 window 0.7 s, companion-held window ~0.9 s). Plus: **re-enabling
  after a failsafe needs fewer steps**. Today it can take throttle 0, disarm, arm, throttle. The recovery design must minimise the
  pilot actions needed to regain control.
- Operator note: every board (controller, companion, receiver/compass) is mounted on double-sided foam tape: decent damping, but
  each board has its own resonances and its alignment is approximate. The re-fly prep takes a more serious pass at rough
  accelerometer calibration, board alignment and outdoor compass calibration (FR-007b).

### Session 2026-11-12 (tasks review, operator)

- Q: Companion-side estimator and safety logging (state message v2, flight log v7, per-tick fault flags)? → A: **Deferred.** The
  blackbox already records these signals (navEPH/EPV, navFlags, numSat, failsafe phase, flight modes; accWeight through
  `debug_mode = VIBE`), so the upside is small, and the change is a structural one to proven firmware. US5 is met from the
  blackbox: the B1 fields plus offline flags. The two contracts stay as the design of record for a later step.
- Q: Which safety changes fly on the re-fly? → A: **None structural. Little steps.** The happy path is proven in flight, and
  structural changes invalidate that. How to set INAV's failsafe is still being debated. A flight carrying many safety changes at
  once is the wrong stance. Before the re-fly: the bench "before" record, the fault timelines, the ANGLE trace and the pilot brief,
  none of which changes behaviour. After it: the FR-015a changes as a **ladder, one change per step**, each bench-proven before and
  after and flown on a happy-path flight before the next. The MSP traffic caps (R-3) start with a measurement of today's traffic,
  and are added only where it shows a need. This supersedes the 2026-11-11 "before the re-fly" answers for B-1 … B-5, B-2a, R-4
  and R-7.
- dmp cache (US1): done first and on its own, **read-through first, then write-through**, each checked with a mini run.
- BLE download (US2): get it working. The wired USB dump is wanted, both for verification and as a fallback.
- Q (analyze A2): what is "field distance" in SC-002? → A: **~3 m**, the phone beside the aircraft after landing.
- Q (analyze I6): does G1 require US2? → A: **Yes.** The re-fly waits for BLE v2 to pass on the bench (SC-002).
- Q (analyze A1): how long is the B-1 neutral hold (ladder L4)? → A: **≥ 3 ticks, then quiet.** Going quiet is what makes INAV
  take control back when the frames stop, so INAV holds the neutral command until its override times out, then hands the sticks to
  the pilot. Holding neutral until RC9 is flipped would leave the aircraft with the companion until the pilot acts.
- **What the re-fly tests** (operator): hardened all-attitude flight on the improved alignment and calibration, flown through
  attitude with nav dead-reckoning errors present; fewer dropouts with more satellites; better blackbox; improved field download.
  The shadow IMU (US6) comes after the re-fly.
- Blackbox rate: write bandwidth on the controller may force **1:32** (62.5 Hz) once MAG + NAV_ACC are on. Pick the fastest
  denominator with no dropped frames. Mount resonances stay a bench-only measurement at a high rate.
- Q: The xiao can re-engage by itself after a reboot today (R18). Change it before the re-fly? → A: **No, leave the xiao alone.**
  With the TX link up, the pilot's RC9 override-off makes INAV take over whatever the xiao does (verified in the fork:
  `rx/rx.c` merges MSP channels only while the override box is active, and the box's own switch channel is never overridable,
  `rx/msp_override.c:99,219`). The pilot brief carries it.

### Session 2026-11-30 (post-audit rescope, operator)

- **Rescope 045 → M1 cleanup, sim-real parity, safety & fresh M1 baseline:** Following [`coordinate-audit.md`](coordinate-audit.md), all M2 phases (former US8–US11: camera model, `TrackerSignalMode=PERFECT`, sim-only M2 bake, realistic signal) move to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md). 045 absorbs the swept M1 parity fixes (F-03, F-04, F-05, F-06, F-07, F-08, F-09, F-10, F-11, F-13c, F-14, F-15, F-16, F-17), entry position dither, `inih` hardening, INAV/Xiao safety + log v7 (F-01 deterministic semantic status flags with bit 24 reserved = 0, L2/L3/L4/L6/L8/C1 — L8 simplified to 1-file `msp_serial.c` skipping non-MSP on `USART1..8` without PG/CLI changes, **L9 INAV IWDG reverted/deferred** due to false-reboot hazards, watchdog on Xiao L6 only; F-13b, BLE boot-hang fix, `embedded_pathgen_selector.h` 0.05 rad sync, `timestamp_us` + `status_flags` in flight log v7, `inav-bench.cfg` `smix ±100` parity), `docs/COORDINATE_CONVENTIONS.md` rewrite, remaining Article 1 calibration (including F-02 compass alignment), and a **fresh M1 800-gen baseline bake + acceptance flight**.
- **Mars Climate Orbiter verification rule:** Every coordinate, sign, unit, or polarity tweak MUST have an automated unit/sim cross-check test proving BOTH sign and unit magnitude, and every hardware-facing tweak MUST have an explicit bench verification check before flight.
- **Flight log v7 un-deferred (2026-11-30):** Flight log v7 (`kFormatVersion = 7`, `kMinSupportedVersion = 6`, `TickRecord` = 156 B appending `inav_timestamp_us` + `status_flags`) now lands in 045 to resolve the 60–70 ms transport-delay clock-map ambiguity (BACKLOG § 044) and log F-01 semantic `status_flags`. Consumers (`tools/renderer.cc`, `xiao/web/flight_logger.html`, `flightlog_decode.py`, `tests/flightlog_roundtrip_tests.cc`) support v7 alongside v6. (Shadow IMU `ShadowStateRecord` remains optional under US6 if adopted later.)
- **Config decisions (2026-11-30):** Keep `LexicaseEpsilonMode = mad` across all `autoc*.ini` (activating MAD now that inline `#` comments strip cleanly); set entry position dither `EntryPositionRadiusSigma = 10.0` / `EntryPositionAltSigma = 5.0` in `autoc.ini`, `autoc-eval.ini`, `autoc-eval-visual.ini`, and tracker INIs (`0.0` in `autoc-basic-m1*.ini`).

### Session 2026-12-03 (post-`t2-m1` objective & control-interface cleanup — Phase 0d)

- **Why (post [`t2-m1-postmortem.md`](t2-m1-postmortem.md)):** `autoc-045-t2-m1` was stopped cleanly via `SIGTERM` at Gen 367/800 (`23h`, `best = -70,493.16`, `0/294` crashes) after converging into a worsening open-loop elevon-`smix` PWM rail-slamming regime (`pt_cap = 88.5%`, `rl_flips = 10.5/s`, `ac_rl = -0.05`, `smixClip = 97.3%`, INAV `aP_pitch < 0.05` on `95.6%` of ticks — median `0.000000`, even on steady-state `p0 StraightAndLevel`). Three interlocking root causes were isolated:
  1. **Pontryagin bang-bang optimality of the scoring surface:** The pointy cone (`s(d,θ)`) climbs monotonically to the single-point apex `d = 0` (`|∇_⊥ s| ∝ 1/d → ∞`, fed directly via `SCORE_GRAD_*`), drops discontinuously by 80% (`1.0 → 0.2`) across `a = 0+`, and enforces a 76-point hard 1-tick streak guillotine on any single 50 ms graze `< 0.5`. With bounded inputs `u ∈ [-1,1]³` and zero in-objective control cost, bang-bang rail-slamming is mathematically optimal.
  2. **Action-interface mismatch + ES weight inflation:** Linear `tanh → ±240 / ±360 °/s` leaves ~80–90% of `tanh`'s output outside INAV's Gaussian `aP(u) = exp(-17.33 u²)` stabilizer well (`aP = 1.3%` at `|u| = 0.50`), while zero-decay isotropic ES mutation inflates weights to ~5× Xavier and locks `tanh` into a hard sign-relay.
  3. **Selection & metric blind spots:** Post-plant airframe `excess_rotation` cannot see Nyquist roll flips low-passed by `F-09` elevon `smix ±100` + `F-10` 25 Hz PT1 + 50 Hz servo slew; standalone unnormalized `energy_score` lets early crashers win ~50% of Case #1 starts and inflate MAD; and raw `sum(score)` elitism clones the most aggressive raw-score outlier without applying the tie-break.
- **Keep 20 Hz + INAV ACRO; fix the action interface with INAV's native `rc_expo` *(operator-locked 2026-12-03)*:**
  - **Locked knob #1:** INAV's native **`rc_expo = 65`** ($e = 0.65$) on `control_profile 1` (ACRO roll+pitch; $y(x) = x((1 - e) + e x^2)$, mapping `|u| = 0.50 → 0.256` inside INAV's 2 kHz P/D well where `aP = 0.32` instead of `0.013`, while preserving full `±240 / ±360 °/s` authority at `|u| = 1.0`).
  - **Pilot MANUAL mode stays 100% linear:** Verified in `~/inav/src/main/fc/fc_core.c:397-399`, `MANUAL_MODE` reads `manual_rc_expo` (`0` on `control_profile 1`, untouched), which is completely separate from `rc_expo` (`stabilized.rcExpo8`).
  - **Zero INAV firmware change, zero Xiao firmware change** for `rc_expo`: modeled bit-for-bit against `~/inav/src/main/fc/rc_curves.c:56-60` in `inav_fw_rate.h` + `crrcsim/models/hb1_streamer.xml` (`rcExpo="65"`), applied to Article 1 via `inav_cli_apply.py` + `xiao/inav-hb1.cfg`, and bench-verified in `T110`/`T122`.
- **Primary objective cleanup — Unified M1 + M2 Surface 2 (`S2B` smooth dome, 3 m behind target/rabbit) + leaky streak *(operator-locked 2026-12-03)*:**
  - **Locked knob #2 (Unified Surface 2 geometry):** Replace the pointy cone with **Unified Surface 2 (`S2B` default)** peaked at **`a_goal = -3.0 m`** (`FitGoalAlong`) with **`S_behind = 5.0 m`** (`FitDistScaleBehind`), **`S_ahead = 2.0 m`** (`FitDistScaleAhead`), **`C = 45°`** (`FitConeAngleDeg`), **`a_apex = 0.5 m`** (`FitApexOffset`), **`d_core = 0.0 m`** (`FitCoreRadius`), **`θ_core = 0.0°`** (`FitCoreAngleDeg`) — configurable to **`S2A`** flat-ball mode (`d_core = 1.0 m`, `θ_core = 15°`, `S_behind = 4.5`, `S_ahead = 1.0`, `C = 30°`) via `.ini` with zero code change — so M1 and M2 share one crash-hull-clear surface (`s(-1, 0) = 0.463 < 0.50`, `TrailDistance = 0.0` in tracker `.ini`s), crossing `a = 0` is smooth (no 80% cliff), early generations / cold-start / entry-dither intercepts still acquire rapidly, and `SCORE_GRAD_*` is continuous, strictly bounded (`max ‖∇s‖ < 0.40 /m`), and zero at the peak `(-3, 0)`.
  - **Locked knob #3 (leaky streak decay):** Replace the 1-tick hard streak guillotine with **asymmetric leaky decay** at **`FitStreakDecayRatio = 4.0`** (`+1/tick` inside, `-4/tick` outside, clamped `[0, streak_steps]`: `1.25 s` outside drains a full 5 s streak, while a single 50 ms graze costs `-4/100` instead of a 76-point cliff).
  - Shared `src/eval/fitness_computer.cc` and `include/autoc/eval/envelope_state.h` keep `autoc`, `crrcsim`, and `xiao` (`SCORE_GRAD_*` and multiplier weighting) identical.
- **Secondary control-effort metric, selection hygiene & L2 weight decay *(operator-locked 2026-12-03)*:**
  - **Locked knob #4 (composite `control_effort` — Option A + throttle chatter, post-expo physical rate):** Replace airframe-only `excess_rotation` in the conditional tie-break with an **all-attitude-safe composite control-effort metric** evaluated in post-expo physical rate fraction $y(u) = \operatorname{applyInavRcExpo}(u, \text{InavRcExpo})$ (`InavRcExpo = 65.0`, fail-loud asserted against `hb1_streamer.xml`; throttle stays linear `u_th`):
    $$e_t = \big(y_{\text{pt},t}^2 + y_{\text{rl},t}^2\big) + \tau_s^2\big((\Delta y_{\text{pt},t})^2 + (\Delta y_{\text{rl},t})^2 + (\Delta u_{\text{th},t})^2\big), \qquad \tau_s = 2.0 \;(\tau_s^2 = 4.0)$$
    Scoring post-expo `y(u)` makes effort strictly convex in real turn rate (eliminating pre-expo concavity), while adding throttle chatter `Δu_th²` prevents dither from migrating onto throttle and steady throttle magnitude remains priced by `energy_score`; crashed scenarios are padded at worst-case per-tick effort (`2 + 12·τ_s² = 50.0` since `y(±1) = ±1`) so early crashers never win. Routine all-attitude flight is explicitly preserved: inverted level flight has `0` pitch/roll rate cost, and smooth Split-S/loops/rolls stay unblocked because primary tracking survival always gates the tie-break. (`excess_rotation` / `rotRatio` stays logged for cross-run comparison.)
  - **Locked knob #5 (selection hygiene & regularization):** Close the early-crasher `energy_score` Case #1 exploit via **E1a** (crash-pad missed ticks at full throttle `1.0^{2.5} · kCadenceTickScale`, keeping `energy_score` standalone), align **elitism** (`AddBestToNewPopulation` and elite selection) with the lexicographic tie-break using a **`0.5%` band of `|best_raw_score|`** (preferring zero-crash, then minimum `control_effort`), and apply mild L2 weight decay **`NNWeightDecay = 0.003`** inside `nn_gaussian_mutation` to prevent the 5× Xavier `tanh`-relay ratchet.
- **Pre-bake diagnostic smoke gate (G1c):** Before committing ~2.5 days to the 800-gen `045-t3` bake, a 150–200 gen diagnostic smoke MUST pass explicit calm-control + tracking criteria (SC-008a).

---

## User Scenarios & Testing *(mandatory)*

The actor throughout is **the operator**: the person who trains, flies, downloads logs and judges results.

### User Story 1 — Training-box reports stop paying egress (Priority: P1, phase 0a)

The operator runs reports on the training box as often as they like. Each training artefact leaves the archive at most once, and
other hosts can still read any generation from the archive as soon as it is written.

**Why this priority**: data egress is the largest item on the cloud bill (Oct 2026: 378 GB, $25 of $32), and M2 reporting reads
more than M1. Independent of everything else.

**Independent Test**: one full report cycle on a run trained with the cache in place; the archive's access logs show the result.

**Acceptance Scenarios**:

1. **Given** a run trained on the training box with the cache configured, **When** a full report cycle runs there, **Then** the
   archive shows zero downloads by that host of artefacts it wrote itself.
2. **Given** the cache is configured but unwritable, or a cached entry is corrupt, **When** a reader touches it, **Then** the tool
   stops with the path named and does not silently fall back to the archive.
3. **Given** `AUTOC_DMP_CACHE` is unset, **When** any tool starts, **Then** it defaults to a created `/tmp/autoc-dmp-cache`
   subdir (matching `/tmp/crrcsim`, naturally cleaning on reboot) and logs that once; setting `AUTOC_DMP_CACHE` to `""`, `0`,
   `off`, `false`, or `none` explicitly disables the cache, logs that once, and bypasses it.

---

### User Story 2 — Field log download is fast and survives a drop (Priority: P1, phase 0a)

At the field, the operator downloads a full flight log from the companion over Bluetooth in about a minute. If the link drops,
the download resumes where it stopped.

**Why this priority**: the re-fly (US7) and every later flight depend on it. Today 300 kB takes ~10 minutes and restarts from
zero on a drop.

**Independent Test**: on the bench, download a full-size log, interrupt it mid-transfer, resume, and compare the bytes with a
wired read.

**Acceptance Scenarios**:

1. **Given** a ~300 kB flight log, **When** the operator downloads it with the companion and phone ~3 m apart (phone beside the
   aircraft after landing), **Then** it
   completes in under 60 s.
2. **Given** a download interrupted at any point, **When** the operator reconnects, **Then** it continues from the last confirmed
   position and the final file matches the source byte for byte.
3. **Given** the transfer is slow, **When** the operator asks why, **Then** the measured cause of the old slowness is on record.

---

### User Story 3 — We know how wrong the navigation and attitude frame is (Priority: P1, phase 0b)

From the logs we already have (11-08, 10-18), the operator gets a report of how far attitude, velocity and position drift over an
engaged span when propagated from the inertial sensors alone, compared with INAV's estimate including its faults.

**Why this priority**: it sizes everything else in Phase 0. It decides whether a companion-owned frame (US6) is worth building, and
which attitude source is better in manoeuvres. Offline; no flight needed.

**Independent Test**: the report reproduces from the committed tools and the existing logs.

**Acceptance Scenarios**:

1. **Given** the 11-08 and 10-18 logs, **When** the analysis runs, **Then** it reports, per engaged span: attitude drift at 17 s
   (sensor-only vs INAV), velocity and position drift for a span-local propagator, and each INAV freeze, reset or step.
2. **Given** that report, **When** the operator compares attitude sources, **Then** the report states which source is more accurate
   in sustained high-load manoeuvres, and by how much, with the reference's own uncertainty stated.

---

### User Story 4 — INAV is configured for all-attitude flight, and its role during autoc is defined (Priority: P1, phase 0b)

The operator has a reviewed, recorded flight-controller configuration for all-attitude, high-load flight. It covers sensor fusion
and estimator margins, satellite constellations and receiver dynamics, altitude source and its weighting, filters, fallback
behaviour, logging and hardware hygiene. Each change is classified by what it touches. The role INAV plays while the policy flies
is written down: a rate loop and simple gates, with its full estimator kept for the fallback.

**Why this priority**: the 11-08 and 10-18 analyses show the configuration of record (mostly cruise-airplane defaults) does not hold
up under the policy. The re-fly is worthless without this.

**Independent Test**: on the bench, the recorded configuration loads and its status read-back confirms each setting took effect.
The change set is reviewable against the configuration of record.

**Acceptance Scenarios**:

1. **Given** the configuration of record, **When** the review completes, **Then** every changed setting is recorded with its class
   (inside the rate loop / what the policy observes / navigation estimate / fallback / logging / hardware), the evidence for it, and
   whether it changes what the policy was trained on.
2. **Given** article 1's satellite receiver, **When** it is inspected on the bench, **Then** its model and supported constellations
   are recorded. If it cannot use more than one constellation, that is recorded as a hardware finding, not a configuration change.
3. **Given** a constellation or receiver setting is changed, **When** the controller reboots, **Then** a status read-back confirms
   the receiver accepted it. The controller is known to revert a rejected setting silently.
4. **Given** the INAV-role study, **When** it completes, **Then** it records, for each thing autoc depends on INAV for (rate loop,
   state to the companion, fallback), whether it depends on INAV's navigation estimate, and the gates INAV applies during autoc.

---

### User Story 5 — Estimator faults are visible in every log, and nothing else changes (Priority: P1, phase 0b)

Every flight's blackbox shows whether INAV's position and altitude estimates were valid, how uncertain they were, and whether the
estimate was frozen or stepped. The blackbox carries the estimator fields the drift analysis currently has to infer, and an offline
tool flags the faulted intervals. Flight behaviour is unchanged. *(Revised 2026-11-12: met from the blackbox. The per-tick companion
flags are deferred; see Clarifications.)*

**Why this priority**: the 11-08 fault went unnoticed until analysis days later. The re-fly must carry this.

**Independent Test**: on the bench, block the satellite receiver mid-run. The offline tool flags the interval in the blackbox, and
the companion keeps flying the policy exactly as before.

**Acceptance Scenarios**:

1. **Given** a bench run, **When** satellite reception is blocked, **Then** the affected ticks are flagged invalid or frozen, and on
   restore a step is flagged.
2. **Given** a flagged tick, **When** the companion runs the policy, **Then** engagement, disengagement and outputs are unaffected.
3. **Given** a flight log with flagged spans, **When** the flight-analysis tools run, **Then** they list those spans automatically
   and can exclude them (`nav_span_scan.py` blackbox mode emits the `flight_gates.py --drop` list).

---

### User Story 6 — A span-local inertial frame owned by the companion, and the simulator matches it (Priority: P2, after the re-fly — adopt or defer)

At engage, the companion takes INAV's state once, then carries attitude, velocity and position forward on its own inertial sensor
at sensor rate. It is continuous and gravity-correct, and it never resets inside a span. Satellite position is a soft cross-check.
Whatever estimator the policy flies on, the simulator gives the policy that estimator's errors, not perfect state.

**Why this priority**: it is the architecture step the operator wants, but its size and value come from US3. The spec requires a
decision with numbers, not the build.

**Independent Test**: replayed against a recorded flight's sensor stream, the frame's drift over 17 s is within US3's measured
budget, with no discontinuities.

**Acceptance Scenarios**:

1. **Given** US3's report and the attitude-stability budget, **When** it is decided after the re-fly, **Then** this story is either adopted or
   deferred, with the numbers that justify the choice.
2. **Given** it is adopted, **When** the flight that carries it flies, **Then** the frame runs in shadow: logged next to INAV's estimate for the
   same spans, with the policy still flying on INAV.
3. **Given** it is adopted, **When** a span is propagated, **Then** the frame has no discontinuity anywhere in the span.
4. **Given** the policy flies on an estimator other than perfect state, **When** it is trained or evaluated, **Then** the simulator
   applies that estimator's measured error characteristics.

---

### User Story 7 — The re-fly: clean navigation and attitude data on the current model (Priority: P1, phase 1, gate G2)

The operator flies 044-t1 g800 on the Phase 0 configuration and gets a flight log in which the navigation frame stayed continuous
through engaged spans. The faults that remain are flagged and measured. If article 2 is ready and the weather allows, it flies in
the same window.

**Why this priority**: it is the gate. It shows Phase 0 worked in the air, and it gives a clean baseline before M2.

**Independent Test**: the flight's own logs, analysed with the 11-08 tools plus the US5 flags.

**Acceptance Scenarios**:

1. **Given** the re-fly, **When** it is analysed, **Then** every engaged span reports its estimator faults, and spans with faults
   are excluded from the M1 comparison and listed.
2. **Given** the same policy as 11-08, **When** tracking and control metrics are compared as flown, **Then** the differences can be
   attributed to configuration, because nothing that changes what the policy was trained on was changed (or the simulator changed
   with it and g800 was re-evaluated first).
3. **Given** article 2 flew, **When** its data is analysed, **Then** it is reported separately from article 1's, with its own
   configuration of record.

---

### User Story 8 — Sim-to-Real Parity, Config Hygiene, Entry Dither & Diagnostic Fixes *(rescoped 2026-11-30, phase 0c)*

CRRCSim, the ACRO rate controller, all 8 `autoc*.ini` configs, `inih` parsing, the renderer, diagnostics, and `docs/COORDINATE_CONVENTIONS.md` match the real aircraft and each other with zero silent sign, unit, or config drift. Every coordinate/sign/unit/polarity tweak is proven by an automated unit/sim cross-check test (Mars Climate Orbiter rule).

*(Former US8 "Camera model and variations" moved to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).)*

**Why this priority**: The 2026-11-30 audit found dead IMU domain randomization (F-03), sibling `.ini` drift (F-04), negated entry offsets (F-05), double-converted thermal drift (F-06), throttle/elevon/ACRO LPF parity gaps (F-08–F-10), `CD_stall` overwrite (F-11), inverted Xiao pitch playback (F-14), and dangerously inverted bench gyro docs. Fixing these before baking a new M1 baseline prevents carrying broken physics into M2.

**Independent Test**: Full GoogleTest suite (`ctest --output-on-failure`) including explicit sign & magnitude tests for F-03, F-05, F-06, F-07, F-08, F-09, F-10, F-11, F-13c, F-14, F-15, and `inih` unknown-key / `#` comment parsing across all 8 `autoc*.ini` files.

**Acceptance Scenarios**:

1. **Given** any coordinate, sign, unit, or polarity fix (F-03, F-05–F-11, F-13c, F-14, F-15), **When** `ctest` runs, **Then** an automated test asserts BOTH the sign and exact physical magnitude.
2. **Given** any of the 8 `autoc*.ini` files, **When** loaded by `autoc`, **Then** all 043/044 craft/wind/lexicase keys are synced, inline `#` comments strip cleanly without poisoning string values, and unknown keys or mismatched `AccelScaleG` fail loud with line numbers.
3. **Given** `EnableEntryVariations = 1` with modest `EntryPositionRadiusSigma` and `EntryPositionAltSigma`, **When** a scenario initializes, **Then** `entryNorthOffset` (+N) and `entryAltOffset` (+Down NED) move tick-0 `AircraftState::position` in the exact NED sign and magnitude, clamped safely to the active `FlightArena`.
4. **Given** `docs/COORDINATE_CONVENTIONS.md`, **When** read by an operator or engineer, **Then** all 9 audit findings + F-12 (`AIRSPEED` = 3D groundspeed) are corrected and the Ground Verification Protocol gives exact INAV FLU and post-msplink FRD signs.

---

### User Story 9 — INAV & Xiao Safety Hardening + Flight Log v7 *(rescoped 2026-11-30, phase 0c / bench-gated)*

INAV (`~/inav` branch `autoc`, 3 tiny files only) and Xiao (`xiao/`) eliminate the silent failsafe truncation bug (F-01), land the coded safety ladder items (INAV L8 simplified 1-file `msp_serial.c`, C1 preserved comment — L9 INAV IWDG reverted/deferred; Xiao L2/L3/L4/L6, BLE boot-hang fix, `-fno-finite-math-only`, F-13b fresh `resetHistory` quat, `embedded_pathgen_selector.h` 0.05 rad sync), upgrade flight logging to v7 (`timestamp_us` + deterministic semantic `status_flags`), and sync `inav-bench.cfg` `smix ±100` parity.

*(Former US9 "Perfect-signal M2 sim" moved to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).)*

**Why this priority**: F-01 (`BOXFAILSAFE` truncated at bit 33 of 32-bit `flightModeFlags`) leaves `state.isFailsafe()` permanently dead on Xiao; flight log v7 `timestamp_us` resolves the 60–70 ms transport-delay clock-map ambiguity; L2/L3/L4/L6/L8/C1 harden fault recovery and prevent boot hangs.

**Independent Test**: Xiao `pio run` and INAV target builds (`MAMBAF722_2022A`, `MATEKF722MINI`) compile-clean; host unit tests verify semantic flag decode, v7 log round-trip/decode, and safety latches; every hardware-facing tweak passes an explicit bench verification check (TX-off failsafe, neutral stop frames, RC9 escape, `timestamp_us` decode) before flight.

**Acceptance Scenarios**:

1. **Given** INAV enters RX failsafe (TX OFF on the bench), **When** Xiao reads `MSP2_INAV_LOCAL_STATE`, **Then** deterministic semantic `status_flags` immediately report `FAILSAFE_ACTIVE`, Xiao calls `stopAutoc()`, sends neutral zero-rate / motor-off frames (L4), and logs the event in flight log v7.
2. **Given** Xiao boots with BLE unavailable or reboots while INAV is armed, **When** startup runs, **Then** BLE failure logs and continues without hanging (`while(1)` removed) and an armed reboot refuses to re-engage until a disarm → arm cycle (L2).
3. **Given** a flight log v7 binary file, **When** decoded by `tools/renderer.cc`, `xiao/web/flight_logger.html`, or `flightlog_decode.py`, **Then** per-tick `timestamp_us` and `status_flags` decode cleanly (and pitch stick polarity matches sim playback per F-14).

---

### User Story 10 — Fresh Parity-Verified M1 800-Gen Baseline Bake & Acceptance Flight *(rescoped 2026-11-30; Phase 0d cleanup added 2026-12-03, phase 0d → 1b)*

After US8/US9 and Phase 0d (objective & control-interface cleanup) land, pass the 150–200 gen pre-bake diagnostic smoke gate (G1c), and Article 1's remaining hardware calibrations (including F-02 external compass alignment, outdoor GNSS/mag cal, and `rc_expo` bench verification) complete, the operator trains a fresh 800-generation M1 baseline (`045-t3`) on the parity-fixed simulator with entry position dither, pins it `retain=keep` in `autoc-m1`, and flies it on Article 1 as the clean M1 baseline of record handing off to [`046-m2-tracking`](../046-m2-tracking/README.md).

*(Former US10 "Simulation-only M2 run" and US11 "Realistic signal" moved cleanly to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).)*

**Why this priority**: Every M2 run in 046 trains against an M1 source dmp; `045-t2-m1` demonstrated that plant parity alone is insufficient while the primary objective and linear `tanh` action interface reward open-loop `smix` rail-slamming. Completing Phase 0d and gating the 800-gen `045-t3` bake on a calm-control diagnostic smoke gives both real M1 flight and 046 M2 an honest, parity-verified, calm-control foundation.

**Independent Test**: Pre-bake 150–200 gen diagnostic smoke gate (SC-008a), fixed-eval report on the 800-gen `045-t3` M1 baseline (`autoc-eval.ini` + cold-start random probe), and Article 1 flight analysis (`flight_gates.py`, `nav_span_scan.py`, `bench_join.py` with v7 `timestamp_us`).

**Acceptance Scenarios**:

1. **Given** Phase 0d (`rc_expo`, Unified Surface 2 `S2B` + leaky streak, composite control-effort tie-break, selection hygiene, `NNWeightDecay`) passes clean `rebuild-perf.sh` + `ctest` + Xiao compile, **When** the 150–200 gen pre-bake diagnostic smoke runs, **Then** it passes every calm-control and tracking gate in SC-008a (including routine all-attitude paths `p2`/`p4`/`p3`/`p5` and zero crashes) before the 800-gen `045-t3` bake launches.
2. **Given** G1c passes, **When** the 800-gen `045-t3` M1 bake finishes, **Then** the elite genome and dmps are pinned `retain=keep` in `autoc-m1` with fixed-eval tracking, calm-control metrics (`pt_cap`, `rl_flips`, `ac_rl`, `smixClip`, `aP_pitch`), crash rate, and cold-start acquisition metrics recorded.
3. **Given** Article 1 has completed remaining calibration (F-02 compass alignment, outdoor GNSS/mag cal, gyro scale, blackbox B1, `rc_expo` writeback) and bench verification of US9 firmware + `rc_expo` (`T110`), **When** the fresh M1 baseline flies, **Then** flight analysis confirms clean nav continuity, verified transport delay via v7 `timestamp_us`, and tracking/control metrics recorded in `specs/045-m2-tracking/outcome.md` as the handoff to 046.

---

### Edge Cases

- **Article 1's receiver supports only one constellation**: firmware update if possible, otherwise swap in a multi-constellation
  receiver from stock before the re-fly (FR-008). Article 2's receiver (M10Q-5883) supports several.
- **A board's foam-tape mount resonates in the band the estimator or policy uses, or its alignment shifts under load**: recorded
  per board with its frequency and axis. A mount change is hardware hygiene, A/B-able on the next flight. It is not a reason to
  hold the re-fly unless it saturates a sensor.
- **Article 1's compass is mis-aligned through the board-alignment path**: corrected and recorded in the configuration change set
  before mag calibration. Calibrating a mis-aligned compass bakes the error in.
- **The controller reverts a rejected setting silently**: no setting counts as applied without a read-back after reboot.
- **US3 shows INAV's attitude is better than the companion's sensor in manoeuvres**: US6 is deferred, or narrowed (for example
  INAV attitude with companion position), on those numbers.
- **A change to what the policy observes is unavoidable**: a change that makes attitude *more accurate* (fusion weights,
  magnetometer calibration) moves flight closer to the simulator's perfect state and is allowed. A change that alters *delay* or the
  rate loop (filters, rate gains) is held, unless the simulator changes first and g800 is re-evaluated.
- **Rain or wind cancels the window**: the re-fly waits. Article 2 is dropped from the window before article 1.
- **The re-fly still shows estimator faults**: the gate passes if the faults are flagged and measured. Faults that persist are
  evidence for US6, not a reason to hold the gate.
- **A camera measurement is not ready by phase 2**: provisional values with a stated source, named in the M2 result.
- **The M2 smoke shows the policy ignores the tracker inputs**: the input-domain check (FR-022) is looked at first, before the
  objective or the training ramp is blamed (041 t4–t6).
- **A shared M1 input is found saturated**: it is the one case where a shared-block constant changes in 045. The M1 source and g800
  are then re-evaluated before either is used as an M2 source or comparator.

---

## Requirements *(mandatory)*

### Functional Requirements — phase 0a (front tasks)

- **FR-001**: Every training-artefact read and write on the training box MUST go through one local cache that is written when the
  archive is written, and read before the archive is asked.
- **FR-002**: The archive MUST remain the record and MUST be written immediately, so other hosts can read any generation as soon as
  it exists.
- **FR-003**: The cache MUST be enabled only by explicit configuration. An unwritable cache or a corrupt entry MUST stop the tool
  with the path named. An eviction sweep MUST follow the archive's retention classes.
- **FR-004**: The flight-log download MUST resume from the last confirmed position after a drop, and MUST verify the completed
  file against the source.
- **FR-005**: The cause of the current download slowness MUST be measured and recorded before it is fixed.

### Functional Requirements — phase 0b (pre-tasks)

- **FR-006**: An offline analysis MUST report, per engaged span of the 11-08 and 10-18 flights: attitude drift at 17 s from
  sensor-only propagation vs INAV; velocity and position drift for a span-local propagator; and INAV's freezes, resets and steps.
- **FR-006a**: Planning MUST estimate an **attitude-stability budget**: the attitude drift over a 17 s span under the load measured
  in flight (sustained pulls of ~4.4 g, peaks 5–7.5 g), for each candidate attitude source. The candidates are INAV's AHRS, fusion
  on the companion's own inertial sensor at sensor rate, and any inertial part with on-chip fusion worth considering. The target is
  **< 1° over a span**. The estimate MUST state its error sources (gyro bias and its stability, scale error, vibration, rate and
  range limits, read rate) and MUST be checked against FR-006's measured drift.
- **FR-007**: The flight-controller configuration MUST be reviewed for all-attitude, high-load flight. The record MUST classify
  every changed setting as inside the rate loop, observation path, navigation estimate, fallback, logging or hardware, and state its
  evidence and whether it changes what the policy was trained on.
- **FR-007a**: The review MUST decide the **inertial calibration policy**. Specifically: whether to disable the controller's automatic
  calibrations in favour of a recorded bench calibration. These are the in-flight accelerometer bias learning (fed by satellite and
  barometer residuals, so it learns from faulted data) and the gyro-zero and 1 g gravity calibration taken at every boot. The
  stored 1 g reference, currently 3.8 % below standard gravity, MUST be explained on the bench (scale error, or a calibration taken
  in motion). The companion's own inertial sensor MUST be bench-calibrated to the same standard (zero, gain, gyro bias, temperature
  sensitivity) if US6 is adopted.
- **FR-007b**: **Sensor mounting** MUST be part of the review. The flight controller, the companion and the receiver/compass are
  each held on with double-sided foam tape (operator 2026-11-10). That gives decent damping, but each board then has its own
  resonances in different directions, and its alignment can be off or shift under load. For each board, the review MUST estimate
  its mount resonances from the pre-filter inertial logs and check its alignment (level-boot gravity, and in-flight fit against
  satellite-derived acceleration). Before the re-fly, the operator does a rough accelerometer calibration, a board-alignment check
  and an **outdoor** compass calibration on each article. Each result is recorded in the configuration change set.
- **FR-008**: Article 1's satellite receiver (believed: Matek M8Q-5883) MUST be identified, with its firmware and supported
  constellations, before any constellation change is made. If it cannot run more than GPS, even after a firmware update where one
  is possible, it MUST be replaced with a multi-constellation receiver before the re-fly. Its compass is then re-aligned and
  re-calibrated.
- **FR-008a**: Each article's compass alignment MUST be verified against its physical mounting. With no explicit compass
  alignment set, the flight controller applies its own board alignment to the external compass. On article 1 that is a 170° roll
  (10° off flat) and a 90° yaw. Any resulting tilt error MUST be checked as a contributor to the attitude-dependent heading error
  seen in manoeuvres.
- **FR-009**: Every applied controller setting MUST be confirmed by a read-back after reboot.
- **FR-010**: INAV's role during autoc MUST be recorded: what the rate loop, the state stream to the companion and the fallback each
  depend on, and which estimator-independent gates INAV applies while the policy flies. The **reduced-role design** (rate loop plus
  simple gates, full estimator only for the fallback) MUST be written before G1 and is **built after G2**. For the re-fly, INAV
  flies its existing role on the FR-007 configuration tuned for this use case: estimator error bounds, sample rates, the barometer's
  role, satellite constellations and the calibration policy, plus fallback and gate settings that change neither the rate loop nor
  what the policy observes.
- **FR-011** *(deferred 2026-11-12)*: The state stream from the controller MUST carry the estimator's position and altitude
  validity and uncertainty. The companion MUST flag every tick that is invalid, frozen or stepped. Until it lands, an offline tool
  flags the same conditions from the blackbox.
- **FR-012**: Fault flags MUST NOT change engagement, disengagement or policy outputs.
- **FR-013**: The flight-analysis tools MUST list flagged spans automatically and MUST be able to exclude them.
- **FR-014**: The blackbox MUST record the estimator fields the drift analysis needs: at least the navigation position and velocity
  estimate and its validity, uncertainty, fusion weight and satellite count.
- **FR-015**: A decision MUST be recorded after the re-fly on the companion-owned span-local inertial frame (adopt, narrow or defer), citing
  FR-006's and FR-006a's numbers. If adopted, the frame MUST be continuous through a span with no internal resets, and the simulator
  MUST give the policy that estimator's measured errors before any training run that relies on it. **It runs in shadow**: computed
  and logged next to INAV's estimate, never fed to the policy. It does not fly on the re-fly; if adopted, it flies as its own step after
  it (operator 2026-11-12).

### Functional Requirements — phase 1 (re-fly)

- **FR-015a**: The companion MUST, as **steps of the safety ladder after the re-fly** (2026-11-12: one change per step, each
  bench-proven before and after and flown on a happy-path flight before the next; none flies on the re-fly):
  - on every stop, send zero-rate, **minimum-throttle** frames for at least 3 ticks, then go quiet, so that INAV holds this neutral
    command (not the last policy command) until its override times out and hands control to the pilot;
  - identify INAV's mode bits by permanent id, failing loud if they are missing;
  - run a control-loop watchdog;
  - stop and log on receiver failsafe (research R16 B-1, B-3, B-4, B-5).
  - after any companion reboot while INAV is armed, **never resume control until INAV has been disarmed and re-armed**, whatever
    the autoc switch position, and log the reboot with its reset reason (R18 B-2a, operator-strengthened).

  None of these changes how the policy flies while engaged.
- **FR-015b**: The behaviour after each fault (receiver glitch or loss, transmitter reboot, flight-controller reboot, companion wedge)
  MUST be written down as a timeline to stabilised and pilot-controllable flight, under the configuration of record. Each
  configuration change to the loss-of-signal procedure or re-arm behaviour MUST be justified against that timeline and
  bench-tested before it flies. The loss-of-signal procedure stays **DROP** for the re-fly unless a tested alternative is adopted.
  The design rules are, in priority order:
  - **(1) no continued powered flight: throttle to 0 first, in every fault**, including the window in which INAV holds the
    companion's last command;
  - **(2) surface behaviour after a fault** (zero rate holds the current attitude; INAV's forced ANGLE self-levels by its own path;
    centred surfaces) is chosen per attitude with care. No option is assumed safe from inverted or vertical, and the choice is
    justified from the traced behaviour before any change from today's;
  - recovery as fast as the configuration allows;
  - an **in-flight re-arm path** that is designed and bench-tested;
  - the companion's MSP traffic is **measured against the R-3 caps**, and a guard is added only on a path that can exceed them
    (2026-11-12), so a misbehaving companion cannot load the flight controller;
  - **a flight-controller watchdog** *(reverted/deferred 2026-11-30 — L9/R-4)*: STM32F7 IWDG introduces concrete false-reboot hazards (`flash_erase`, `serialPassthrough`, `esc4way`, `dump all`, `HAL_IWDG_Init` boot-loop, mid-air disarm + airborne gyro recal), and upstream INAV 8/9/10 intentionally omits IWDG; watchdog protection lives on Xiao (L6) only. The companion's UART ignores non-MSP bytes via simplified 1-file `msp_serial.c` (L8 / R-7, no `PG_SERIAL_CONFIG`/CLI change; USB VCP unaffected);
  - **minimal pilot actions to regain control after a failsafe**: the candidate procedures (DROP vs LAND) and re-arm paths are
    compared on the number and kind of actions the pilot needs once the link returns, as well as on time;
  - `failsafe_delay` bench-tested at **5** first.
  Intentional in-flight fault testing is out of scope for this feature's flights; it needs a large open site (research R17).
- **FR-016**: The re-fly MUST fly 044-t1 g800 on the configuration recorded under FR-007, with the policy on INAV's estimate. No
  companion frame flies on the re-fly (FR-015; 2026-11-12).
- **FR-017**: For the re-fly, settings in the rate loop, and settings that change observation delay, MUST be held at the
  configuration of record. The exception is a setting whose change the simulator models first, with g800 re-evaluated on it.
  Changes that only improve estimate accuracy are allowed.
- **FR-018**: The re-fly analysis MUST report estimator faults per engaged span, and MUST compare tracking and control with the
  11-08 flight as flown, excluding faulted spans and listing them.
- **FR-019**: If article 2 flies, its data MUST be analysed and reported separately, with its own configuration of record.

### Functional Requirements — phase 0c & phase 1–1b (rescoped 2026-11-30: M1 parity, safety & fresh M1 baseline; former M2 FR-020–FR-024 moved to [`046-m2-tracking/README.md`](../046-m2-tracking/README.md))

- **FR-020 (CRRCSim & ACRO Parity):** CRRCSim and `Cntrl_InavFwRate` MUST resolve audit findings **F-03** (wire all 12 IMU imperfection globals into `rawImuSample()` and the ACRO gyro feed), **F-05** (`entryNorthOffset` +N and `entryAltOffset` +Down NED signs, removing tracker compensating negation), **F-06** (remove duplicate `* M_TO_FT` thermal wind drift), **F-07** (arena-derived `ENTRY_SAFE_ALT` clamps), **F-08** (INAV-matched throttle deadzone/idle-step/slope + 1st-order `craftThrustTau` lag), **F-09** (elevon `smix ±100` saturation clipping), **F-10** (25 Hz PT1 gyro filter upstream of P/I/D so setpoint steps are unfiltered), **F-11** (`CD_stall` preserved across reset), **F-13c** (5 ms `a_world`/`q` substep ordering), and **F-16/F-17** (`DebugSample`/`PhysicsTraceEntry`/`PidInternals` and scenario-reset elevator fixes).
- **FR-021 (Config Hygiene, Entry Dither & Tooling):** All 8 `autoc*.ini` files MUST sync 043/044 craft-variation, wind-envelope, and lexicase keys (**F-04**), enable modest entry position dither (`EntryPositionRadiusSigma`, `EntryPositionAltSigma`), validate `AccelScaleG == kAccelScale_g` and `beaconMountY ±0.386` (**F-07**), and harden `inih` (`INI_INLINE_COMMENT_PREFIXES ";#"` without poisoning strings, fail-loud on unknown keys, parse error line numbers, `INI_MAX_LINE ≥ 2048`). `tools/renderer.cc` MUST fix Xiao pitch stick polarity, text-loader 26×/16× unscaling, and v7 decoding (**F-14**); `EvalResults::dump()` MUST use direct Tait-Bryan `[roll, pitch, yaw]` (**F-15**).
- **FR-022 (INAV & Xiao Safety + Flight Log v7):** `MSP2_INAV_LOCAL_STATE` MUST replace the truncated 32-bit `packBoxModeFlags` with deterministic semantic `uint32_t` status flags (**F-01**: `ARMED`, `FAILSAFE_ACTIVE`, `ANGLE_MODE`, `MSPRCOVERRIDE_ACTIVE`, `RX_LINK_OK`, nav-valid; bit 24 reserved = 0 while INAV IWDG is deferred) with fail-loud wire-size checks on Xiao. INAV (`~/inav` branch `autoc`, 3 tiny files only) MUST implement **L8** (simplified 1-file `msp_serial.c`: unconditionally skip non-MSP bytes on `USART1..USART8`, zero `PG_SERIAL_CONFIG`/CLI change, USB VCP & softserial unaffected); **L9** (INAV IWDG watchdog) is **reverted/deferred** due to concrete false-reboot hazards (`flash_erase`, `serialPassthrough`, `esc4way`, `dump all`, `HAL_IWDG_Init` boot-loop, mid-air disarm + airborne gyro recal; upstream INAV 8/9/10 omits IWDG; watchdog lives on Xiao L6 only); **C1** (`mspOverrideInit` recovery window) is audited & deliberately preserved per `c412bfd76` / T057 (~700 ms handoff window primes NN 0.8 s history, matching `EngageDelayMsec = 750`). Xiao MUST implement **L2** (no armed-reboot re-engage), **L3** (non-finite NN guard), **L4** (neutral motor-off stop frames + disarm span-summary ordering), **L6** (1 s control-loop watchdog), **F-13b** (fresh orientation before `resetHistory()`), **F-17** (`-fno-finite-math-only`), BLE boot-hang removal, `embedded_pathgen_selector.h` 0.05 rad sync, **flight log v7** (`timestamp_us` + `status_flags`), and `inav-bench.cfg` `smix ±100` parity.
- **FR-023 (Documentation & Conventions):** `docs/COORDINATE_CONVENTIONS.md` MUST be rewritten to resolve all 9 audit findings in `coordinate-audit.md` §4 plus **F-12** (`AIRSPEED` / `relVel` = 3D groundspeed on both sim and real) and publish exact raw-INAV and post-msplink Ground Verification Protocol signs.
- **FR-024 (Fresh M1 Baseline Bake & Flight):** After G1b, Phase 0d (G1c diagnostic smoke gate), and the operator's clean `rebuild-perf.sh` + regression gate, a fresh 800-generation M1 baseline (`045-t3`) MUST be trained on the parity-fixed sim + entry dither + Phase 0d objective/interface, pinned `retain=keep` in `autoc-m1`, and flown on Article 1 after remaining hardware calibrations (F-02 compass alignment, outdoor GNSS/mag cal, gyro scale, blackbox B1, `rc_expo` writeback) and bench verification of US9 firmware + `rc_expo`.
- **FR-024a (Mars Climate Orbiter Verification Rule):** Every coordinate, sign, unit, or polarity tweak MUST have an automated unit/sim cross-check test proving BOTH sign and physical magnitude, and every hardware-facing tweak MUST have an explicit bench verification check before flight.
- **FR-024b (Action Interface — INAV Native `rc_expo = 65`, locked 2026-12-03):** `autoc`'s ACRO action interface MUST retain 20 Hz cadence and INAV ACRO rate control, expanding NN resolution inside INAV's Gaussian `aP` stabilizer well via INAV's native **`rc_expo = 65`** on `control_profile 1` ($y(x) = x((1 - e) + e x^2)$, $e = 0.65$, preserving full `±240 / ±360 °/s` throw at `|x| = 1.0`). Pilot MANUAL mode MUST remain 100% linear (`manual_rc_expo = 0`, `manual_rc_yaw_expo = 0` — independent of `rc_expo` per INAV `fc_core.c:397-399`). `rc_expo` MUST require zero INAV firmware change and zero Xiao firmware change; CRRCSim (`inav_fw_rate.h`, `cntrl_inavfwrate.cpp`, `hb1_streamer.xml` `rcExpo="65"`) MUST model INAV's `rcLookup` (`rc_curves.c:56-60`) bit-for-bit, verified by an automated Mars Climate Orbiter unit test, and Article 1's applied `rc_expo = 65` MUST be bench-verified in `T110`/`T122`.
- **FR-024c (Primary Objective — Unified M1 + M2 Surface 2 `S2B` & Leaky Streak, locked 2026-12-03):** `FitnessComputer` (`src/eval/fitness_computer.cc`, shared by `autoc`, `crrcsim`, and `xiao`) MUST implement Unified Surface 2 peaked behind the target/rabbit with locked `S2B` defaults **`a_goal = -3.0 m`** (`FitGoalAlong`), **`S_behind = 5.0 m`** (`FitDistScaleBehind`), **`S_ahead = 2.0 m`** (`FitDistScaleAhead`), **`C = 45°`** (`FitConeAngleDeg`), **`a_apex = 0.5 m`** (`FitApexOffset`), **`d_core = 0.0 m`** (`FitCoreRadius`), **`θ_core = 0.0°`** (`FitCoreAngleDeg`) — configurable to `S2A` flat-ball mode (`d_core = 1.0`, `θ_core = 15°`) via `.ini` only — eliminating both the `1/d` cusp singularity and the discontinuous `a = 0+` 80% cliff while keeping the `1 m` crash hull strictly below the `0.50` streak contour (`s(-1, 0) ≈ 0.463 < 0.50`) and bounding `‖∇s‖ < 0.40 /m` everywhere. Hard 1-tick streak resets MUST be replaced by asymmetric leaky accumulation/decay locked at **`FitStreakDecayRatio = 4.0`** (`+1/tick` inside, `-4/tick` outside, clamped `[0, streak_steps]`; `1.25 s` drains a 5 s streak) consistently across `FitnessComputer::applyStreak` and `EnvelopeState::advance` so sim and Xiao `SCORE_GRAD_*` multiplier weighting remain identical.
- **FR-024d (Composite Control-Effort Tie-Break, Selection Hygiene & Weight Decay, locked 2026-12-03):** The conditional tie-break inside each tracking lexicase case MUST replace airframe-only `excess_rotation` with a clean, dedicated, crash-safe, all-attitude-safe composite control-effort metric (`control_effort`) locked to Option A + throttle chatter:
  $$e_t = \big(u_{\text{pt},t}^2 + u_{\text{rl},t}^2\big) + \tau_s^2\big((\Delta u_{\text{pt},t})^2 + (\Delta u_{\text{rl},t})^2 + (\Delta u_{\text{th},t})^2\big), \qquad \tau_s = 2.0 \;(\tau_s^2 = 4.0)$$
  including throttle chatter `Δu_th²` so dither cannot migrate onto throttle (while throttle magnitude stays priced by `energy_score`), keeping inverted level flight at zero pitch/roll rate cost and leaving smooth Split-S/loops/rolls unblocked by primary tracking gating (`excess_rotation` / `rotRatio` stays logged strictly as its airframe-rotation diagnostic). Selection MUST close the unpenalized early-crasher `energy_score` exploit via **E1a** (crash-pad missed ticks at full throttle `1.0^{2.5} · kCadenceTickScale`, keeping `energy_score` standalone) AND align elitism (`AddBestToNewPopulation` / elite selection) with the lexicographic tie-break using a locked **`0.5%` band of `|best_raw_score|`** rather than raw `sum(score)` alone. `nn_gaussian_mutation` MUST apply mild L2 weight decay locked at **`NNWeightDecay = 0.003`** to prevent unbounded ~5× Xavier `tanh`-relay inflation. Prefer clean, direct field/key names, remove obsolete/dead tie-break shims (`ExcessRotationAxisMode::Independent` / `stability_score`), remove silent default parameters on `FitnessComputer` (all 11 arguments explicit) and `EnvelopeState::advance` (all 4 arguments explicit), and bump `.dmp` to **v7** (`EvalResults::kSchemaVersion = 7`) carrying all 10 Phase 0d `RecordedRunConfig` provenance fields so `renderer` and `dmp-dump` have zero silent fallback defaults and v6 artifacts fail loud (Constitution III, V, VII).
- **FR-024e (Pre-Bake Diagnostic Smoke Gate):** Before launching the 800-gen `045-t3` bake, a 150–200 gen diagnostic smoke MUST run and pass all calm-control and tracking criteria in SC-008a.

### Functional Requirements — process

- **FR-025**: Changes that affect training determinism MUST pass the operator-driven regression gate before any run.
- **FR-026**: Every schema change (state stream, flight log, training artefact) MUST be greenfield, with readers that fail loud on a
  mismatch. Retained baselines MUST be extracted before a change orphans them.
- **FR-027**: The configuration of record MUST be updated in the repository with each change set, so every flight names the exact
  configuration it flew.

### Key Entities

- **Configuration change set**: an ordered set of controller settings, each with its class, evidence, read-back and effect on what
  the policy was trained on. One per flight.
- **Estimator fault flag**: per engaged span, derived offline from the blackbox: position and altitude validity, uncertainty, and
  frozen or stepped. Advisory only.
- **Semantic status flags (F-01)**: deterministic `uint32_t` bitfield in `MSP2_INAV_LOCAL_STATE` (`ARMED`, `FAILSAFE_ACTIVE`, `ANGLE_MODE`, `MSPRCOVERRIDE_ACTIVE`, `RX_LINK_OK`, nav-valid) replacing truncated dynamic box bitmasks.
- **Flight log v7**: Xiao QSPI binary log carrying per-tick `autoc_state.timestamp_us` (for exact transport-delay measurement) and semantic `status_flags`, decoded by `tools/renderer.cc`, `flight_logger.html`, and `flightlog_decode.py`.
- **Drift report**: per span and per source: attitude, velocity and position drift over the span.
- **Span-local inertial frame**: the companion's own state estimate, from engage to disengage (US6, optional post-flight decision).

---

## Success Criteria *(mandatory)*

### Measurable Outcomes

**Phase 0 (to G1)**

- **SC-001**: For one full report cycle on a run trained with the cache, the training box downloads zero artefacts it wrote itself,
  and at most one copy of anything else. The month's egress stays inside the free tier (100 GB).
- **SC-002**: A ~300 kB flight log downloads in under 60 s with the phone ~3 m from the aircraft. An interrupted download resumes and completes
  byte-identical.
- **SC-003**: The drift report exists for every engaged span of 11-08 and 10-18. It reproduces from committed tools and names the
  better attitude source in high-load manoeuvres. The attitude-stability budget states, for each candidate source, whether < 1°
  over a span is reachable under the measured load.
- **SC-003a** *(if US6 is adopted)*: On the flight that carries it, the shadow frame is logged for 100 % of engaged ticks, and its attitude drift per
  span is reported against the budget and against INAV's.
- **SC-004**: 100 % of changed controller settings (including **F-02** external compass alignment and outdoor GNSS/mag calibration) have a class, evidence and a post-reboot read-back on record. Article 1's receiver model and constellations are recorded.
- **SC-005**: In a bench run with satellite reception blocked, the offline tool flags the affected blackbox interval and no flight
  behaviour changes.

**Phase 0c & 1 — M1 Parity, Safety & Fresh M1 Baseline (G1b / G2 / Outcome)**

- **SC-006**: Full desktop build (`autoc`, `crrcsim`, `tools/renderer`) and `ctest` pass 100%, including automated sign + magnitude tests for every coordinate/sign/unit/polarity tweak (F-03, F-05–F-11, F-13c, F-14, F-15) and `inih` unknown-key / `#` comment checks across all 8 `autoc*.ini` files.
- **SC-007**: Xiao (`pio run`) and INAV (`MAMBAF722_2022A`, `MATEKF722MINI`, `HGLRCF722LITE`) compile-clean, and every hardware-facing tweak (F-01 TX-off failsafe, F-02 external compass alignment, F-08/F-09 throttle/elevon polarity, Phase 0d `rc_expo` ACRO curve + linear pilot MANUAL stick verification, L2/L3/L4/L6/L8/C1, flight log v7 decode) passes its explicit bench verification check before flight.
- **SC-008a *(Pre-bake Diagnostic Smoke Gate — G1c, 2026-12-03)*:** Before launching the 800-gen `045-t3` bake, a 150–200 gen diagnostic smoke on the Phase 0d objective & `rc_expo` interface MUST pass all of: `pt_cap < 5%`, `rl_flips < 7/s`, `ac_rl > +0.3`, `smixClip < 10%`, median `aP_pitch > 0.30`, `dist_mean ≤ 7–8 m`, `0` crashes (`0/294`), and clean tracking across routine all-attitude paths (`p2 Fig8`, `p4 SplitS`, `p3 randomA`, `p5 randB`).
- **SC-008**: After SC-008a passes, a fresh 800-generation M1 baseline (`045-t3`) trained on the parity-fixed sim + entry position dither + Phase 0d objective/interface completes, passes fixed-eval (including calm-control verification and cold-start acquisition probe), and is pinned `retain=keep` in `autoc-m1` as the handoff source for `046-m2-tracking`.
- **SC-009**: The Article 1 acceptance flight carries the added blackbox B1 fields for 100% of engaged time and flight log v7 `timestamp_us` + `status_flags`, confirms nav continuity (or flags/excludes faults), resolves measured command transport delay, and documents tracking/control results in `specs/045-m2-tracking/outcome.md`.

*(Former M2 success criteria SC-008–SC-011 moved to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).)*

## Assumptions

- Prior flight baseline of record is 044-t1 g800 (`a5ed3521ea1e70b7`), flown 11-08 on article 1; 045 replaces it with a fresh parity-verified M1 800-gen baseline.
- Remaining Article 1 hardware calibrations (gyro scale, F-02 compass alignment, outdoor GNSS/mag cal, blackbox B1) complete before any 045 flight.
- Every structural firmware/safety change is bench-proven before flashing to the flight article, and staged in flight per operator approval.

## Out of scope

All M2 tracking phases — camera model updates, `TrackerSignalMode=PERFECT`, M2 input-domain audit (FR-022), F-13a aux predictor clipping, 041 predictor E1–E2 / topology decision, sim-only M2 bake, and realistic signal — are **moved to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md)**; any new disengage reason based on estimator faults; companion-hosted inner (rate) loop (backlog); replacing INAV's fallback; building camera hardware improvements (042/031).
