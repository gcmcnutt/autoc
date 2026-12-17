# Feature Specification: 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Feature Branch**: `047-sim-plant-m2-flight`

**Created**: 2026-12-16

**Status**: Draft

**Input**: User description: "047 feature — refined simulator plant aligned to measured real-flight cruise speed and stall yaw damping (with advisory throughput profiling; long-run checkpointing deferred), updated path generation with cruise-aligned rabbit speed bounds (keeping existing course geometries as-is, constant nominal flight speed on onboard controller, unified desktop/onboard path definitions), improved M1 training and Article 1 flight (proceeding without Article 2 until hardware is ready), full-scale PERFECT-vision M2 training on the refreshed plant and M1 trajectory library, and real-air virtual-target M2 flight using 6 selected M1 training scenarios embedded via a unified mode-switched export workflow with the exact same engage-origin strategy as M1, plus coordinate convention documentation sync (failsafe review and realistic camera layers deferred)."

## Clarifications

### Session 2026-12-16

- Q: Should the simulated M1 target move at a fixed ground-referenced speed envelope, or adjust its ground speed along the course for the local wind so its required airspeed always stays flyable? → A: Keep ground-referenced target speed; keep nominal speed achievable with maneuvering/full-throttle headroom across Article 1's multi-flight speed spread (~13–14 m/s nominal, above ~12 m/s idle glide and well below ~18–21 m/s Vmax, rather than pushing to 16–17 m/s) and tighten bounds around that achievable envelope (Option A, revised after checking git history `a89b64f7`/`e6708741` and Flights 1/2/4 full-throttle speeds).
- Q: For post-flight replay of real-air M2 virtual-target flights, should the onboard flight log record only the active scenario identifier or also record the virtual target's position and attitude on every tick? → A: Record both the span-header scenario/arena ID + source library provenance AND the virtual target's per-tick position and attitude via a clean format version bump so logs replay self-contained without S3 fetches (Option A).
- Q: How should the M2 export workflow select which 6 scenarios (out of the 294-scenario M1 training library) to embed for onboard virtual-target playback? → A: Auto-select one zero-crash, full-length scenario per course slot (0–5) purely by lowest wind speed, preserving recorded M1 arena positions and entry offsets verbatim as a realistic feature, with an optional CLI override to pin specific scenario IDs (Option B).
- Q: During real-air virtual-target M2 flight, what should the onboard controller do if the real aircraft enters the simulated 1 m collision-hull sphere around the virtual target? → A: Keep flying cleanly without disengaging on virtual hull contact, and flag/record virtual hull-sphere entries in the flight log for post-flight scoring (Option A).
- Q: What quantitative simulation flight-safety gate must the refreshed M2 elite pass before clearing it for real-air virtual-target flight on Article 1? → A: Hard gates are completion (`≥ 98%`), `0` hull strikes, unseen-target retention (`≥ 90%`), and passing the high-gain pitch-oscillation stress check; pitch/roll spectral smoothness and visual playback review serve as advisory operator sign-off so early M2 real-air flights prioritize testing complex pursuit and partial observability ahead of live camera work (Option C).

## Execution Order

Although User Stories 1 through 4 are all **P1** (each essential to reaching a flight-worthy M2 controller on the corrected aircraft model), they execute in a strict causal chain:

1. **US1 (Refined Sim Plant & Normalization)** + **US2 (Cruise-Aligned Target Speed & Unified Pathgen)** land first and together define the calibrated simulation environment and observation scaling.
2. **US3 (Improved M1 Bake, Article 1 Flight & Source Library Export)** trains and flight-validates the new M1 baseline on the calibrated plant, then exports the fresh training and unseen-target trajectory libraries. *(If Article 2 becomes flight-ready during 047, an optional mid-feature decision point allows flying it and re-centering the plant before US4.)*
3. **US4 (Full-Scale `PERFECT`-Vision M2 Bake & Validation)** trains and validates the M2 pursuit policy on the calibrated plant and US3's fresh trajectory library.
4. **US5 (Onboard Virtual-Target M2 Deployment & Real-Air Flight)** packages US4's validated M2 policy with 6 selected scenarios from US3's training library onto the flight companion, passes bench parity checks, and executes the first real-air virtual-target M2 flight.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Real-Cruise Plant Calibration, Stall Damping & Normalization Sync (Priority: P1)

An autopilot engineer calibrates the simulated aircraft's drag, thrust, drag-variation spread, and post-stall rotational damping against Article 1's multi-flight measurements (Flights 1, 2, and 4: ~12 m/s idle glide, ~13.5–18.5 m/s cruise spanning fresh full-streamer to lighter-drag flights, and ~18–22 m/s full-throttle ceiling, without unphysical flat-spin windup), updates ballpark cruise-speed observation normalization cleanly with fail-loud format versioning, checks for low-effort simulation throughput wins (advisory), and brings the project's coordinate and control reference document up to date with the current flight stack.

**Why this priority**: Real Article 1's speed envelope spans roughly 13.5–18.5 m/s cruise (depending on streamer drag) with ~12 m/s idle glide, whereas the current simulated aircraft is noticeably draggier with a narrow drag-variation spread. Calibrating the nominal plant and drag spread to multi-flight reality (while preserving full-throttle Vmax realism and stall damping) ensures every downstream M1 and M2 training run learns on an honest model of the real aircraft.

**Independent Test**: Can be fully tested before any full training run by flying controlled throttle-step and deep-stall sweeps in the simulator against Article 1's measured throttle-to-airspeed envelopes (Flights 1, 2, and 4) and pitch/roll frequency response, verifying unit tests for stall yaw damping and observation normalization/version rejection, and reviewing the updated coordinate reference against active configs.

**Acceptance Scenarios**:

1. **Given** the calibrated aircraft model in calm air, **When** steady-flight throttle sweeps are evaluated across idle glide, mid-throttle cruise, and full-throttle flight, **Then** simulated equilibrium airspeeds sit centered across Article 1's multi-flight measured envelope (~12 m/s idle glide, ~15–16 m/s nominal cruise, ~19–21 m/s full-throttle level ceiling, with per-scenario drag variation spanning Flight 2's ~13.5–18 m/s fresh-streamer band through Flight 4's ~17–21 m/s lighter-drag band) within 10% while preserving the Flight 2+3 pitch and roll frequency-response match.
2. **Given** an out-of-envelope deep-stall entry in the simulator, **When** the aircraft departs into a stall spin, **Then** nonlinear rotational yaw damping bounds the peak yaw rate to a physically plausible regime (eliminating multi-thousand deg/s runaway flat spins) without altering normal attached-flight yaw damping.
3. **Given** the updated ballpark cruise-speed normalization for airspeed observations, **When** an older incompatible controller weight file or log artifact is loaded by updated tools, **Then** the system rejects it loudly with explicit version/signature diagnostics rather than silently applying mismatched scaling.
4. **Given** the updated coordinate and control conventions reference document, **When** audited against the active simulator, training, and flight companion configurations, **Then** every listed input slot, scaling factor, optic geometry, estimated-airspeed definition, and control-polarity/override setting matches the active system.

---

### User Story 2 - Cruise-Aligned Target Speed Envelope & Shared Path Definitions (Priority: P1)

An autopilot engineer raises and narrows the M1 synthetic target's speed distribution so real-world aircraft cruise sits cleanly inside the simulated target envelope across wind conditions, keeps the existing six standard course geometries unchanged, locks the onboard flight target speed to the nominal center of that envelope, and unifies the desktop and onboard path-generation definitions so both sides stay synchronized automatically.

**Why this priority**: Even with an accurate aircraft plant, driving the M1 target at 12 m/s groundspeed forces stall-speed downwind chases in training and chronic overshoots in real flight. Aligning the target speed envelope to real cruise—without over-tuning course radii to one specific airframe—produces realistic M1 tracking and cleaner M1 trajectories for M2 pursuit.

**Independent Test**: Can be tested independently via automated path-generation and speed-envelope unit tests verifying that desktop and onboard path generators produce identical geometry for all six standard courses, that simulated target speeds stay within the configured cruise-centered bounds, and that the onboard flight target advances at the shared nominal cruise constant.

**Acceptance Scenarios**:

1. **Given** the updated M1 target speed configuration, **When** scenarios are generated across the full 0–8 m/s wind envelope, **Then** the purely ground-referenced target speed distribution is centered at an achievable maneuvering speed (~13–14 m/s nominal, above ~12 m/s idle glide and leaving real full-throttle catch-up headroom below ~18–21 m/s Vmax across Flight 2 through Flight 4 drag states) with bounds matched to that achievable envelope and no wind-projected target speed coupling.
2. **Given** all six standard course types (including both deterministic patterns and seeded random courses), **When** generated on the desktop training/evaluation side and on the onboard flight companion, **Then** both use the single unified path definition with matching geometry and canonical `(0, 0, 0)` origin (retaining existing course shapes and random-course bounds unchanged).
3. **Given** an onboard M1 flight engagement, **When** the synthetic target advances along the selected course, **Then** it moves at a constant speed equal to the nominal center of the training speed distribution, sourced from the same shared constant as the training configuration.

---

### User Story 3 - Improved M1 Training, Real-Flight Validation & M2 Source Library Export (Priority: P1)

An autopilot engineer enables proven anti-stall evolutionary search settings for M1, runs a full-scale M1 training bake on the refined aircraft plant and cruise-aligned target envelope, validates generalization and pitch-oscillation robustness across the full evaluation suite, flies the resulting M1 controller on Article 1 to verify tighter tracking without S-loop throttle chopping, and archives fresh topology-independent training and unseen-target trajectory libraries for M2.

**Why this priority**: M2 learns pursuit directly from recorded M1 flights. A calibrated, cruise-matched M1 controller proven in real Article 1 air both validates the refined plant end-to-end and supplies physically realistic, real-cruise target trajectories for the big M2 bake.

**Independent Test**: Can be fully tested by completing the 800-generation M1 training run, passing all evaluation tiers and the high-gain pitch-oscillation stress check, executing an Article 1 acceptance flight with decoded flight logs showing reduced overshoot/throttle-chopping alongside calm pitch/roll rates, and verifying the exported trajectory libraries load cleanly.

**Acceptance Scenarios**:

1. **Given** the calibrated plant, cruise-aligned target speed envelope, and anti-stall evolutionary search settings, **When** a full 800-generation M1 training run completes, **Then** the elite reproduces bitwise on tier-0 replay, achieves near-zero crashes across nominal training and unseen evaluation tiers, and passes the pitch-oscillation stress check without 200-generation convergence stalls.
2. **Given** the newly trained M1 controller deployed to Article 1 and verified props-off on the bench, **When** flown across standard courses with `LOITER → AUTOC` wind-snapshot engagement, **Then** real-air pitch and roll smoothness stay within the calm 046 envelope while tracking tightness improves and real-cruise overshoot S-loops and idle throttle chops decrease relative to Flight 4.
3. **Given** the validated M1 elite and its 7×7 unseen-course evaluation run, **When** exported into topology-independent trajectory archives and pinned for retention, **Then** both the 294-scenario training library and 49-scenario unseen-target library archive cleanly with full seed and run provenance.

---

### User Story 4 - Full-Scale `PERFECT`-Vision M2 Pursuit Training & Validation (Priority: P1)

An autopilot engineer runs a full-scale 800-generation `PERFECT`-vision M2 pursuit training bake on the calibrated aircraft plant using US3's fresh M1 trajectory library (retaining the proven population-health and calmness selection levers), validates zero-shot generalization on unseen targets, environmental sensitivity, control smoothness, and visual flight plausibility, and pins the resulting M2 controller as the flight candidate.

**Why this priority**: This produces the actual M2 pursuit controller intended for real-air virtual-target flight, trained on the honest real-cruise aircraft model and matching target speed envelope so sim-to-real transfer holds in flight.

**Independent Test**: Can be fully tested by completing the M2 training run, passing bitwise replay, 7×7 unseen-target evaluation, environmental sensitivity tiers, smoothness/collision checks, and visual trajectory inspection in the 3D/HUD playback viewer.

**Acceptance Scenarios**:

1. **Given** the calibrated plant, US3's pinned 294-scenario M1 trajectory library, `PERFECT` camera mode with the 1.26 mm circular optic and airframe obstruction, and the proven M2 population/calmness selection levers, **When** a full 800-generation M2 training run completes, **Then** the population stays healthy throughout training, converges to strong close-in pursuit with zero or near-zero hull strikes and out-of-bounds crashes, and passes the high-gain pitch-oscillation stress check (with pitch/roll spectral smoothness logged for advisory operator review).
2. **Given** the trained M2 elite evaluated against US3's 49 unseen target trajectories and environmental sensitivity tiers, **When** full M2 evaluation and visual inspection run, **Then** zero-shot retention stays high with low crash rate, zero hull strikes, plausible blind-gap reacquisition, and visually coherent pursuit behavior in 3D and camera-HUD playback.
3. **Given** a passing M2 elite, **When** archived for retention, **Then** its checkpoint, seed, source-library reference, and evaluation metrics are pinned and recorded in the feature's outcome provenance.

---

### User Story 5 - Onboard Virtual-Target M2 Deployment & First Real-Air M2 Flight (Priority: P2)

An autopilot engineer packages the validated M2 pursuit controller and 6 selected trajectories from the 294-scenario M1 training library onto a dedicated onboard M2 build using a unified mode-switched export workflow, anchors M2 engagement with the exact same virtual-origin strategy as M1, proves desktop-vs-onboard synthetic vision parity and bench timing margins, and executes the first real-air virtual-target M2 flight on Article 1 with exact scenario provenance logged for post-flight replay.

**Why this priority**: Real-air flight against an onboard virtual target with synthetic `PERFECT` vision de-risks the entire onboard M2 sensing, state-gathering, inference, logging, and wind-latch pipeline on real aircraft dynamics before live IR camera hardware is integrated.

**Independent Test**: Can be tested independently (once an M2 policy and M1 trajectory library exist) by running the mode-switched export command, passing automated desktop-vs-onboard synthetic projection parity tests, passing a powered props-off bench run confirming 20 Hz timing and decodable flight logs with recorded scenario IDs, and flying a supervised virtual-target M2 sortie on Article 1.

**Acceptance Scenarios**:

1. **Given** a trained M2 weight file and the pinned 294-scenario M1 training trajectory library, **When** the operator runs the unified export command in M2 mode, **Then** it generates both the onboard M2 policy artifact and the embedded table of 6 selected scenarios (one zero-crash, full-length trajectory per standard course slot 0–5 auto-selected purely by lowest wind speed—preserving recorded arena positions verbatim—or pinned via optional explicit scenario-ID overrides), along with embedded scenario/arena identifiers and provenance metadata, compiling cleanly within the companion controller's Flash and RAM limits alongside the canonical M1 build.
2. **Given** identical chase aircraft and virtual target poses across roll, pitch, yaw, crossing, inverted, occluded, and out-of-FOV geometries, **When** processed by the desktop simulator's synthetic camera pipeline and the onboard M2 synthetic camera pipeline, **Then** every projected beacon coordinate, uncertainty/visibility flag, pair span, span rate, target tilt, and blind duration matches within tight numerical tolerance (`≤ 1e-5`), verifying both sign and physical magnitude.
3. **Given** an onboard M2 engagement initiated from real flight (including `LOITER → AUTOC` wind-snapshot latch), **When** the companion activates the selected virtual target (from the 6-slot pilot selector), **Then** it uses the exact same engage-origin anchoring strategy and shared logic as M1 (aircraft engage position becomes virtual `(0, 0, 0)` in fixed NED orientation, virtual arena centered at `(0, 0, 0)`, no extra coordinate offsets, sign inversions, or yaw rotations), and records both the active M1 scenario/arena ID + source provenance in the span header and the virtual target's per-tick position and attitude so post-flight analysis can replay the flight self-contained without fetching external archives.
4. **Given** the M2 virtual-target firmware has passed powered props-off bench verification (zero tick overruns, zero MSP dropouts, valid self-contained 70-input/3-output flight log decode including target pose and scenario provenance, verified RC9 pilot escape and failsafe lockout), **When** flown on Article 1 in real air, **Then** the aircraft executes stable, flyable ACRO pursuit of the virtual target across engaged spans with clean wind-latch operation, zero timing overruns or nav/MSP faults, and full self-contained post-flight reconstructability against the logged virtual target trajectory.

---

### Edge Cases

- **Incompatible legacy weights or trajectory libraries**: Loading a prior-layout weight file (different cruise-speed normalization or layout version) or a missing/corrupted trajectory library must abort immediately with explicit version/signature mismatch details rather than silently running with skewed inputs.
- **Virtual target trajectory end before pilot disengage**: When the active embedded M1 virtual target trajectory reaches its final recorded sample during an engaged M2 flight span, the onboard controller must cleanly end the span with a path-complete disengage reason and send neutral stop frames, matching M1's end-of-path safety behavior.
- **Virtual target 1 m hull-sphere entry during real flight**: Entering within 1.0 m of the virtual target during real-air M2 flight must NOT trigger a mid-air disengage or stop-frame sequence; the onboard controller keeps flying normally and flags the close-pass/virtual-hull-entry event in the flight log for post-flight scoring.
- **Blind initial acquisition at engage**: Because M2 uses the exact same engage-origin anchoring as M1 (without rotating or shifting the virtual target to artificially place it in front of the aircraft), engaging off-heading or displaced from the virtual target's initial position can start blind; the onboard synthetic camera must emit valid blind sentinels and `time_since_seen` ramp without NaNs, uninitialized history, or divide-by-zero artifacts, allowing the trained policy's blind-reacquisition behavior to operate safely.
- **Real-world wind vs calm recorded virtual target**: In moderate Baylands wind, the chase aircraft flies in moving air while the calm-air virtual target plays back in the engage-anchored virtual NED frame; if the chase approaches the virtual arena boundary, Earth-referenced arena boundary cues must remain active and accurate, and the pilot retains immediate RC9 override escape at all times.
- **Scenario selection missing a calm/clean candidate**: If automated 6-of-294 selection encounters a course slot where no scenario meets default calm-wind or zero-crash criteria, the export tool must fail loudly or require explicit operator override rather than silently embedding a crashed or truncated trajectory.
- **Dual onboard build isolation**: Building the canonical M1 onboard image and the M2 virtual-target onboard image must remain cleanly separated so M1 builds never pull in tracker-only trajectory tables and M2 builds never pull in retired M1-only scoring code, while both remain compile-verified.
- **Deep stall near ground/floor**: With nonlinear post-stall yaw damping active, stall departures must still terminate cleanly on arena floor or ground impact without numerical instability (`NaN`/`Inf` in orientation or angular rates).

## Requirements *(mandatory)*

### Functional Requirements

#### Sim Plant, Physics, Normalization & Documentation (US1)

- **FR-001**: The simulator aircraft model MUST be calibrated against Article 1's multi-flight measured throttle-to-airspeed behavior (Flights 1, 2, and 4: ~12 m/s idle glide, ~15–16 m/s centered cruise, ~19–21 m/s full-throttle level ceiling, with per-scenario drag variation covering both Flight 2's heavier fresh-streamer drag and Flight 4's lighter drag) while preserving the Flight 2+3 validated pitch and roll closed-loop frequency response.
- **FR-002**: The flight dynamics model MUST include nonlinear post-stall rotational yaw damping (quadratic in yaw rate) so deep-stall departures stay physically bounded without perturbing normal low-rate attached flight.
- **FR-003**: Automated verification MUST prove both the calibrated steady-flight speed curve across throttle settings and bounded post-stall yaw rates in deep-stall test cases.
- **FR-004**: Airspeed observation normalization MUST be updated to a ballpark real-cruise scale consistent with the calibrated plant, accompanied by an atomic layout version/signature bump so mismatched prior-version controller weights or artifacts fail loudly on load (no silent compatibility shims).
- **FR-005**: Simulator and training evaluation throughput MAY be profiled and improved on an advisory basis; any optimization MUST preserve bitwise deterministic evaluation replay and MUST NOT block feature progress if profiling reveals no low-effort wins.
- **FR-006**: The project's canonical coordinate and control conventions reference document MUST be updated to accurately reflect the current input layout, estimated-airspeed definition, 1.26 mm circular camera geometry, tuned pitch plant/control parameters, and override-channel configuration.

#### Path Generation & Cruise-Aligned M1 Target Envelope (US2)

- **FR-007**: Existing M1 standard course geometries (all six course types, including seeded random courses and canonical `(0, 0, 0)` origin) MUST remain structurally unchanged without constraining random-course turn radii to a single airframe's turning capability.
- **FR-008**: The M1 synthetic target MUST remain ground-referenced (no wind-projected speed coupling) with its nominal speed set at an achievable maneuvering center (~13–14 m/s—above ~12 m/s idle glide while preserving real full-throttle catch-up headroom below Article 1's ~18–21 m/s Vmax) and its variation bounds sized to keep real flight inside the simulated target speed envelope.
- **FR-009**: The onboard M1 flight controller MUST drive its synthetic target at a constant speed equal to the nominal center of the M1 training speed distribution, sourced from a single shared definition with the training configuration.
- **FR-010**: Desktop and onboard M1 path generation MUST share a single unified path-generation definition (eliminating manual drift between desktop and embedded copies), verified by automated cross-check tests confirming identical generated path geometry across all six standard courses.

#### Improved M1 Bake, Flight & Source Library Export (US3)

- **FR-011**: M1 training configuration MUST incorporate the proven anti-stall evolutionary search improvements (multi-scale mutation and related convergence hygiene) validated in 046 M2 training while preserving full evaluation parity and bitwise determinism.
- **FR-012**: A full-scale (800-generation) M1 training run MUST be executed on the calibrated plant and cruise-aligned target envelope via the detached training workflow, evaluated across all standard generalization, sensitivity, and pitch-oscillation stress tiers, and its passing elite pinned for retention.
- **FR-013**: The validated M1 elite MUST pass powered props-off bench verification and be flown on Article 1 to confirm real-air cruise-speed alignment, tracking quality, wind-snapshot airspeed estimation, and calm pitch/roll dynamics.
- **FR-014**: Topology-independent trajectory libraries (294 training scenarios and 49 unseen 7×7 scenarios) MUST be exported from the validated M1 elite and pinned for retention as the authoritative input to M2 training and evaluation. *(Article 2 calibration/flight is an opportunistic decision point outside the required critical path until Article 2 hardware is ready.)*

#### Big M2 `PERFECT`-Vision Training & Validation (US4)

- **FR-015**: A full-scale (800-generation) M2 pursuit training run MUST be executed in `PERFECT` camera mode (1.26 mm equidistant circular 73.5° optic, 100 m range, 3-primitive airframe obstruction, zero realistic signal degradation layers) on the calibrated plant and US3's pinned M1 trajectory library, retaining the proven M2 population-health and calmness selection levers.
- **FR-016**: The trained M2 elite MUST be evaluated for bitwise tier-0 replay, zero-shot generalization on US3's 49 unseen target trajectories, environmental sensitivity, hull-strike safety, and high-gain pitch-oscillation stress resilience (hard flight-clearance gates), along with pitch/roll spectral smoothness metrics and 3D/camera-HUD visual playback review (advisory operator sign-off), and pinned for retention if passing.

#### Onboard Virtual-Target M2 Build, Export & Real-Air Flight (US5)

- **FR-017**: The onboard flight firmware MUST support two cleanly separated build targets: the canonical M1 path-following target and a dedicated M2 virtual-target tracker target, with retired M1-only scoring code removed from onboard builds and both targets compile-verified within Flash and RAM budgets.
- **FR-018**: A single unified mode-switched export workflow MUST support both M1 and M2 deployment: in M2 mode, it MUST export the unrolled M2 neural controller AND deterministically select and embed **6 scenarios out of the 294-scenario M1 training library**—one zero-crash, full-length trajectory per standard course slot (0–5) auto-selected purely by lowest wind speed (preserving recorded M1 arena positions and entry offsets verbatim, with an optional CLI override to pin explicit scenario IDs)—together with their exact source scenario/arena identifiers and provenance metadata.
- **FR-019**: Onboard M2 engagement MUST enforce the **exact same virtual-origin anchoring strategy as M1** through shared engage-anchoring logic: capturing the aircraft's raw engage position as virtual `(0, 0, 0)` in fixed NED world orientation with the virtual arena centered on `(0, 0, 0)`, without adding bespoke spawn offsets, sign inversions, or yaw rotations.
- **FR-020**: Automated sign-and-magnitude cross-check tests MUST verify numerical parity (`≤ 1e-5`) between the desktop simulator's `PERFECT` synthetic camera pipeline and the onboard M2 synthetic camera pipeline across roll, pitch, yaw, crossing, inverted, occluded, and out-of-FOV target geometries.
- **FR-021**: Onboard M2 flight logs MUST use a cleanly versioned format that records both (a) the active embedded virtual target's source scenario/arena identifier and source-library provenance in the span header and (b) the virtual target's 3D position and quaternion attitude on every tick alongside the full 70-input / 3-output trace and engage wind snapshot, so post-flight analysis and 3D playback are completely self-contained without requiring external S3 archive fetches.
- **FR-022**: Prior to real flight, the M2 virtual-target onboard image MUST pass a powered props-off bench gate verifying 20 Hz tick timing margin (zero overruns, zero MSP dropouts), clean RC9 pilot escape and TX-loss failsafe lockout, clean end-of-trajectory stop-frame behavior, and valid self-contained flight-log decoding of all 70 inputs, 3 outputs, wind snapshot, scenario/arena ID, and per-tick virtual target pose.
- **FR-023**: Once US4's M2 elite passes simulation gates and US5 passes bench verification, the M2 virtual-target controller MUST be flown on Article 1 in real air to verify stable pursuit, wind-latch operation, and post-flight replayability against the logged virtual target scenarios.
- **FR-024**: During onboard virtual-target M2 flight, entering within the simulated 1.0 m collision-hull radius of the virtual target MUST NOT disengage the active span; the controller MUST continue flying normally and record/flag the virtual hull-sphere contact event for post-flight scoring.

### Key Entities

- **Calibrated Aircraft Plant Model**: The aerodynamic, propulsion, inertia, and rate-controller parameters representing the real flying-wing airframe across idle glide, cruise, high-G turns, and post-stall departure, plus per-scenario craft variation spreads.
- **Unified Path Definition**: Single shared specification of the six standard M1 flight courses (canonical `(0, 0, 0)` origin, fixed NED orientation) and nominal target cruise speed used identically by desktop simulation and onboard M1 flight.
- **Source Trajectory Library**: Topology-independent archive of recorded M1 flights (294 training scenarios and 49 unseen evaluation scenarios) carrying per-tick target position, velocity, attitude, and scenario provenance (run ID, seed, wind, and scenario/arena index).
- **Embedded Virtual Target Set (6-of-294)**: Six clean, calm-wind target trajectories selected from the M1 training library (one per pilot-selectable course slot 0–5), packaged with their exact scenario/arena IDs and source-library provenance for onboard playback in M2 virtual-target flight.
- **Engage Origin Frame**: The shared span-scoped virtual NED frame anchored at the aircraft's raw engage position (fixed world orientation, virtual `(0, 0, 0)` origin, symmetric/asymmetric arena bounds around engage) used identically by both M1 and M2 onboard flights.
- **M2 Virtual-Target Flight Log**: Self-contained versioned binary record capturing engage wind snapshot, active virtual-target scenario/arena ID and source-library provenance, layout signature, and 20 Hz per-tick observations (70 tracker inputs), outputs (3 commands), virtual target position/attitude, and status flags for deterministic post-flight replay without external archive dependencies.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001 (Sim Cruise & Stall Fidelity)**: Simulated steady-flight airspeed matches Article 1's multi-flight measured throttle-to-airspeed envelope (Flights 1, 2, and 4: ~12 m/s idle glide, ~15–16 m/s nominal cruise, ~19–21 m/s level Vmax, with drag variation spanning fresh-streamer to lighter-drag flights) within 10%, pitch/roll closed-loop frequency response stays within ±15% of measured Article 1 bands, and deep-stall tests exhibit zero runaway multi-thousand deg/s flat spins.
- **SC-002 (Unified Pathgen & Envelope Parity)**: Desktop and onboard M1 path generators agree identically across all six standard courses with automated verification passing 100%, and the M1 target speed distribution sits cleanly inside Article 1's achievable maneuvering speed envelope (above idle glide with positive full-throttle catch-up headroom).
- **SC-003 (Improved M1 Sim & Flight Gate)**: The refreshed 800-generation M1 elite achieves ≥ 99% completion across all nominal training and unseen evaluation tiers with bitwise-exact replay, passes the high-gain pitch-oscillation stress check, and in real Article 1 flight maintains calm control (`pitch 2–3 Hz ≤ 25 °/s`, `roll 3–5 Hz ≤ 40 °/s`, `0` timing/MSP faults) while reducing cruise-speed overshoot S-loops and idle throttle chops compared to Flight 4.
- **SC-004 (Big M2 `PERFECT` Gate)**: The refreshed 800-generation M2 elite maintains healthy population dynamics, passes all hard simulation flight-clearance gates (`≥ 98%` completion and `0` hull strikes across both training and 49 unseen target trajectories, `≥ 90%` zero-shot score retention, and passing the high-gain pitch-oscillation stress check without runaway PIO), and receives advisory operator sign-off on pitch/roll spectral smoothness and 3D/HUD visual playback before real-air virtual-target flight.
- **SC-005 (Desktop-vs-Onboard M2 Parity & Bench Gate)**: Onboard M2 virtual-target firmware compiles alongside canonical M1 firmware within controller Flash/RAM budgets, passes automated desktop-vs-onboard synthetic projection parity (`≤ 1e-5` error across all tested attitudes and occlusion/FOV boundaries), and passes powered props-off bench verification with 0 tick overruns, 0 MSP drops, and 100% clean self-contained flight-log decode including active scenario/arena ID and per-tick virtual target pose.
- **SC-006 (First Real-Air Virtual-Target M2 Flight)**: Article 1 completes at least one supervised real-air virtual-target M2 sortie with ≥ 2 engaged pursuit spans, 0 companion overruns/MSP dropouts/failsafes, verified `LOITER → AUTOC` wind-snapshot latch, clean RC9 pilot recovery, and self-contained post-flight chase-vs-virtual-target trajectory reconstruction (including any flagged virtual hull-sphere contacts) directly from the flight log without external archive fetches.

## Assumptions

- **Single flight airframe baseline (Article 1)**: All plant calibration and flight validation in 047 target Article 1 (`MATEKF722MINI` + Xiao BLE Sense, INAV 8.0 v3 MSP, calmed LOITER, `msp_override_channels = 175`). If Article 2 (`HGLRCF722LITE`) becomes ready during 047, the operator will decide at that point whether to fly it and run a multi-article plant centering pass before US4.
- **Ballpark normalization over knob-tuning**: Updating cruise-speed observation normalization (`AIRSPEED` scale) to a ballpark cruise value (~15–16 m/s centered on Article 1's multi-flight envelope) is intended as clean engineering hygiene, not hyperparameter tuning; exact simulator/rabbit numbers are chosen in the ballpark of multi-flight measurements while preserving full-throttle maneuvering headroom.
- **Existing course shapes retained**: Random and deterministic course geometries stay as currently defined; dissimilar craft and unachievable tight random turns are expected and acceptable as long as real-flight speed sits inside the simulated rabbit envelope.
- **Virtual targets from M1 training library**: For 047's first real-air M2 flights, the 6 onboard virtual targets are drawn from the M1 *training* trajectory library (not from actual recorded real-aircraft flights yet). Using real recorded flight trajectories as M2 virtual targets is explicitly deferred to the backlog.
- **`PERFECT` vision only in 047**: Onboard virtual-target M2 flight uses synthetic `PERFECT` vision (geometric projection, 1.26 mm circular 73.5° FOV, 100 m range, 3-primitive airframe self-occlusion). Realistic camera signal degradation layers (L1–L4) remain deferred until live IR beacon camera integration.
- **Existing safety architecture unchanged**: Pilot escape remains the RC9 MSP-override switch, INAV stays on the proven 8.0 v3 MSP firmware, and current failsafe settings (`DROP`) remain unchanged for 047.

## Out of Scope (Explicitly Deferred)

- **Long-run training checkpoint/resume** (`autoc` population + RNG snapshotting) — deferred to backlog.
- **Article 2 calibration, bring-up, and mandatory multi-article centering** — deferred / opportunistic when hardware is ready.
- **Composable `REALISTIC` camera signal layers (L1–L4) & `042` hardware-pushback sweep** — deferred past 047 virtual-target flight.
- **Real-flight recorded target trajectories for M2 virtual flight** — logged to `specs/BACKLOG.md` for future iteration once M1-sim virtual targets are proven in air.
- **Failsafe `DROP` vs `RTH` policy review** — deferred to backlog.
- **INAV 8 → INAV 10 replatform, shadow IMU, prop-on EMI/mount bench tests, S3 archive thinning, micro-segment lexicase, and `MANUAL` vs `ACRO` sim A/B** — remain parked in `specs/BACKLOG.md`.
