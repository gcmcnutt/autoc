# Feature Specification: 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink

**Feature Branch**: `048-fixed-camera-tracking`

**Created**: 2026-12-21

**Status**: Draft

**Input**: User description: "Fixed-camera (tripod, looking primarily skyward) ground-to-air optical beacon acquisition and tracking out to 100 m on real flight hardware flying in and out of the field of view, carrying forward sensible open 042 tasks as structured pre-work, rethinking the base acquisition and tracking filters (dual-code, high-slew, weak-signal, modulation-based candidate narrowing), and adding concrete simulation/injection research using actual flight tracks to model target, ego, and background motion for filter comparison and M2 camera-realism calibration. Moving-camera quad flight against sunlit ground/grass clutter is explicitly deferred to 049."

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Real-Flight-Track Simulation & Filter Evaluation Lab (Priority: P1)

An engineer injects one or two synthetic coded point-source beacons driven by actual recorded aircraft flight trajectories onto real recorded outdoor and bench camera imagery—with controllable range (10–100 m), angular slew rate, dropout/occlusion events, and optional synthetic camera ego-motion and background motion—so competing acquisition and tracking filter architectures can be evaluated head-to-head against exact ground truth before committing to flight hardware trials.

**Why this priority**: Rethinking the base filters directly on live field sorties conflates emitter hardware, optics, weather, and algorithm defects. Replaying real flight kinematics on top of real sensor backgrounds (sky, clouds, foliage, sunlit pan) lets the team compare candidate filters (differential/event-based, phase-synchronized matched filtering, multi-hypothesis track-before-detect, particle/beam filters) in minutes with exact truth, study ego-motion and background-motion resilience ahead of feature 049, and derive calibrated perception-realism envelopes for downstream autopilot training.

**Independent Test**: Can be fully tested offline without live hardware by generating deterministic injected clips from existing recorded flight trajectories and recorded sensor backgrounds, scoring at least two candidate filter configurations against exact injected truth, and confirming repeatable metrics and bit-identical replay.

**Acceptance Scenarios**:

1. **Given** a recorded aircraft flight trajectory and a real recorded sky or cluttered sensor background clip, **When** the engineer generates a synthetic test clip at a specified target range (between 10 m and 100 m) and emitter flux level, **Then** the resulting recording contains coded beacon modulation along the projected trajectory with exact per-frame ground-truth position, angular rate, and visibility metadata.
2. **Given** a suite of injected clips spanning low-to-high angular slew rates, range tiers (15 m to 100 m), field exits/re-entries, and dual-beacon wingtip separations, **When** competing base filter designs are evaluated on the same clips, **Then** the harness produces a comparable quantitative report of detection rate, cold and warm reacquisition time distribution, false-track rate, bearing error, and compute cost per frame.
3. **Given** recorded chase-and-target flight tracks with known chase body rotation rates, **When** ego-motion and background-motion scenarios are generated for filter study, **Then** the simulation lab quantifies how much apparent scene motion and clutter degrade each filter both with and without attitude-rate ego-motion hints, producing reusable design data for feature 049 and calibrated L1–L4 perception parameters for M2 training.

---

### User Story 2 - Rethought Base Acquisition & Tracking Filters (Priority: P1)

The optical receiver acquires and tracks one or two coded beacons simultaneously across high angular slew rates and weak far-field signal levels—nominating candidates by temporal modulation rather than static brightness, exploiting receiver-global timing/phase once synchronized, narrowing cleanly from many broad candidates down to precision sub-pixel bearings, and holding weak-but-located tracks without widening into background noise.

**Why this priority**: Stage 1 (feature 042) proved indoor tracking on a single already-locked beacon, but code inspection exposed structural blockers for real 100 m dual-beacon flight: cold acquisition is disabled once one beacon locks and only searches a single code; candidate nomination ranks by raw brightness (which loses to outdoor glints); velocity search ignores known global timing phase and only follows one existing track; and low signal quality causes the aperture ladder to widen and pull in extra background noise. Fixing these at the base-filter layer is a prerequisite for reliable 100 m field acquisition.

**Independent Test**: Can be fully tested offline on both the US1 real-flight-track injected test suite and existing 042 benchmark recordings, verifying zero regression on historical pendulum/occlusion clips alongside the new dual-code, cold-moving-acquisition, and weak-signal acceptance gates.

**Acceptance Scenarios**:

1. **Given** two coded beacons (port and starboard identities) present simultaneously in the field of view—including when one beacon is already locked and the second enters later—**When** the receiver runs continuously, **Then** acquisition remains active for the unacquired code and both beacons are acquired and tracked simultaneously with zero identity swaps.
2. **Given** a beacon entering the field of view at flight-realistic angular slew against bright static or slowly varying clutter where the beacon is dimmer than background glints, **When** cold or warm acquisition runs, **Then** candidate nomination relies on temporal/differential modulation rather than raw brightness, narrows from broad candidates to a confirmed track, and achieves predictable acquisition time without relying on a brightness top-3 lottery.
3. **Given** a weak but well-localized far-field beacon (near the 100 m SNR floor), **When** signal quality dips while position uncertainty remains tight, **Then** the tracker preserves its narrow spatial aperture and extends coherent integration rather than widening into background noise, while maintaining deterministic replay parity and meeting the real-time 20 Hz delivery deadline.

---

### User Story 3 - Bench Pre-Work: Calibration, Weak-Signal Margin, Mirror & Dual-Code Verification (Priority: P1)

Before deploying to the field, an engineer completes the carried-forward Stage 1 bench pre-work on the verified tabletop hardware rig: calibrating the wide-angle flight lens across its full field of view, validating weak-signal acquisition and tracking down to 100 m-equivalent optical flux using controlled bench attenuation, testing mirror-reflection discrimination against a real reflective surface, measuring false-acquire rate under clutter, verifying simultaneous two-code and near-far tracking once the second flight emitter is available, and enabling host thermal and undervoltage telemetry logging.

**Why this priority**: Field sorties are expensive to set up and hard to debug if lens distortion, weak-SNR failure knees, multipath behavior, dual-code isolation, or thermal throttling are unmeasured beforehand. Completing these carried-forward 042 tasks on the repeatable bench rig turns field testing into confirmation rather than troubleshooting.

**Independent Test**: Each bench verification item (lens calibration, weak-SNR attenuation ladder, deliberate mirror reflection, cluttered false-alarm run, two-code near-far check, thermal/throttle logging, and automated regression runner) can be executed and signed off independently on the bench rig with recorded datasets and pass/fail summaries.

**Acceptance Scenarios**:

1. **Given** a static calibration checkerboard capture covering the full usable field of the 1.26 mm flight lens, **When** lens calibration runs, **Then** the measured radial mapping replaces the uniform-angle approximation so off-axis bearings and angular slew rates are calibrated across the full 147° cone.
2. **Given** the tabletop beacon attenuated stepwise down to 100 m-equivalent flux (with fixed manual exposure and gain), **When** the updated receiver runs across the attenuation ladder, **Then** the measured detection floor, reacquisition time, and tracking residual match the simulation predictions and establish a quantitative bench baseline before outdoor flights.
3. **Given** a deliberate reflective surface producing a real secondary reflection alongside the direct beacon, **When** the receiver tracks the scene, **Then** the multipath rule correctly identifies and flags the secondary reflection without deleting it or losing lock on the primary beacon.
4. **Given** both flight-power emitters (port and starboard codes) operating simultaneously at matched and mismatched (near-far) intensities, **When** tracked on the bench, **Then** both codes hold lock simultaneously with zero identity swaps and documented near-far dynamic-range margin.
5. **Given** a sustained capture and tracking run on the field receiver host, **When** host telemetry logging is active, **Then** processor temperature, storage temperature, and sticky undervoltage/throttling flags are logged alongside the recording and alert loudly on any state change.

---

### User Story 4 - Fixed-Tripod Ground-to-Air Field Campaign out to 100 m (Priority: P1)

An engineer mounts the receiver on a fixed ground tripod aimed primarily skyward at the flying field and flies an instrumented aircraft equipped with flight-power coded beacons repeatedly into, across, and out of the camera's field of view at ranges stepping from close passes out to 100 m, producing a measured acquisition and tracking envelope anchored to independent aircraft flight-log truth and calibrating the autopilot simulator's realistic camera model.

**Why this priority**: This is the primary milestone of feature 048. Keeping the camera stationary on a tripod looking mostly skyward intentionally isolates target motion, long-range SNR, and real in-and-out-of-FOV acquisition from the much harder moving-camera ego-motion and sunlit-grass clutter problem (deferred to feature 049), proving real-aircraft optical tracking out to 100 m on real flight hardware.

**Independent Test**: Can be validated by completing outdoor tripod flight sorties with synchronized raw recordings and aircraft flight logs, scoring acquisition latency, tracking duty, false-track rate, and bearing residuals across range bins up to 100 m, and verifying that the resulting parameters update the M2 realistic camera envelope cleanly.

**Acceptance Scenarios**:

1. **Given** the tripod-mounted receiver recording continuously against a predominantly skyward backdrop while an instrumented flight craft carrying flight-power coded beacon(s) flies repeated passes entering and exiting the field of view at ranges from ~15 m out to 100 m, **When** the receiver runs live and is scored offline against the aircraft's recorded flight trajectory, **Then** acquisition and tracking performance is measured across distance and angular-rate bins with zero unlogged frame drops or thermal-throttling blind spots.
2. **Given** repeated target exits and re-entries across the camera field boundary during flight sorties, **When** the aircraft re-enters the field of view inside the operating range envelope, **Then** the receiver reacquires predictably within the target latency budget without latching onto clouds, sun glints, or horizon clutter.
3. **Given** the completed tripod flight campaign datasets and scored envelope, **When** the measured range, acquisition-time, slew-rate, and backdrop curves are compiled, **Then** an explicit calibration handoff updates the M2 realistic camera parameters (L1–L4) with measured field values rather than penciled estimates.

---

### Edge Cases

- **Field re-entry after long blind periods:** What happens when the aircraft stays outside the camera field of view for 10–60+ seconds and re-enters at an unknown position and slew rate? Timing holdover must either maintain valid global phase or cleanly fall back to cold phase acquisition without wedging.
- **High-angle near passes vs weak 100 m passes in the same sortie:** A single sortie sweeps >50× in range (>2,500× in optical flux) with fixed manual exposure; saturated/blooming near-field blobs and single-pixel sub-noise far-field targets must both decode cleanly without reactive exposure hunting.
- **Horizon intrusion / partial treeline or cloud edges in an upward-tilted frame:** Even on an upward-aimed tripod, the lower rim of the 147° cone can catch trees, horizon glare, or bright cloud edges; static and wind-swaying horizon clutter must not starve skyward acquisition or generate sustained false confirmations.
- **Emitter off-axis roll/bank attenuation:** When the aircraft banks sharply, individual emitter faces move off-axis; intermittent fades must coast cleanly through bounded hold and reacquire immediately when flux returns rather than triggering runaway false tracks.
- **Simultaneous wingtip overlap at long range:** Beyond ~25–30 m, two wingtip beacons collapse within a few pixels (and eventually onto the same sensor pixels); the receiver must tolerate shared-pixel CDMA interference without identity swaps or mutual lock destruction.
- **Host thermal or power brownout during outdoor tripod operation:** Sustained recording in outdoor sunlight can push host or storage temperatures toward throttling limits; sticky throttle/undervolt events must be logged and surfaced immediately so corrupted runs are never mistaken for algorithm failures.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001 (Real-Flight-Track Synthetic Injector — carried from 042 T045):** The system MUST provide a deterministic offline injection tool that composites one or two coded point-source beacons—driven by actual recorded aircraft flight trajectories (from M1/M2 flight logs or simulation dumps) and configurable range, flux, occlusion, and optical projection—onto real recorded camera background clips, outputting both the composite recording and exact per-frame ground truth.
- **FR-002 (Ego-Motion & Background-Motion Simulation Study):** The offline simulation lab MUST support injecting synthetic camera rotation (driven by real recorded chase aircraft attitude-rate histories) and moving-background clutter so competing tracking and acquisition filters can be evaluated under both fixed-camera (048) and moving-camera (049 preview) conditions.
- **FR-003 (Head-to-Head Filter Evaluation Harness):** The offline evaluation harness MUST score competing acquisition and tracking filter architectures on identical injected and recorded benchmark clips, reporting detection probability, cold and warm reacquisition time percentiles (p50/p90/max), false-acquire rate, bearing error residual, and per-frame processing time.
- **FR-004 (Always-On Dual-Code Acquisition):** The receiver MUST continuously allow acquisition of any unacquired beacon identity even while another beacon identity is already confirmed and tracked, supporting simultaneous tracking of both port and starboard coded beacons with zero single-code hardcoding.
- **FR-005 (Modulation-Based Candidate Nomination):** Candidate nomination for both cold acquisition and high-slew recovery MUST rely on temporal/differential modulation (background-cancelled) rather than raw pixel brightness so a beacon dimmer than static glints or bright clouds is still nominated cleanly.
- **FR-006 (Receiver-Global Phase Exploitation — carried from 042 T081/T083):** Once emitter timing and code phase are established, the receiver MUST maintain global clock and phase state across tracks and re-entry searches so hypothesis evaluation during warm reacquisition and multi-candidate search avoids redundant phase sweeps, while falling back cleanly to unsynchronized acquisition if holdover expires.
- **FR-007 (High-Slew Multi-Candidate Narrowing — carried from 042 T050):** The base filter architecture MUST support evaluating broad, many-candidate spatial/velocity/event hypotheses and narrowing surviving hypotheses into precision sub-pixel tracks across flight-realistic angular slew rates, without relying on a single already-locked track to initiate motion search.
- **FR-008 (Weak-Signal Aperture Stability — carried from 042 T084):** The receiver MUST decouple target localization uncertainty from raw correlation quality so a weak-but-localized far-field beacon retains a narrow spatial aperture and extends coherent integration rather than widening into background noise.
- **FR-009 (Fixed/Coarse Exposure Policy):** Measurement and field operation MUST operate with pinned manual gain and pinned (or scene-init coarse) manual exposure—never free-running reactive auto-exposure/auto-gain—relying on digital differential/high-pass background cancellation and noise-floor-referenced thresholds.
- **FR-010 (Deterministic Replay Parity & Real-Time Budget):** All rethought base filters MUST preserve bit-exact replay parity (identical inputs produce identical emitted track records across runs) and meet the 20 Hz real-time delivery deadline (<0.1% deadline misses at ≥5 ms margin) on the flight receiver host.
- **FR-011 (Acquisition Unit Tests & Regression Gate — carried from 042 T052/T068):** The receiver test suite MUST include automated unit tests verifying cold and warm acquisition on injected tracks at known SNR and slew rates, plus a single regression entry point covering unit, equivalence, golden replay parity, and benchmark clip checks (including zero regression on `pend4`).
- **FR-012 (Wide-Angle Lens Calibration — carried from 042 T075):** The 1.26 mm flight lens MUST be calibrated from checkerboard captures across its usable 147° cone, and the measured angular mapping MUST be documented and used for off-axis bearing and angular-rate scoring.
- **FR-013 (Bench Weak-Signal, Multipath, False-Alarm & Two-Code Verification — carried from 042 T054/T055/T057/T058):** Prior to field sorties, the bench rig MUST verify and archive: (a) a weak-SNR attenuation ladder down to 100 m-equivalent flux, (b) deliberate real-mirror reflection flagging (`MULTIPATH_SUSPECT`), (c) cluttered-background false-acquire rate, and (d) simultaneous two-code tracking and near-far isolation once the second flight emitter is available.
- **FR-014 (Host Thermal & Undervoltage Telemetry Sidecar):** The field receiver MUST log processor temperature, storage temperature, and sticky undervoltage/throttling flags at ~1 Hz alongside raw recordings (without altering versioned record/container binary schemas) and emit an audible/visible warning in run telemetry on any throttle state transition.
- **FR-015 (Fixed-Tripod Field Campaign & Flight-Log Ground Truth):** Outdoor tripod field sessions MUST record gap-free raw camera clips alongside time-correlatable aircraft flight logs (GPS/baro/attitude) so range, angular rate, entry/exit intervals, and approximate bearing truth can be computed independently of the receiver.
- **FR-016 (M2 Realistic Camera Calibration Handoff):** The feature MUST publish a quantitative calibration summary translating measured simulation and tripod-field envelopes into recommended L1–L4 parameters (range floor, acquisition/reacquisition latency, angular-rate smear knee/cutoff, and sky vs horizon backdrop penalties) for downstream M2 autopilot training.
- **FR-017 (Versioned Persistence & Fail-Loud Configuration):** Any new or extended recording, truth, or configuration schema MUST comply with explicit format versioning and fail-loud validation (zero silent fallback defaults for configuration parameters).

### Key Entities

- **Injected Test Scenario:** A deterministic offline test package pairing a real recorded sensor background clip, one or more real aircraft flight trajectories (plus optional chase ego-motion), physical flux/range scaling parameters, and exact per-frame ground truth.
- **Candidate Hypothesis / Track:** A receiver state representing either an unconfirmed broad modulation/event candidate (position, velocity/cone, code identity, timing phase, accumulated evidence) or a confirmed precision track emitting 20 Hz bearing, velocity, uncertainty, quality, and multipath/health flags.
- **Receiver Global Clock & Phase State:** Shared temporal synchronization state (measured emitter chip rate, global phase reference, holdover age, synchronized vs unsynchronized regime) used across all acquisition searches and track slots.
- **Bench & Field Envelope Report:** A structured measurement artifact tabulating detection duty, cold/warm reacquisition percentiles, false-track rate, bearing error, and deadline margin across range (15–100 m) and angular-rate bins, paired with host thermal/throttle health logs.
- **M2 Perception Calibration Profile:** The empirical parameter set (SNR range scaling, acquisition/hold timings, angular-rate knee and cutoff, sky/terrain clutter penalties) handed off from real camera measurements to the M2 autopilot simulator.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001 (Real-Flight-Track Filter Lab Operational):** The offline injection lab deterministically replays real recorded flight trajectories onto real outdoor camera backgrounds across 15–100 m range and 0–100 °/s slew, enabling apples-to-apples comparison of at least two candidate base filter designs with exact truth and repeatable scores.
- **SC-002 (Zero Regression on Stage 1 Baseline):** The rethought base filter architecture matches or exceeds the Stage 1 `pend4` benchmark (`≥4,277` on-beacon fixes, `0.0%` false-fix share, `100%` decode at `≥8 °/s`, `100%` pole-occlusion relock within 400 ms) while passing 100% of automated unit, equivalence, and bit-exact replay parity tests.
- **SC-003 (Dual-Code Simultaneous Tracking):** On both injected dual-beacon scenarios and two-emitter bench tests (once Code A hardware is available), the receiver acquires and tracks both codes simultaneously with `0` identity swaps, including when the second beacon enters the field while the first is already locked.
- **SC-004 (Real-Time Delivery & Thermal Integrity):** Live field receiver operation sustains `0` unlogged frame drops, `<0.1%` 20 Hz delivery deadline misses (at ≥5 ms margin), and `100%` thermal/throttle sidecar logging coverage across full outdoor sorties.
- **SC-005 (Bench Pre-Work Closed):** Wide-angle lens calibration, weak-SNR attenuation ladder, real-mirror multipath flagging, and cluttered false-acquire rate measurements are all executed, archived, and passing before the outdoor flight campaign begins.
- **SC-006 (Fixed-Tripod 100 m Field Acquisition & Tracking):** Across outdoor fixed-tripod sorties tracking real flight hardware against a predominantly skyward backdrop, the receiver demonstrates measured, predictable cold/warm acquisition upon FOV re-entry (`p50 ≤ 0.5 s` inside nominal range) and continuous usable tracking out to **100 m** (or, if physical flux caps range short of 100 m, quantifies the exact range ceiling and required emitter/optic scaling with zero unexplained loss).
- **SC-007 (Low False-Track Rate Outdoors):** False confirmed tracks on sky, clouds, and horizon intrusion stay below `1%` of emitted ticks during fixed-tripod outdoor sorties.
- **SC-008 (M2 Realism Calibration Handoff Delivered):** Measured simulation and fixed-tripod field envelopes are distilled into concrete, documented L1–L4 parameter updates ready for M2 `REALISTIC` training validation.

## Assumptions

- **Platform baseline:** The receiver host is the verified Raspberry Pi 5 + InnoMaker OV9281 (patched kernel driver, `640×400` @ ~288 fps or `320×200` @ up to ~588 fps), 1.26 mm wide-angle fisheye lens + 850 nm narrowband filter, and NVMe storage as established at `042` closeout.
- **Emitter hardware:** Flight-power 300 mA class emitters (Code A and Code B) running the single-rate 120 Hz nominal Gold-31 waveform will be mounted on the test aircraft for the outdoor tripod sorties; bench pre-work starts immediately with the existing Code B bench pod and incorporates Code A as soon as the second emitter lands.
- **Sky-first field scope (`048` vs `049` boundary):** Live field testing in `048` is explicitly scoped to a **stationary tripod-mounted camera looking predominantly skyward** (where sky reads ~0 ADU through the 850 nm filter). Mounting the camera on a moving quad, live IMU/AHRS ego-motion derotation in flight, and tracking a ground beacon against sunlit grass/foliage clutter are explicitly scoped to **feature `049`** (though US1's offline simulation lab intentionally studies ego-motion and background-motion filters now to inform both `048` and `049`).
- **Ground truth accuracy in the field:** Standard aircraft GPS (~1–3 m) provides honest range, FOV-entry timing, and angular-rate truth for outdoor sorties out to 100 m, while sub-degree absolute bearing accuracy (`≤0.3°`) remains validated on bench calibration/fiducial rigs rather than requiring RTK kit in `048`.
- **Bench safety & runbook:** All tabletop hardware experiments follow the `.agents/skills/beacon-bench/SKILL.md` safety guardrails (read PSU before touch, `4.5 V / 1.3 A` limits, `ports.py` resolution, `38400` UART echo, `pymcuprog` UPDI un-latch).
- **Explicit deferrals kept out of `048`:** Reactive per-frame exposure/gain AGC (proven harmful against sunlit backgrounds), model-railway constant-speed fixtures, WSL2 cross-compilation polish, multi-camera stereo, ToF ranging, custom carrier PCBs, and alternative 480 fps sensors remain deferred in `specs/BACKLOG.md`.
