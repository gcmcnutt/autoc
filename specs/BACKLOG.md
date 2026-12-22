# AutoC Backlog

**Last Updated**: 2026-12-22

> ✅ **047 CLOSED 2026-12-22** — [outcome](047-sim-plant-m2-flight/outcome.md). **All 6 success criteria (`SC-001`–`SC-006`) MET — including the first real-air autonomous M2 pursuit flight.** Calibrated `hb1_streamer.xml` to multi-flight cruise (`12.2 / 15.5 / 20.3 m/s`, `CraftDragSigma = 0.15`), added singularity-free LaRCSim `Cn_r2` quadratic post-stall yaw damping, cut over to Layout v7 (`kCruiseSpeed_mps = 15.5`), unified desktop/Xiao pathgen (`pathgen_core.h`) at `14.0 m/s`, upgraded Flight Log v9 (49-in M1 + 70-in M2 self-contained), validated **`047-m1-v2 g800`** (`8ffcab9cf9ec46b0`, pinned `retain=keep`) in Flight 5 (`2026-12-20`: `3/3` `PATH COMPLETE`, `p23 = 14.1 °/s`, `r35 = 14.8 °/s` [−52%], `5.6×` fewer idle chops), validated **`047-m2-perfect g800`** (`3564e05c53a87d71`, pinned `retain=keep`: `-27,464.55`, `293/294`, `0` hull strikes, `146/147` = 99.3% unseen 7×7), built unified `nn2cpp --mode m2` + `xiaoblesense_m2_sim` (`40.6%` RAM / `52.2%` Flash, `0.76 ms` DWT forward / `1.4 ms` total onboard eval), upgraded bench rig (`MAMBAF722_2022A e681e629`), and flew **Flight 6 (`2026-12-22`, `320@5G9`, 3/3 M2 spans / `1,127` ticks, `0` faults/hull contacts, `83.4–93.7%` vis, `10.1–16.7 m` med range, `p23 = 11.2–15.9 °/s` on turning targets, self-contained v9 `renderer -x` replay)**. **Post-047 airframe/sim backlog:** Article 2 airframe completion/maiden & multi-article centering (ESC curve / Z-plane), `REALISTIC` L1–L4 M2 & beacon-camera hardware bridge, `CrashHullProbability = 1.0` for real 2-craft pursuit, v10 camera/beacon log metadata, flight-recorded virtual targets, and GB10 GPU-batched simulation.

> ✅ **042 CLOSED 2026-12-21** — [outcome](042-camera-receiver/outcome.md). Stage 1 camera receiver complete & dusted off onto `047` + Pi 5 (`6.18.65`, rebuilt patched `ov9282.ko`, `libcamera 0.8.0` C++20, `tailscale 1.106.6`, 70/70 dev CTest + 10/10 Pi CTest, `pend4` 4,277 on-beacon / `0` false / 100% ≥8 °/s decode / 100% relock, Field Session 1 outdoor ladder 25–71 ft, bench low-volt UVLO + UPDI verified, legacy `beacon_track.py` retired, `.agents/skills/beacon-bench/SKILL.md` added). **Active camera routing:** **`048-fixed-camera-tracking`** = fixed tripod camera (looking up, real flight hardware, 100 m tracking + real-flight-track simulation/injection filter lab & M2 L1–L4 calibration); **`049`** = moving quad camera (IMU/AHRS ego-motion derotation + sunlit ground/grass IR clutter).

> ✅ **046 CLOSED 2026-12-16** — [outcome](046-m2-tracking/outcome.md). Solved Article 1 pitch-PIO across ACRO, LOITER, and AUTOC (`flight-20261216`, `046-m1-v2 g800`, `be9506893b7775cc` pinned `retain=keep`: AUTOC `p23 = 16.5 °/s` [−5.8× vs 12-12, matching sim `16.9 °/s`], `pitch cap = 0.0%`, `r35 = 28.2 °/s`, calmed LOITER `14.1 °/s`, `LOITER→AUTOC` wind latch `339°/344° @ 8.8–9.0 kt` vs observed `340° @ 5g9 kt`), cut over to Layout v6 (`49` M1 / `70` M2 / `3` outputs, `1.26 mm` circular `73.5°` optic, `log(span)`), solved M2 population collapse via 4 generic selection/mutation levers (`1fda02e5`), validated `autoc-046-t6b-m2-perfect g419` (pinned `retain=keep` in `autoc-m2`: `-24,784`, `293/294`, `0` hull strikes, `ctrlEffort = 35.1k`, `rngMed = 11.3 m`, `worstBlind = 5.2 s`, and **`48/49` clean / `99.3%` zero-shot retention** on 7×7 unseen random targets), and simplified the PNG suite to 6 M1 / 8 M2 views (`b4a1fd7b`). **Routing: `047`** — real-cruise `hb1_streamer.xml` + M1 rabbit alignment, Article 2 cal/flight & multi-article centering, sim physics/performance polish, fresh M1→M2 bake, and real-air virtual-target M2 flight (`xiaoblesense_m2_sim`).

> ✅ **045 CLOSED 2026-12-06** — [outcome](045-m2-tracking/outcome.md). Platform cleanup, M1 sim-to-real parity, safety hardening, hardware calibration, and fresh 800-gen M1 baseline (`045-t3 g800`, `f9e3217988972c2e`, `0/294` crashes, pinned **`retain=keep`** in `autoc-m1`) all verified in flight on Article 1 (`2026-12-06`: `4` spans / `2,119` ticks, `0` failsafes/drops/overruns/nav-jumps; `GPS_ONLY` halved vertical error `7.58 → 3.77 m`; `AIR_4G` eliminated high-G GPS clamping; external mag `+0.66°` bias / `0` motor EMI; v7 airborne latency **`26.6 ms`**, true `σ ≈ 0.6–2.0 ms`; `roll35 = 34.2 °/s` **SC-001 PASS**, `dist = 9.5 m` / `8.05 m` goal **SC-003 PASS**, `13.1%` streak). `pitch 2–3 Hz` (`79.0 °/s`, SC-002 low) & load (`2.21 g`, SC-005) traced cleanly to Article 1's stiffer fresh-band `3.22 Hz` airframe + untuned INAV `fw_ff_pitch = 70` (`1.8–2.4×` pilot ACRO overshoot); 294-scenario sim A/B confirms `fw_ff_pitch = 50` cuts `p23 −32%` / `p35 −54%` with `0/294` crashes. **Routing: [`046-m2-tracking`](046-m2-tracking/README.md)** — Article 1 tuned-INAV & trim re-fly + Article 2 cal/initial flight + subtle `hb1_streamer.xml` stiffness tweak + M2 vision-limited training on the pinned `045-t3` M1 source.

> *(Prior rescope, 2026-11-30: 045 rescoped to M1 platform cleanup, sim-real parity, safety & fresh M1 baseline; M2 split → [`046-m2-tracking`](046-m2-tracking/README.md).)*

> ✅ **044 CLOSED 2026-11-08** — [outcome](044-m1-craft-history/outcome.md), **partly met**. The roll-plant correction worked in the air
> (3–5 Hz roll −60 %, tracking 12.2 → 9.1 m) but pitch moved into 2–3 Hz (+35 %) and **SC-002 missed**; the flight's airframe fit
> changed vs 10-18 with nothing configured differently (wing bands suspected), so the miss is not yet attributed. **Routing (operator
> 2026-11-08): 045 M2** — gates worked from the M2 side; SC-002 carried below.

> ✅ **043 CLOSED 2026-10-18** — [outcome](043-acro-dual-loop/outcome.md). The ACRO dual loop flies and tracks ~3× better than
> t3; the 2 Hz pitch cycle was the sim's missing resonance (`I_yy` 7× too small) — measured, made honest, and **halved in the air** on the
> t6 exit flight, which also confirmed the inertia within ~10 % and exposed a roll mode ~4.5× too slow in the sim. **Routing (operator
> 2026-10-18): 044 = one more M1** — [craft-sensor history + roll plant](044-m1-craft-history/README.md); **M2 renumbered to
> [045](045-m2-tracking/README.md)**. Order: **044 → 045**.

> ✅ **041 CLOSED 2026-08-23** — [outcome](041-m2-depth/outcome.md). Best M1 ever (−81,413, +47% on the
> all-time record), flown, with load and throttle saturation DOWN alongside. Cause was **input scaling**
> (P2-8), not the objective or the ramp — both of which were tried first and refuted. Baseline of record:
> [baseline.md](041-m2-depth/baseline.md). The 2–5 Hz oscillation is architectural and carries to **043**.

> **Routing (2026-08-17)**: **041 rescoped** to *"a fresh full M1 toolchain, flown"* — better M1 with
> energy observation + objective, unified datum, proven by a real flight. M2 moved to
> **[044](045-m2-tracking/README.md)**; camera/physics follow-ups to **042** (child of 031).
>
> ⭐ **REVISED 2026-08-23 after the 041-t7 flight**: a new **[043 ACRO dual-loop](043-acro-dual-loop/README.md)**
> inserts BEFORE M2. The flight oscillates at 2-5 Hz, and the phase budget says an 81.6 ms loop delay at
> 20 Hz cannot damp it — the 20 Hz ZOH and the actuator are 67% of it, the gyro filter only 8%. M2 would
> inherit whatever control architecture M1 lands on, so the loop gets fixed first.
> Order: **041 → 043 → 042 → 044** (042 and 043 are independent and can overlap). ⚠️ M2 was never blocked by M2 work — it was blocked by M1: the source was not good
> enough, the objective could not observe energy, and the datum chain was unverified.
>
> *(Prior routing, 2026-08-06, 040 wrap)*: 040 closed — see [040 outcome](040-camera-redo/outcome.md).
> Verdict: *a better camera model, much closer to real, and training results more or less the same —
> that is the going concern.* Perception fidelity is **not** what caps M2. Next feature is **041**
> ([seed](041-m2-depth/README.md)), scoped by the operator to three threads: **redo M1**, **control
> aggressiveness on both the M1 and M2 side**, and **a predictor that actually works**. The
> "Make the predictor earn its keep" entry below is 041's E1–E4 and is already measured — start there.
>
> *(Prior routing, 2026-07-10, 038 wrap: 039 xiao, then M2-depth items → 040.)*

---

## 047 / post-046 backlog (updated 2026-12-16)

> **Scheduling (operator 2026-12-15 / 2026-12-16):** Queued for **`047`** after `046` wraps its M2 virtual bake series (`autoc-046-t6b-m2-perfect` + optional `REALISTIC` bake). All `046` M1 flight gates passed on Article 1 Flight 4 (`flight-results/flight-20261216/`: `p23 = 16.5 °/s` vs sim `16.9 °/s`, calmed LOITER `14.1 °/s`, wind latch `339°/344° @ 8.8–9.0 kt` vs `340° @ 5g9 kt`).

### [046 M1 airspeed + Flight 4, updated 2026-12-16 · M1 physics / pathgen · `047`] Airspeed-Feasible M1 Rabbit & Real Cruise-Speed Alignment (`hb1_streamer.xml` + `autoc.ini`)

**Evidence (`046-m1-airspeed` sim study 2026-12-09 + Article 1 Flight 4 `flight-20261216`):**
- **Wind-envelope feasibility (`autoc.ini`):** Driving the M1 rabbit in absolute groundspeed (`RabbitSpeedNominal = 12.0`, `Sigma = 2.0`, `Min = 9.0`, `Max = 18.0 m/s`) against `0–8 m/s` Baylands wind breaks both ends of HB1's envelope — downwind `9–12 m/s` groundspeed demands `1–7 m/s` airspeed (below `~8–9 m/s` stall), while upwind `14–18 m/s` demands `19–26 m/s` airspeed (above HB1 `Vmax`).
- **Real cruise-speed mismatch (Flight 4, 2026-12-16):** Measured directly from `blackbox_log_2026-12-16.01.csv` (ACRO + LOITER), real Article 1's `motor[0] → vAir` curve is `1060 (6% idle glide) → 12.2 m/s`, `1272 (27%) → 15.9 m/s`, `1498–1550 (50–55% LOITER) → 18.5–18.6 m/s`, and `1902 (90% AUTOC med) → 17.2–18.3 m/s` in 2.5–3.8 g turns — whereas `hb1_streamer.xml` (`CD_prof = 0.15, F = 7.5`) cruises ~12.4 m/s at 65% throttle, and both `autoc.ini` (`RabbitSpeedNominal = 12.0`) and `xiao/src/msplink.cpp` (`XIAO_RABBIT_SPEED_MPS = 12.0f`) drive a `12.0 m/s` rabbit (`+46%` real airspeed surplus!). As a result, `046-m1-v2 g800` repeatedly closes to `0.3–4 m`, chops throttle (`< -0.5` on `10–19%` of ticks), still glides past at `12–17.5 m/s`, swings an S-turn (`patrol 38–40%`), and re-intercepts (`intercept 53–58%`, `track 3–8.5%`).
- **Why M2 is unaffected:** In M2, chase pursues a target aircraft flying in the **same wind mass** with the same airframe speed envelope (`v_gnd = v_air + w`).

**Planned `047` M1 sim & rabbit updates:**
1. **Align `hb1_streamer.xml` cruise thrust/drag & M1 rabbit speed with real flight (~16–18 m/s):**
   - Calibrate sim cruise speed (`hb1_streamer.xml` prop/thrust/drag) against Article 1 + Article 2 flight logs (including streamer vs partial/no-streamer configurations).
   - Tune M1 `RabbitSpeedNominal` upward toward real cruise and narrow `RabbitSpeedSigma` / min–max bounds (keeping path origin at `(0, 0, 0)`, M1 as a realistic priming engine for M2) so the rabbit stays flyable across wind without forcing stall spirals or chronic `+46%` overshoots.
   - Keep sensor separation clean: **`AIRSPEED`** remains airmass-referenced (`|v_gnd - w_snap| / kCruiseSpeed`), while **`DIST_TO_BOUNDARY`**, **`BOUNDARY_CLOSURE_RATE`**, and **`INWARD_BODY_X/Y/Z`** remain strictly Earth/arena-referenced.
2. **Article 2 (`HGLRCF722LITE`) calibration, initial flight & multi-article craft centering:**
   - Complete `T018` on Article 2, extract its pitch/roll Bode + cruise speed, and center `hb1_streamer.xml` and craft variation sigmas across both airframes.
3. **LaRCSim post-stall quadratic yaw damping (`Cn_r · r|r|`):**
   - Fix the OOD deep-stall flat-spin artifact (`3,700–3,970 °/s`, >10 rev/s) caused by linear `Cn_r = -0.04` with no quadratic drag term, so sim stall entry and recovery behave physically.
4. **Training infrastructure & ES polish:**
   - **Long-run checkpoint / resume (`autoc`):** Periodically persist population + RNG + generation state so a host power loss (like `046-t6` at gen 119) resumes cleanly instead of restarting from gen 1.
   - **Relative `NNSigmaFloor`:** Consider coupling the sigma floor to `w_rms` (matching the `σ / w_rms` metric in `evolution_progress.png`) if multi-scale mutation is extended across runs with different weight norms.

### [047 Gen-248 check-in, filed 2026-12-17 · sim throughput · deferred past 047] Native Batched GPU Simulation on Host Blackwell (GB10)
- **Status:** Further CPU micro-optimizations deferred past `047` (beyond `047`'s bit-exact `Uexp_CD ∈ {0, ±0.5}` `sqrt()` fast-path in `fdm_larcsim.cpp`).
- **Baseline (`autoc-047-m1` Gen 247):** `212.5 s/gen` (`~47 h` per 800-gen bake), with **`98%` of wall-clock (`208.2 s`)** spent inside the 20 CPU CRRCSim workers (`663M` ticks/gen at `6.28 µs/tick`; `reevalSec = 1.04 s`, `uploadWaitSec = 0.00 s`).
- **Direction:** The host has a mostly idle Blackwell GPU (GB10). Rather than chasing small single-digit CPU gains, the real order-of-magnitude speedup (10–100×) is a native GPU-parallel batched evaluator (running `N` sims in parallel — LaRCSim FDM + wind/turbulence + ACRO rate loop + NN forward pass + M2 analytic projection in CUDA), building on earlier scale-up research in [`specs/archive/ZZZ-SCALEUP.md`](archive/ZZZ-SCALEUP.md) and the `GPU-Native Evaluation` entry below (validating exact/tight FDM parity against CRRCSim reference replays).

### [047 M2 g800 eval, filed 2026-12-21 · M2 real 2-craft safety · post-047] Deterministic `CrashHullProbability = 1.0` for Real 2-Aircraft M2 Training
- **Evidence (`autoc-047-m2-perfect g800` 10-tier eval, 2026-12-21):** With `CrashHullProbability = 0.10` per tick inside `1.0 m`, the Gen 800 elite had `13` brief `< 1.0 m` brushes on the fixed training seed (`1797719292`) and dodged the seeded Bernoulli coin flip (`hullStrike = 0`), while fresh evaluation seeds triggered `< 1.0 m` hull contact on `~2.0–3.4%` of scenarios (`3/147` novel 7×7, `9–10/294` novel-seed 294).
- **Why deferred:** Zero safety impact for `047` virtual-target flight (`xiaoblesense_m2_sim` logs `kStatusVirtualHullContact` non-terminating without physical risk). Revisit before physical 2-aircraft live pursuit (`048+`): set `CrashHullProbability = 1.0` (deterministic penalty on any `< 1.0 m` breach, or soften the per-breach multiplier alongside `p = 1.0`) so evolution cannot win a fixed-seed lottery on close passes.

### [047 Flight 5, filed 2026-12-21 · sim plant & M1 tracking · post-047 (wait on Article 2)] ESC Mid-Throttle Nonlinearity & Z-Plane / Tightness Review
- **Evidence (Article 1 Flight 5, `flight-results/flight-20261220/`, `m1-flight-report.md`):**
  - Idle drag (`D/m @ 15.5 m/s = 3.25 m/s²`) and full-throttle Vmax (`21.1 m/s` vs sim `20.3 m/s`) match `047`'s `hb1_streamer.xml` closely, while `55%` PWM LOITER cruises at `18.5–19.0 m/s` (vs sim `15.5 m/s`) due to BLHeli/ESC mid-throttle nonlinearity (`55%` PWM ≈ `75–80%` thrust).
  - Both `047-m1-v2` sim (`dz = +1.71 m` med / `+3.03 m` mean below rabbit) and Flight 5 (`+2.25 m` med) fly `~2 m` below the rabbit under symmetric `S2B` radial scoring (favoring positive-G pull-up over negative-G pushover).
- **Decision (operator 2026-12-20):** Hold all sim-trim / ESC-curve / Z-weighting tweaks until **Article 2** flies so the plant centers cleanly across both airframes.

### [047 M2 flight replay, filed 2026-12-22 · flight log v10 / self-containment · post-047] Embed Camera, Beacon Mount & Airframe Obstruction Metadata in Flight Log `FileHeader`
- **Context:** In `047`, v9 M2 `.bin` logs carry per-tick chase/target poses and exact NN-seen beacon bearings/CEP (`BEACON_L/R_{X,Y,CEP}_NOW`), while camera intrinsics/mount (`pixels_h`, `pixels_v`, `deg_per_px`, `max_half_angle_deg`, `mount_offset_body`, `mount_orientation_body`), `AirframeObstruction` geometry, and target `BeaconConfig` mounts (`BeaconLeft/RightMount*`) live only in `autoc-tracker.ini` (and `renderer.cc` still uses compiled-in `kBeaconMountY = 0.386 m` for 3D wingtip spheres and FPV range rings rather than `.ini`). As an interim Constitution VII safeguard, `renderer -x` currently **fails loud** on M2 logs unless `-i <tracker.ini>` (`Mode = tracker`) is passed explicitly.
- **Follow-on (next log format bump, v10 + hardware beacon study):** Append the baked `CameraConfig` (including physical mount offset & alignment), `BeaconConfig` (left/right mounts — needs a real-hardware study once physical target beacons/enclosures are finalized), `AirframeObstruction`, and signal-mode enum (matching `generatedNNProgramTickRuleConfig()` in `nn2cpp.cc`) to `flightlog::FileHeader` (alongside the existing `cone_*` constants) — and switch `renderer.cc` off the compiled-in `kBeaconMountY` constant (and consider mirroring in `.dmp` `RecordedRunConfig`) — so M2 `-x` playback, FPV HUD, and `'d'` 3D FOV dome + occlusion hatch become 100% self-contained with zero `.ini` drift hazard.

### [047 kickoff, filed 2026-12-16 · M2 virtual flight · post-047] Replay Actual Recorded Real-Flight Trajectories as Onboard M2 Virtual Targets
- **Context:** In `047`, `xiaoblesense_m2_sim`'s 6 embedded virtual-target trajectories are selected from the 294-scenario M1 **training** library (`.srctraj.zst`), not from actual recorded real-aircraft flights yet.
- **Candidate follow-on:** Add an ingest path that converts real recorded flight trajectories (Xiao v8 flight log / INAV blackbox NED position + quaternion attitude) into the same embedded virtual-target table format, letting M2 fly in real air against genuine human-flown or M1-flown real-aircraft sorties (with real wind, gusts, and dissimilar maneuvers).

### [046 Phase 5B wrap-up, updated 2026-12-16 · `047` feature · flight / M2 bridge] Feature `047`: M2 Virtual-Target Flight, Failsafe Review & Docs Sync
- **M2 virtual-target flight on real craft (Article 1 / Article 2):** Active in `047` — run the trained M2 policy on Xiao (`xiaoblesense_m2_sim`) against 6 selected M1-training virtual targets projected through the exact simulated `PERFECT` camera model, using the identical engage-origin anchoring strategy as M1.
- **Wind-estimator & failsafe follow-up:** `LOITER → AUTOC=Y` wind-snapshot latch (`v8` log + INAV `wind[0..1]`) is flight-verified on 2026-12-16 (`339°/344° @ 8.8–9.0 kt`). Deferred past `047`: optional diagnostic pitot cross-check, revisiting `failsafe_procedure = DROP` vs `RTH` + `failsafe_min_distance`, long-run checkpoint/resume (`autoc`), and composable `REALISTIC` L1–L4 camera signal layers.
- **Housekeeping — `docs/COORDINATE_CONVENTIONS.md` sync:** Active in `047` — update §input/plant/camera/control tables from v4 to current `047` state.

---

## 045 deferrals (filed 2026-11-12, updated 2026-12-06 at 045 close)

### [045 close, filed 2026-12-06 · wrap-up routing] Remaining Non-Blocking 045 Tasks Deferred Here
Active follow-ups (**Article 1 Flight 2 `fw_ff_pitch: 70 → 50` + mechanical pitch-reflex trim**, **Article 2 `T050`/`T067` cal & initial flight**, **2-line `hb1_streamer.xml` pitch stiffness/FF tweak**, and **`nav_heading_check.py` 59 Hz threshold**) moved directly to [`046-m2-tracking/README.md`](046-m2-tracking/README.md). Remaining non-blocking `045` tasks deferred here:
- **US6 Shadow IMU (`T069`–`T079`):** **DEFERRED** on 2026-12-06 flight evidence — INAV with `GPS_ONLY` + `AIR_4G` + 2-GNSS + external mag delivered `0` freezes, `0` nav jumps, and `3.77 m` vertical std across all 4 spans. Revive only if future flights expose nav estimator drops.
- **US1 S3 admin egress verification (`T009`/`T013` access-log check, `T113` month-end `< 100 GB`):** Local cache zero-egress is verified; run `s3_egress_check.py` and month-end billing check from a host with the AWS admin profile.
- **Safety / calibration doc & bench polish (`T045`, `T046`, `T058`, `T095`, `T099`, `T114`, `T115`, `T116`):** `F-01`, `L2`, `L3`, `L4`, `L6`, `L8` all flew cleanly on 2026-12-06; formal FR-007/FR-007b tables (`T045`/`T046`), `fault-timelines.md` after-columns (`T058`/`T099`), `quickstart.md`/`research.md` cross-links (`T115`/`T116`), and `T114` fork/failsafe items (estimator reset smoothing, `imu.c:687,694` inertia fallback, `H5` MSP flood once hard power cycle exists, `B-2b`/`B-2c`/`R-5`/`DROP→RTH`, soft-iron cal, GPS mast EMI) stay deferred here.
- **2-GNSS satellite margin watch:** With `gps_ublox_use_glonass = OFF`, 2026-12-06 held `9.94 Hz` cleanly (`navEPH ≤ 3.83 m`) on `7–8` sats (`89%` at `8` sats) with one benign `0.65 s` dip to `5` sats in Span 2 (`LOW_SATS`). Monitor on future high-G flights in case banking ever pushes `< 5` sats.
- **T112e update to Layout v5 pruning below (2026-12-06):** Zero-bake ablation on `045-t3 g800` ([`t3-m1-eval.md`](045-m2-tracking/t3-m1-eval.md) §4) reversed the 1-tick Jacobian on `craft_hist_8` (`−38.6%` fitness when zeroed under `25 ± 6 ms` latency) and `TARGET_TM5/TM4` (`−16.6%`) — **keep both** unless a 200-gen retrain A/B clears; cut `SPECIFIC_ENERGY` (`+2.0%` better!) and `SCORE_GRAD_X/Y/Z` (with fresh training in `046`).

### [045 US4/US5/US9 bench closeout, filed 2026-12-05 · hardware bench · deferred by operator] Remaining Article 1 Prop-On / Foil-Block / Optional Safety Bench Items
Operator 2026-12-05: Article 1 indoor (`I1–I6`, [`bench-results-20261205.md`](045-m2-tracking/bench-results-20261205.md)) and outdoor (`O0–O3`, [`bench-results-20261205-out.md`](045-m2-tracking/bench-results-20261205-out.md)) calibrations are well inside the simulator's trained variation envelopes (accel temp-coeff `~0.9 mg/°C` vs `50 mg` sim sigma; gyro scale `1.0–2.1%` vs `5%` sim sigma; outdoor 3D compass cal `0.9%` hard-iron / `4.2°` 8-bearing RMSE; `GPS + Galileo` 2-GNSS `19 sats` / `EPH 1.25 m` / `EPV 2.07 m`; `T054b` zero GPS gaps outdoors). Remaining non-blocking bench items deferred here:
- **`T054` (E5 / SC-005):** Outdoor foil/metal-cup GPS satellite-block test while autoc engaged (offline detector `nav_span_scan.py --blackbox` already unit-tested against real 11-08 span-1 freeze/reset via `test_nav_flags.py`).
- **`T040` (D1):** Restrained prop-on `blackbox_rate_denom = 1` (2 kHz) mount resonance survey (`mount_survey.py` / `T046`).
- **`T041` (D2 loaded) & `T042` (D3 baro prop-wash / D4 motor-on GPS):** Restrained prop-on 15–25 A compass heading drift, baro prop-wash step, and motor-on GPS C/N0 (no-prop ESC EMI + servo-sweep EMI + indoor 10-min baro drift + open-sky Xiao-ON `41 dB-Hz` already PASS; Xiao is hardwired to FC rail so Xiao-OFF is N/A).
- **`T110` optional checks:** `MAMBAF722_2022A` bench FC mirror check, **L6** forced `STALL` hook (`-DBENCH_STALL_HOOK` build), and **L8 (`T096`)** 3.3 V USB-TTL stray-byte injection on FC UART4 RX (USB VCP `#` CLI already verified alongside L8, and L2/L3/L4/F-01/C1/`rc_expo=65` all hardware-verified on Article 1).
- **`T043 E2` 2-GNSS 10 Hz blackbox confirmation:** Confirm zero dropped 100 ms GPS epochs with `gps_ublox_use_glonass = OFF` automatically from the first acceptance flight blackbox `*.gps.csv`.

### [045 US10 / simplification audit, filed 2026-12-04 · NN / 046 layout v5] Controller Input Pruning → Layout v5 (bundled into `046`)

**Evidence (`045-t3 g341` analytical Jacobian):** Verified over **34,121 contiguous ticks** (60 full scenarios, 10/path; `max|u_pred - u_csv| = 0.00024`), **15 of 53 M1 inputs (480 weights)** contribute **`< 3.5%` combined `‖Δu‖²`** (while `W1` fan-in accounts for `1,696 / 2,563` weights = `66.2%` of ES search dimensionality):
- **`SCORE_GRAD_X/Y/Z`** (−3 inputs, `1.50%` `‖Δu‖²`, −96 w) — **highest code-coupling win:** deletes `fitness_computer.cc`, `ConeConstants`, and `EnvelopeState` (~55 LOC) from Xiao `msplink.cpp` + `nn2cpp` + flight log, and eliminates a known `046` M2 Phase 2 oracle hazard (real beacons have no true score gradient).
- **`044` craft history (`p/q/r/az` @ −50/−100 ms)** (−8 inputs, `1.80%` `‖Δu‖²`, −256 w) — removes `CraftSample` ring (already showed 0 smoothness gain in `044` SC-006).
- **`ACCEL_X/Y/Z` (`0.13%`) + `SPECIFIC_ENERGY` (`0.01%`)** (−4 inputs, −128 w) — confirm `ACCEL_Z` via `--zero-input` G-load check before cutting.
- **Oldest target lags (`−800 ms` `2.69%`, `−400 ms` `3.77%`)** — ablate on `p3`/`p5` and `046` M2 blind-gap reacquisition before cutting.

**Keep / never prune:**
- **Keep `16r` recurrent layer:** `Whh eff_rank` is flat at `10.8–11.4 / 16` (`r90 = 8`) across eras and `ρ(Whh)` dropped cleanly `3.88 → 1.35` under Phase 0d `NNWeightDecay`; `030` T-102 already proved `32r` worse.
- **NEVER prune:** `DIST_TO_BOUNDARY`, `BOUNDARY_CLOSURE_RATE`, `INWARD_BODY_X/Y/Z` (`17.83%` `‖Δu‖²`, `#3` ablation rare-event wall trigger), `035` `energy_score` (steady-throttle magnitude axis; `control_effort` charges slew `Δu_th²` only), `037` 20 Hz + servo v2, `041` P2-8 input scaling, or honest physics (`I_yy`, `Cl_p`, `smix ±100`, 25 Hz PT1, `25±6 ms` latency).

**Gate:** Do NOT interrupt `045-t3`; gate `046` Layout v5 pruning on the zero-bake `--zero-input` ablation (`T112e`) run on the pinned `045-t3` flight candidate (`53 → 38..40` M1 inputs / `74 → ~61` M2 inputs).

### [045 US10 / simplification audit, filed 2026-12-04 · control architecture · post-045 A/B] Phase 0d `MANUAL` vs `ACRO + rc_expo=65` Sim A/B

**Hypothesis:** Under `045-t2`'s bang-bang objective, INAV's 2 kHz ACRO P/D was suppressed (`aP < 0.05` on `95.6%` of ticks); under Phase 0d (`045-t3 g341`), ACRO P/D is genuinely active (`aP_pitch` active on `53.9%`, `aP_roll` med `0.751` / active `86.7%`). Run **one cheap 200-gen sim A/B** post-`045` under full `045` gusts, CG (`±7% MAC`), trim (`±1.15°`), and `25±6 ms` latency to test whether Phase 0d's calm objective removes the need for INAV's 2 kHz ACRO inner loop.

**Phase-margin caveat & decision rule:** Article 1's 20 Hz outer loop carries `~86–95 ms` lag (`81°–97°` phase lag at `2.5–3 Hz`, `162°` at `5 Hz`), leaving negative phase margin for MANUAL to damp real gusts or airframe shifts at `2–5 Hz`. **Keep ACRO + `rc_expo=65` unless MANUAL matches BOTH tracking and `2–5 Hz` gust rejection** (if it does, dropping ACRO eliminates `rc_expo`, `inav_fw_rate.h` sim mirror, and FC rate-gain coupling before locking `046`).

### [045 US10 / t2-m1 postmortem, filed 2026-12-03 · training / selection] Micro-Segment Lexicase Scoring

**Motivation:** Today's lexicase selection collapses each ~30 s scenario flight into a single scalar tracking score, relying on a game-style 5× streak multiplier (with a 76-point 1-tick hard reset cliff) to force sustained whole-flight tracking rather than single-burst peaking ([`t2-m1-postmortem.md`](045-m2-tracking/t2-m1-postmortem.md)). Splitting each flight into **3–5 s or regime-tagged micro-segments** (e.g., entry/acquisition, straight/level, steady turn, Split-S reversal, gust recovery) and presenting each micro-segment as its own lexicase case applies direct per-segment selection pressure across the entire flight without artificial streak multipliers or 1-tick guillotines.

**Design caveats to resolve before adopting:**
- **Temporal credit assignment / exit-to-entry coupling:** Adjacent segments are physically coupled — a policy can sacrifice exit airspeed, altitude, or attitude at the end of segment $k$ to pad segment $k$'s score while sabotaging segment $k+1$. Lexicase across all segments penalizes chronic bleed-over, but may still need overlapping windows, terminal-state continuity terms, or crash propagation so early segments cannot free-ride on later failure.
- **`EvalResultsLite` & cache/selection sizing:** Splitting 294 scenarios into 6–10 segments expands the per-genome case vector from 294 to ~1,800–3,000 floats (~36–60 MB/gen at `pop = 5,000` for score + tie-break arrays). Keep `EvalResultsLite` compact, check worker→parent serialization overhead, and watch lexicase case-sampling / cache-locality cost so the `T111b` 2.1× training speedup is preserved.

**Trigger:** Revisit after `045-t3` tests the simpler flat-top flight tube + leaky duration bonus + expo/effort cleanup on whole-scenario scores; promote if leaky duration still leaves uneven regime coverage or streak-gaming artifacts.

### [045 US9 / L9, filed 2026-11-30 · INAV fork · REVERTED / DEFERRED] INAV STM32F7 IWDG flight-controller watchdog (R-4)

Reverted from `~/inav` (`autoc` branch) after safety review uncovered concrete false-reboot hazards:
- Legitimate long-blocking paths (`flash_erase`, `serialPassthrough`, `esc4way`, `dump all`) can starve a short IWDG timeout and trigger spurious resets;
- A bad `HAL_IWDG_Init` / init timeout risks a boot-loop;
- A false mid-air IWDG reset causes an immediate mid-air disarm and triggers airborne gyro recalibration on reboot, which is far worse than the rare unmitigated FC hang;
- Upstream INAV 8, 9, and 10 intentionally omit IWDG for these reasons.

Watchdog protection lives on the companion Xiao (L6, 1 s control-loop stall reset + L2 armed-reboot latch) only. `MSP2_AUTOC_STATE` / flight log v7 bit 24 (`AUTOC_STATUS_IWDG_RESET` / `kStatusIwdgReset`) remains reserved as `0`.

### [045 US9 / platform, filed 2026-11-30 · INAV fork · AFTER Article 2 flight] Replatform `~/inav` fork from INAV 8.0 to INAV 10

Trigger: **after stable Article 2 flight is proven** on the current INAV 8.0 base. Because our entire custom delta in `~/inav` (`autoc` branch) is intentionally kept to **3 tiny, isolated files** — (1) F-01 deterministic semantic `status_flags` + v2 trailer in `src/main/fc/fc_msp.c`, (2) L8 simplified 1-file non-MSP UART skip in `src/main/msp/msp_serial.c` (zero `PG_SERIAL_CONFIG`/CLI/EEPROM changes; aligns with INAV 9 removing `reboot_character`), and (3) C1 comment-only preservation note in `src/main/rx/msp_override.c` — rebasing onto upstream INAV 10 is clean and low-risk once both airframes have a proven flight baseline.

### [045 US4 / N1, filed 2026-11-12 · operator · 🔶 PARTLY ACTIVE → 045 Phase 0c (F-03)] Sensor-alignment variations in the simulator: FC board alignment and compass alignment
> 🔶 **2026-11-30**: All 12 `craftImuMisalign*` / `craftGyroScale*` / `craftAccelScale/Bias*` globals are wired into CRRCSim `rawImuSample()` and the ACRO gyro feed in **045 Phase 0c (F-03)**, covering FC board/IMU misalignment. Attitude-dependent *compass* misalignment simulation stays deferred here.

The re-fly's board-alignment correction (`align_board_roll/pitch` 1700 / 0 → 1736 / 7 on article 1,
[change set](045-m2-tracking/config-changeset-art1.md) row 9) was ruled an **accuracy fix** (operator 2026-11-12): the sim already
assumes perfectly aligned axes, so it moves flight toward what g800 trained on. But it shows the real airframe carries alignment
error the sim never sees, and every article and every remount differs (foam-tape mounts, FR-007b):
- **FC board misalignment**: rotates the rate loop's gyro axes (on article 1 the old setting was 3.6° off, ~6 % roll↔yaw
  coupling inside the ACRO loop) **and** biases the attitude quaternion the policy observes (3.7° nose-up on article 1).
- **Compass misalignment**: a tilt between the compass and the FC (research R19: up to ~15–18° of heading- and attitude-dependent
  error for a 10° mismatch); N1 also saw a −8.6 to −18.8° pre-engage heading offset (drift-report.md), still to be attributed.

Candidate: a per-scenario variation class (joint PRNG draw, like the 040 camera-mount variations) for board alignment (roll / pitch
/ yaw, applied to both the rate-loop gyro axes and the observed attitude) and for compass alignment (heading error as a function
of attitude), sized from the measured spread across articles and remounts. Trigger: after the re-fly measures the residuals
(cal_verify.py, nav_heading_check.py), and before the next M1 bake. Pairs with N5 (estimator-error parity) in 045.

### [045 US2, filed 2026-11-12 · xiao] The core's `nrfx_qspi_mem_busy_check` reports a spurious BUSY after reads

Measured with the console `QPROF` (research R2): after any QSPI read at a new address, the precompiled SDK 15 driver call reports
BUSY (0x11) for ~60 ms (max ~200 ms) while the flash's own status byte (custom RDSR) reads 0x00. The download read path no longer
polls (fixed in 045). The **program / erase waits in `flash_logger.cpp` still use it**: a spurious BUSY there costs time, not data
(it waits longer than needed). Candidate: a busy check from our own RDSR custom instruction for the write path, then measure the
logger's flush timing in the 20 Hz loop. Trigger: any flash-write latency question in the flight loop.

### [045 US2, filed 2026-11-12 · xiao, low] ArduinoBLE's 256 B HCI receive ring caps the BLE download window

Download v2 loses notifications above window ~4 (window 8: heavy loss and a disconnect) because `HCICordioTransport::handleRxData`
drops incoming HCI traffic (ACKs, completed-packet events) when its 256 B ring is full. Window 2 gives 15.6 kB/s, which is plenty
(SC-002). A larger ring in a patched ArduinoBLE would allow bigger windows; not needed now.

### [045 T056 / B10, filed 2026-11-18 · xiao, low] A xiao that reboots while the FC is armed writes an unreadable flight log

The 11-13 Test B logs #5 and #7, the only two opened by a xiao that rebooted into an armed FC, fail to decode (`header slot-name table does not hash to its layout signature`): correct for the first 164 / 212 bytes, garbled for ~2–3 kB. The cut-short logs before the reset (#4, #6) decode fine. Suspect: on reboot the logger resumes from the last persisted write address (`METADATA_SAVE_INTERVAL` = one block), which lags the bytes already written, so the new file lands on programmed flash; not proven (the bytes are not a pure AND of old and new). The write / metadata path is unchanged since the 11-08 build, so it likely predates 045. Effect: only after an in-air xiao reboot; the blackbox covers that flight. Reproduce on the bench with a console `RESET` while armed, then `xiao_serial_dump.py` + `flightlog_decode.py`. Evidence: [bench-results-20261118.md](045-m2-tracking/bench-results-20261118.md).

### [045 T056 B6, filed 2026-11-13 · xiao, low · ✅ ACTIVE → 045 Phase 0c (US9 / L4)] A disarm while engaged loses the span summary
> ✅ **Active in 045 Phase 0c (2026-11-30, US9 / L4)**: `stopAutoc` ordered before `flashLoggerEndFlight` on disarm alongside neutral stop frames.

On a disarm the arm-transition block in `msplink.cpp` closes the flight file (`flashLoggerEndFlight`, line 729) before
`stopAutoc` (line 758) writes the span summary, so the write fails (`Flight log: SpanSummary write failed`, seen on both B6 runs,
flights #9 and #10). It happens on any disarm with autoc engaged (a DROP failsafe, or a pilot disarm with RC9 high); the per-tick
records are intact. Fix: stop autoc before closing the file on the disarm edge. Do it with the next xiao change that touches
`stopAutoc` (ladder L4 / L2), not on its own.

### [045 US4 / FR-010 (T047), filed 2026-11-12 · INAV fork, after G2] Build the reduced-role INAV

The design is written ([research R8](045-m2-tracking/research.md), per-dependency table and Decision 2): during autoc, INAV is the
rate loop + the MSP override + receiver failsafe + estimator-free gates, and the full estimator is kept only for RTH after
disengage. The rate loop already reads no estimate; what INAV lacks is an **estimator-free altitude floor** (relative to the engage
altitude, baro-based, its lag stated), and the state message carries no validity at all (the item below). The companion-side stall
watchdog is now safety-ladder step L6. A fork change, so it is kept out of the re-fly's build surface. Trigger: after G2; order it
against the fork step of the safety ladder (L8; L9 INAV IWDG deferred) so each flies on its own.

### [045 US5 (T055), filed 2026-11-12 · xiao + INAV fork · 🔶 PARTLY ACTIVE → 045 Phase 0c (F-01 + log v7)] Per-tick companion fault flags: state message v2, flight log v7 tick fields, on-board derivation
> 🔶 **2026-11-30**: **F-01** deterministic semantic `status_flags` (`ARMED`, `FAILSAFE_ACTIVE`, `ANGLE_MODE`, `MSPRCOVERRIDE_ACTIVE`, `RX_LINK_OK`, `NAV_POS_VALID`) in `MSP2_INAV_LOCAL_STATE` and **flight log v7** (`timestamp_us` + `status_flags`) are **active in 045 Phase 0c (US9)**. Full EPH/EPV numeric fields and companion-side freeze/step derivation remain deferred here (covered offline from the blackbox via US5).

Deferred (spec § Clarifications 2026-11-12): the blackbox already records the signals (navEPH / EPV, navFlags, numSat, failsafe
phase, flight modes; accWeight through `debug_mode = VIBE`), so US5 is met from the blackbox (B1 + the offline flags, T051–T054),
and the change is a structural one to proven firmware. Design of record:
[contracts/msp-autoc-state-v2.md](045-m2-tracking/contracts/msp-autoc-state-v2.md) and
[contracts/flight-log-v7.md](045-m2-tracking/contracts/flight-log-v7.md). A revived v2 also needs `failsafe_phase`,
receiver-signal flags and box bits 32–63 (R16 B-5; bench A3: MSP RC OVERRIDE is bit 40 on article 1, outside the 32 bits v1
carries). Trigger: a safety step that needs the companion to act on a fault the box bits cannot show, the reduced-role INAV
(above), or a flight where the blackbox flags prove insufficient.

## 044 deferrals (filed 2026-11-08, from the acceptance flight)

### [044 close, filed 2026-11-08 · ⭐ OPEN GATE · deferred behind 045 M2 fidelity work] SC-002 pitch missed in flight — separate airframe from policy before any corrective bake
> **Operator 2026-11-10**: not a 045 gate. The pitch result is close, and M2 fidelity work comes before fine-tuning basic control.
11-08 g800 flight: pitch 2–3 Hz RMS 52 → **70 °/s** (+35 %, line ≤ 51), 3–5 Hz −11 % (needed −15 %); SC-005 load level (1.90 vs
< 1.88). The same flight's airframe FRF differs from 10-18 with the same streamer, no wind and no configuration change: pitch `Cm_q`
−3.5 → −1.1 (ζ 0.55 → 0.38, |H| peak 1.61 → 2.21 at 2.9 Hz) and roll corner 5.05 → 2.97 Hz. Operator suspects **oxidized wing-retention
bands** (a compliant wing mount). Cheapest discriminator: **fresh bands, re-fly g800 as-is, MANUAL pitch/roll doublets in the same
sortie, rerun `airframe_id.py` + `flight_gates.py`** ([flight-analysis-20261108.md](044-m1-craft-history/flight-analysis-20261108.md)).
If the airframe returns to the 10-18 fit and pitch 2–3 Hz drops, the miss was the airframe; if not, it is the policy (gate_estimate
already showed g800 no better than g752 at 2–3 Hz in sim) and a pitch-side change is the next M1 lever. 045 may fly first (operator).
**Update 2026-11-09**: span 1 of 11-08 was flown on a faulted nav estimate (item below). Without it, SC-005 passes (1.79 g) and pitch
3–5 Hz passes mean-removed (−15.4 %), but **pitch 2–3 Hz is still +36 %** (spans 2–4 each 70–76 °/s) — this gate is unchanged
([flight-analysis § 7](044-m1-craft-history/flight-analysis-20261108.md#7-the-gates-without-span-1)). Re-fly with `flight_gates.py --drop`
for any span whose nav estimate faulted.

### [044 flight analysis, filed 2026-11-09 · ✅ PROMOTED 2026-11-09 → 045 PRE-TASK N2/N3] Nav-estimator integrity — the 11-08 span 1 was flown on a faulted estimate and nothing noticed
> ✅ **Promoted 2026-11-09** into the [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) (N1 measure, N2 GPS/sensor hygiene incl. `gps_dyn_model` AIR_4G, N3 detection, N4 xiao-owned span-local inertial frame, N5 sim parity). That section governs; the text below is the filing record.
11-08 span 1: GPS (GPS constellation only, 5–7 sats, HDOP 2.5–3.5) fell to 5 < `gps_min_sats = 6` in a climb/reversal; INAV's horizontal
estimate coasted on the accelerometer (north velocity wrong by ~25 m/s), went invalid at `inav_max_eph_epv` and froze for 2.3 s
(`inav_allow_dead_reckoning = OFF`), then **reset 105 m** to GPS; near the end of the span the altitude estimate **hard-reset 26 m** (and
31 m back after disengage) through the GPS↔baro fade. The policy flew ~4.7 of 17 s on it
([flight-analysis § 6](044-m1-craft-history/flight-analysis-20261108.md#6-span-1-was-flown-on-a-faulted-nav-estimate-added-2026-11-09)).
10-18 flight 1 span 1 shows the same vertical family (−82 / +101 / −52 m steps). Three parts:
1. **GPS quality** — enable Galileo (± GLONASS) on the u-blox; GPS-only leaves 5–7 sats and one dropout below `gps_min_sats` per
   aggressive manoeuvre. Joined with the 043 item's `GPS_ONLY` decision (§ 043 close · flights owed): `GPS_ONLY` removes the
   GPS↔baro fade that produced both Z resets, but only with enough satellites for a usable GPS vertical (EPV was 6–8 m). ⚠️ Changes the
   estimator, so it is a config-of-record change; weigh it against the SC-002 re-fly, which wants g800 "as-is".
2. **Make the fault visible to the xiao** — `MSP2_AUTOC_STATE` carries no estimator validity; `state_valid` only means the fetch
   succeeded. Add EPH / EPV and the XY / Z valid bits (INAV fork + `msp_autoc_state_t` + flight log), then disengage (new
   `DisengageReason`) or at least log the tick when either goes invalid or the estimate steps. The NN-pathology item (after M2) is the
   policy's *robustness*; this is *detection*, and belongs now.
3. **Analysis** — have `flight_gates.py` / `bench_join.py` flag spans with nav steps or frozen velocity (the check is ~10 lines on the
   tick CSV) instead of finding them by eye; `--drop` exists for excluding them.

### [operator 2026-11-08 · field workflow · ✅ PROMOTED 2026-11-10 → 045 FRONT TASK F2] BLE flight-log downloader — resume a partial download, and find out why it is so slow
> ✅ **Promoted 2026-11-10** to [045 FRONT TASK F2](045-m2-tracking/README.md#-front-task-f2--ble-flight-log-downloader-filed-2026-11-08-promoted-2026-11-10). That section governs; the text below is the filing record.
Field download of a 300 kB xiao flight log took **~10 minutes** (~0.5 kB/s). BLE 4.2/5 with a sane MTU and connection interval should
move that in seconds, so something is fundamentally wrong in the transport, not just slow. (1) **Resume**: continue from the last
acknowledged offset after a drop instead of restarting. (2) **Harden / speed up the transport**: measure first — negotiated ATT MTU,
connection interval, notifications vs read-per-chunk, write-with-response round trips, QSPI read size, any per-chunk delay or
flush — then fix the dominant cost. Applies to `xiao/web/flight_logger.html` and the xiao BLE service.

### [044 flight analysis, filed 2026-11-08 · small · ✅ LOGGING DONE (045 log v7) · 🔶 PARITY FOLLOW-UP OPEN (~24–25 ms vs 10 ms sim)] Log the INAV sample time on every tick — measure the real command transport delay
> ✅ **Logging DONE (2026-11-30 → 045 Phase 0c, US9 / T108)**: `inav_timestamp_us` (`autoc_state.timestamp_us`) landed in flight log v7 alongside semantic `status_flags` (decoded in `tools/renderer.cc`, `flight_logger.html`, `flightlog_decode.py`; verified clean 341/341 ticks in `eval-results/bench-20261201/`).
> 🔶 **Latency settled (2026-12-01, `eval-results/bench-20261201/`) — follow-up parity item OPEN (future bake only, NOT mid-current-bake):** Powered bench cross-correlation using v7 `inav_timestamp_us` settled the real closed-loop MSP command delay at **`24.3 ± 6.1 ms`** (`Roll 23.5–25.0 ms`, `Pitch 23.0–25.6 ms`, `Thr 25.1–25.5 ms`) vs CRRCSim's `10 ms` (`COMPUTE_LATENCY_MSEC_DEFAULT`), with **`10 ms` `TASK_SERIAL` (100 Hz) quantization** on the INAV side. Follow-up parity options for a future bake (do **not** change mid-current 045 M1 bake): either raise INAV's `TASK_SERIAL` loop rate or match CRRCSim's command delay/quantization to the measured `~24–25 ms` hardware reality.
`bench_join.py` finds the xiao PWM → FC `rcCommand` correlation peaking with the xiao clock shifted +60–70 ms (bench and flight), but
the clock map cannot resolve it: the tick timestamp is taken after the fetch and the `INAV_CLOCK` anchors carry the last fetch's INAV
time (up to a tick stale), so the map is biased by up to 50 ms. The sim models 10 ms (`COMPUTE_LATENCY_MSEC_DEFAULT`). Add
`autoc_state.timestamp_us` (or its ms) to the v6 tick record, re-join, and settle whether the aircraft carries tens of ms the sim does
not — at 2.5 Hz every 10 ms is 9° of phase, in the band SC-002 missed.

---

## Infrastructure

### [filed 2026-11-11 · 💸 COST, low priority] Thin the `autoc-m1` archive — 302 GB of `retain=keep`, ~255 GB recoverable
Survey 2026-11-11: 17 runs, 313 GB. Ten fully `keep` runs (035-t6, 037-t10, 07-06 = 038/039/040 source, 041-t7, 043-t2…t6,
044-t1) hold 302 GB; seven small 044 smoke / attribution runs (7 GB) are `expire` and age out on their own. Storage ≈ $7/month, small
next to egress (the 045 F1 cache comes first). Old runs are pre-schema-6 and unreadable by current tools without an old build;
their knowledge lives in each feature's outcome / MANIFEST / artifact extracts. **Policy when picked up** (Constitution VIII):
keep 044-t1 whole (current baseline + M2 source). For every other run, keep gen 1, the flown gen(s), the final gen and every gen
a doc cites, and retag the rest `retain=expire` (the 30-day lifecycle is the undo window). Retag one run at a time with a
readback. 043-t4 (stalled at 413, never flown, 20.5 GB) may go whole if its MANIFEST suffices. ⚠️ `autoc-generator` cannot read
the bucket lifecycle (`s3:GetLifecycleConfiguration` denied): confirm the rule from an account that can, before relying on it.

### [filed 2026-10-25 · 💸 COST · ✅ PROMOTED → 045 FRONT TASK] Write-through dmp cache — reporters re-download every dmp 2–7× from S3

Oct 2026 egress = 378 GB / $25.04 of a $32.33 bill. S3 access logs attribute it to `generate_pngs.sh` on the training box:
each report pass fetches the same dmp separately (150 GB unique → 422 GB transferred). Fix: write-through + read-through
local cache in `s3PutDmpBlob` / `s3GetDmpBlob`. S3 stays the immediate archive for other hosts; the training box's
reporters read local. Full design + acceptance:
[045 README § FRONT TASK](045-m2-tracking/README.md#-front-task--write-through-dmp-cache-on-the-training-box-filed-2026-10-25).
Supersedes the 2026-07-06 *Trainer-populated (write-through) analytics cache* entry further down (same re-fetch tax,
narrower fix: the trainer appending run-summary rows only). Caching at the blob level covers every report pass, not just run-summary.

---

## 043 deferrals (filed 2026-10-13, at the t5 checkpoint — [checkpoint-20261013.md](043-acro-dual-loop/checkpoint-20261013.md); 043 continues)

> **Routing (operator 2026-10-13)**: 043 is **not closed** — its intent (smoother control) is unmet, so sim pitch fidelity
> continues inside 043 as **Phase 10e** (measure `I_yy`, fit the short period, honest latency, t6, a flight that shows the
> cycle reduced = the exit). **044 M2 tracking** follows that exit and inherits the plant (today 6.9 Hz / ζ 0.81 in pitch where
> the aircraft is ~3 Hz / ζ 0.2–0.3). The flight baseline of record is 043-t5 gen 488 (`1731d937e3af9c1c`).

> **Update (operator 2026-10-16)**: t6 runs on the honest pitch plant and its elites out-track and out-smooth the flown gen 488 on
> it. **043 wraps on one flight of a t6 genome this week, good or bad** (tasks Phase 10f). The next feature, decided at the wrap:
> **044 M2**, or the **intermediate feedback feature** below (T121).

### [043 wrap plan · ✅ PROMOTED 2026-10-18 → 044 R1/R2] Craft-sensor history in the input vector (T121)
Evidence: [policy-temporal-view.md](043-acro-dual-loop/policy-temporal-view.md) §§ 4–8. The input vector carries history of the
*target* only; no craft sensor has history. The short-period state is observable today (pitch rate + accel z now + the remembered
command: R² 0.76 in flight), but the rate *derivative* — the damping term — is mostly not: memory holds ≤ 0.11 of it, the body-frame
bearing history 0.18 (linear) for the current elite. Proposal B: **gyro p, q, r and accel z at 50 and 100 ms** (+8 slots, +256
weights; the shared craft block carries it into M2). Aliasing is not a constraint for those channels (≤ 1.6 % folded on 50 ms
differences, both 10-11 flights); accel x/y alias 17–35 % and get no history. Identified-plant prediction: 10–15 % less 1.5–4 Hz
pitch rate at equal tracking and 25–70 % calmer commands; in a bake, the smooth regime sooner and a lower dither floor rather than a
big RMS drop. **Falsifier**: a smoke that is not faster than t6 to t6's gen-370 smoothness. Companion item for the same build: the FC
sensor filter delays at the FDM sub-step (`sensor_lpf.h` option a: gyro ~6.4 ms, accel ~21 ms). Wire-format change → FR-057
extraction first, xiao `NNInputs` in lockstep, flight-log version bump. The operator's caveat stands: the hidden layer *can* compute
this already — the feature tests whether making it explicit changes what evolution finds.

### [043 t6 finding, filed 2026-10-16 · ⚠️ CORRECTNESS · ✅ PROMOTED 2026-10-18 → 044 R6] The per-class scenario PRNG streams are shifted copies of one sequence — variation classes are not independent
Found while reproducing the wind draws: `ScenarioRootPRNG` and `ClassPRNG` are both Park–Miller with **output = new state**, and
`deriveClassSubSeeds` seeds each `ClassPRNG` with a root output. So a class stream simply continues the root sequence: the wind class's
draws are, in order, the rabbit, entry, craft and camera **sub-seeds** (verified on t6 scenario 0: wind-class `next()` = the rabbit
sub-seed; uSpeed·2³¹ = the entry sub-seed; uTurb·2³¹ = the craft sub-seed; uGust·2³¹ = the camera sub-seed), and every class's k-th
draw is the next class's (k−1)-th. Consequences: the entry pose's first gaussian pair is built from the same two numbers as the wind
turbulence and gust draws; the craft class's first draw equals the gust draw; etc. — the 294 scenarios' variation combinations lie on a
lower-dimensional set than intended, contrary to the header's "independent stream per variation class". Determinism is unaffected.
Present since the 033 §2.A PRNG chain. **Fix**: pass each sub-seed through a mixing hash (splitmix32 / murmur3 finalizer) before seeding
`ClassPRNG`, or use a different generator for the class streams; add a unit test that no class stream contains another class's
sub-seed in its first N draws. Changes every scenario's draws ⇒ new eval baselines and no cross-version replay (expected per the
replay-scope rule), so land it with the next format break or feature start (T121 build or 044), not mid-run.

### [043 t6, filed 2026-10-16 · small · ✅ PROMOTED 2026-10-18 → 044 R6] Log the wind-envelope draws in the startup scenario table
The table logs entry pose, airspeed %, the wind **direction** draw and the craft/camera/IMU draws, but not the wind **speed /
turbulence / gust-length / thermal** draws (they are drawn in the worker from `WindVariationConfig`, RPC-only). autoc can compute them
from the scenario seeds with the same pure functions (`deriveClassSubSeeds` → `ClassPRNG(wind)` → skip one → `drawWindVariation`)
and print the full-strength values as four more columns. Until then: `specs/043-acro-dual-loop/wind_draws.cc`.

### [044 implementation, filed 2026-10-19 · 🔶 PARTLY ACTIVE → 045 Phase 0c (F-03 + F-10)] Sim sensor-path gaps found while wiring the FC filters; accel x/y history trigger; roll step-gain coupling
> 🔶 **2026-11-30**: The first two bullets are **active in 045 Phase 0c (US8, T100)** — **F-03** wires all 12 IMU imperfection globals into `rawImuSample()` and the ACRO gyro feed, and **F-10** feeds the 25 Hz PT1-filtered gyro upstream of P/I/D in `Cntrl_InavFwRate`. Accel x/y history trigger and roll step-gain check remain deferred here.
- **043 US5 IMU-imperfection axes are drawn but never applied.** `craftImuMisalign*`, `craftGyroScale*`, `craftAccelScale*`,
  `craftAccelBias*` reach `Global::` per scenario and nothing reads them (043 T015 deferred the "sensed copy" to a later phase). The
  044 `FcSensorFilterChain` (inputdev, per sub-step) is now the natural place: apply misalign/scale/bias to the raw IMU sample before
  filtering, so the policy and (if desired) the rate loop see the same sensed IMU. Until then the scenario table's IMU columns describe
  draws with no effect.
- **The sim's INAV rate loop reads the raw FDM rate**; the aircraft's loop reads the 25 Hz-filtered gyro (~6 ms). 044 FR-008 scoped the
  POLICY's signals. If the loop's phase ever matters, feed `Cntrl_InavFwRate` from the same chain.
- **Accel x / y history** — not given history in 044 (they alias heavily in flight and predicted nothing, README). Revisit trigger: an
  ablation or attribution showing the policy leans on accel_x/y now values, or the M2 phase needing longitudinal energy cues.
- **Roll step gain under the class** — `Cl_da/|Cl_p|` is held exactly, but the full-FDM step gain rises 13–20 % at the class centre
  (lateral–directional coupling, `honesty.md` rung 1). It moves toward the aircraft (~1330 deg/s per unit at 14 m/s, 2026-09-07); check
  against the 044 flight's roll FRF before any re-tune. The closed-loop roll FRF also lags the flight by ~35–50° at 3 Hz, largely the
  logging point (sim 20 Hz command vs FC 240 Hz `axisRate`) — log the sim setpoint after the latency if this needs to be closed.

### [044 T013/T014, filed 2026-10-19] Training throughput — worker idle in the per-job round trip; the per-tick payload
`specs/044-m1-craft-history/profile.md`. After the async dmp upload (adopted in 044, −25 % generation time on the smoke) the workers
are busy ~16.4 of 20 cores; the rest is the request/response per job — each worker waits while its parent RPC thread deserializes
~520 B/tick of `EvalTick` records and runs `computeScenarioScores` (~9 % of a core per thread). Fixes, in order of size: pipeline the
next job before handling the result; score worker-side and return only scenario scores + the elite's ticks (`EvalResultsLite`, the
older "fitness to worker" item). Check bitwise on the tier-0 replay and the per-gen fitness diff. Also: the 043 t2 → t3 "+47 % per
tick" is most likely population flight length (crash penalty), not tick cost — confirm on the 044 bake's `#GenTiming
meanTicksPerSim`.

### [043 wrap, filed 2026-10-18] Servo bench step (T046), `servo_pwm_rate` above 50 Hz (T048/T050), and the per-tick cost of the INAV loop
The 10-18 airframe ID absorbs servo lag into a fitted 25–40 ms delay; a bench step (T046) would separate it. The 50 Hz servo update
is up to 20 ms of actuator delay; if the DSM-44 accepts a faster rate it is worth ~9° at 2.5 Hz — model it in the sim first (T049).

### [043 wrap plan · Phase 10e leftovers, filed 2026-10-16] Article-2 inertia and flights, the clean `I_xx` repeat, per-cell step sweep, doublets and the `Cm_a`/`Cm_q` fit (T114 / T116 / T093 / T095 / T096 / T047a)
`I_yy` = 0.0094 kg·m² is measured on article 1; `I_xx` 0.0069 is provisional (re-hang with the dowel at CG station 8"). Article 2 is
not built: its bifilar numbers, its flights with gen 488 (does the cycle's frequency follow the airframe?) and the FR-056 review at
n = 2 wait for it. The step test was run at the nominal cell only; a speed sweep checks f rising with V. Doublets before and after a
streamer cut (bare vs streamer-on ζ) and the formal fit are optional in the 043 flight; the FRF already places the plant to 2.5 Hz.

### [043 close · t6+ content · 🔶 ENTRY DITHER ACTIVE → 045 Phase 0c (US8)] Entry dither, heading decoupling, per-scenario path library, six random courses (T085 / T086 / T089 / T101)
> 🔶 **2026-11-30**: Modest **entry position dither** (`EntryPositionRadiusSigma`, `EntryPositionAltSigma`) + **F-05** NED sign fixes + **F-07** arena-derived `ENTRY_SAFE_ALT` clamps are **active in 045 Phase 0c (US8, T100–T101)**. Heading decoupling, per-scenario path library, and six random courses stay deferred here.
Hand-off attitude is not a variation class: the first second of every flown span is out of distribution by construction
(flight-analysis-20261011b § 5 — hold the hand-off attitude for a full second *after* the switch, procedurally, until then).
Plumbing for position dither exists end to end and is untested; heading is capped by the 45° pitch cone. Six shorter random
courses once cold-start eval shows 2/6 is not enough (t5 tier2-random is 144/144, so not urgent).

### [043 close · ⛔ only after the plant is honest] Command-side smoothness measures (T103 / T104) and the relay-amplitude flight (T115)
The t5 lesson (MANIFEST-t5 § 7a, first-principles § 11): any measure goes **as a tie-break inside the tracking case**, never
standalone (t4 stalled on a standalone case; 015's pegged-command exploit cannot win a tie-break because a pegged command does
not track), and no smoothness measure can see the pitch cycle until the sim exhibits it. A lower pitch-rate cap mirrored on
both sides is the cheap flight test of the relay hypothesis once Phase 10e's latency sweep says the mechanism is a relay.

### [043 close · flights owed] Windy-day flight on gen 488; `inav_default_alt_sensor = GPS_ONLY` decision (✅ → 045 N2); `flash_erase` before every session
> The `GPS_ONLY` + Galileo decision is **promoted 2026-11-09 → [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N2**. The windy-day flight and `flash_erase` stay here.
Two calm days (1.8–2.9 m/s) showed no downwind bias; the envelope-trained genome has not been tested in the wind it was
trained for. `GPS_ONLY` was recommended 10-04, set in the post-10-11 capture, and **reverted to `GPS` for the 043 exit flight** (2026-10-17)
so that flight compares like with like against g488 — decide it after the wrap, with Galileo enabled and a same-day A/B; the baro remains the heaviest `pos_d` contributor
(engaged residual RMS 3.0–3.7 m vs 0.3–1.3 manual). Two flights were nearly lost to an unerased flash / unsaved rate change.
**2026-11-09**: still `GPS` on 11-08, and the GPS↔baro fade hard-reset the altitude twice (−26 / +31 m) in and just after span 1, while
GPS-only satellites (5–7) also cost a 2.3 s horizontal outage → now part of the 044 **nav-estimator integrity** item (⛔ before the next
flight).

### [043 close · spec debt] Observability audit (SC-008 / SC-013, T079 / T080), FR-056 craft-realism review at n = 2 (T047a), INAV phase-delay parameters (T048–T050), roll dead-band (T051c)
The variation-inventory was never completed to "observable / absorbed / observable-only-at-limits" per axis. The FR-056 review
is best done on article 2 (T114). The INAV filter/phase candidates dropped in priority: the FRF shows plant phase matching to
2.5 Hz. Roll full-stick FF = 581 against the ±500 budget clips the top 14 % of stick; decide before the next retune.

### [043 close · hardware] Prop balance (T097 / T098; ✅ → 045 N2) and pitot (T099)
> Prop balance / Z-vibration source **promoted 2026-11-09 → [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N2**: Z vibration pins INAV's accWeight at its 0.30 floor in every 11-08 span. Pitot stays here.
Vibration is **excluded** as the Z-estimator cause after five flights (`accClipCount` 0, `navEPV` 541 cm clean with `accVib` at
its all-time high); balance the prop for its own sake, not as an experiment. Pitot: the policy still flies on groundspeed.

## 043 deferrals (filed 2026-09-13, from the t3 flight)

### [043 t3 flight, filed 2026-09-13 · ⏳ TRIGGER: after solid M2 results] NN pathology handling — the policy is tuned for close tracking, not for when things go wrong

Operator 2026-09-13: *"we've so finely tuned for close tracking, things like loss of signal result in idle
throttle, or other out of bounds."* Off-nominal handling is a **distinct capability** from tracking, and
nothing in the current objective asks for it. Every pathology below is already **measured**, not hypothetical:

| pathology | what the policy does | evidence |
|---|---|---|
| far / cold-start entry | **throttle rails at idle**, glides into the floor, never enters the cone | t3 eval: **100.0%** of crashed ticks at `out_th` < −0.9 (BACKLOG § patrol/intercept → UPDATE 2026-09-11) |
| static / OOD airspeed | **pitch rails nose-down** for the whole engagement | t2 bench T069: 93% of max |
| estimator fault | handed a **36 m and an 87 m `pos_d` step in one tick**; boundary input rails; **pilot rescue** | 09-13 span 2 (flight-analysis-20260913 §3) |
| vertical estimator divergence | altitude estimate drifts up to 93 m from baro while engaged | 09-13 ADDENDUM A4 — all three ACRO flights |
| loss of signal (M2 camera) | idle-throttle / out-of-bounds | operator observation |

🔗 **2026-11-09**: *detecting* estimator faults (and not flying on them) is promoted to [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N3/N4. The policy's *robustness* to them stays here.

⭐ **Why after M2, not now** (operator): these are robustness properties of a policy that must first be
*good*. Consistent with [project_sensor_modality_vs_fault](../../.claude/projects/-home-gmcnutt-autoc/memory/project_sensor_modality_vs_fault.md) — fault-robustness is a later-era problem than extracting information from nominal sensing.

Candidate approaches — **options, not decisions**:
1. **Input plausibility gating** — reject physically impossible steps (a 36 m / 22.7 m/s single-tick `pos_d`
   jump is not flight) before they reach the network.
2. **Train with injected faults** — estimator resets, dropouts, stale inputs, as a variation class.
3. **Supervisory fallback** — detect the pathology and hand control back to INAV (ANGLE / RTH) rather
   than expecting the policy to recover. Pairs with § "Failsafe Refinement and Bench Verification".
4. **Objective terms** — the t3 crash price shows a priced constraint moves behaviour exactly as intended;
   an off-nominal recovery case could be priced the same way.

⚠️ **Candidate for EARLIER promotion — flagged, not decided**: item 1 for the *estimator* pathology. Unlike
the others it has already produced a **pilot rescue**, and gating an obviously non-physical input step is
cheap and does not require retraining. The operator may want it before M2 on safety grounds even if the
rest waits.

### [043 t3 flight, filed 2026-09-13 · ⭐ early-days hardware] Pitot tube — give the policy true airspeed

Operator 2026-09-13: *"at some point a pitot tube is prob something for early days indeed."*

⭐ **Direct relevance to the wind defect.** The `AIRSPEED` NN input is **groundspeed on both sides** —
`msplink.cpp:1144` `setRelVel(velocity.norm())` and `inputdev_autoc.cpp:897` `v = velocity_vector.norm()`
("ground speed magnitude"). In wind, groundspeed ≠ airspeed, so the policy **cannot distinguish wind from
its own motion**. The ~25 m one-sided downwind tracking bias on 09-13 (flight-analysis-20260913 §2) is what
that costs. A pitot gives:
- a **true-airspeed** input the sim can already produce (the FDM has TAS);
- a much better **INAV wind estimate** — today's is heavily filtered and understates gust peaks
  (ADDENDUM A3);
- stall-margin awareness, relevant to the stall cycle in `actuator-pin.md` §8/§9.

⚠️ **Cost**: hardware + INAV config + an MSP field + a changed NN input semantic ⇒ `kNNHistoryLayoutVersion`
bump and a retrain. ⭐ Overlaps the static-port re-site (flight-analysis-20260913 §6 #5) — a pitot-static
head could solve both, and the static port is chronically eating ~4.5 m RMS of altitude in flight.

---

## 043 deferrals (filed 2026-09-04, from the t2 post-bake eval)

### [operator 2026-09-07 · LOW COST, needs open ground · ✅ PROMOTED 2026-11-09 → 045 N2] Compass calibration is under-covered on one axis
> ✅ **Promoted 2026-11-09 → [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N2.** 11-08: attitude/heading error ±10–25° in manoeuvres, during which INAV's AHRS runs on gyro + mag.

**Measured, not suspected.** A magnetometer sees the *same field magnitude in every direction*, so a good
calibration lands the three per-axis gains close together. The 2026-09-07 attempt made that worse:

| | maggain (x, y, z) | spread |
|---|---|---:|
| before (in the config of record) | 1409, 1347, 1370 | **4.5%** |
| 2026-09-07 attempt | 1344, **1179**, 1388 | **16.0%** |

`magzero_x` also moved 158 counts. ⇒ Under-covered rotation on the Y axis, not a better fit. **Reverted
2026-09-07**; the config of record keeps the 4.5%-spread values.

⛔ **Why it matters here**: `mag_hardware = QMC5883` is active with `inav_auto_mag_decl = ON`, so the
compass sets the AHRS heading → the **quaternion** → and `quat_w/x/y/z` are **4 of the NN's 45 inputs**. A
mis-scaled axis produces heading error that varies with attitude, which lands directly in the policy's
input vector. ⚠️ Second path: heading also feeds the nav estimator — the one that diverged **85 m** from
baro and force-reset three times on the 2026-09-05 flight.

**To do it properly** (operator: needs a long cable and outdoors): full continuous tumble through every
orientation on all three axes, well away from the battery, ESC leads and any steel. ⭐ **Then check the
gains land within ~5% of each other.** If Y stays low after thorough coverage, that is a real soft-iron
effect from something in the airframe rather than a procedure problem — which is worth knowing either way,
and would be a finding rather than a retry.

ⓘ Contrast with the accel, done the same day: that one **succeeded** —
`ins_gravity_cmss 1014.233 → 980.104`, +0.04% from true g, best on record. The difference was six-position
placement, and it is why `acczero_z` moved −150 → −68 while the gains barely changed.


### [043 t2 eval, filed 2026-09-04 · ✅ PROMOTED 2026-09-07 INTO THE 043 RUN — see tasks.md T084] The streak multiplier outbids the crash cost, so M1 buys tracking with altitude

⭐ **NO LONGER DEFERRED.** Operator 2026-09-07: *"what about the lack of care of crashing given the rest
track? that should be part of this run, not a separate feature."* Applied to `autoc.ini` as T084 — see
that task for the settings and the gotcha that `EnableHullCrashPenalty` gates the OOB branch too. The
analysis below stands as the derivation.

**Measured on the finished 043-t2 bake (gen 800).** Crash rate ran 4–7% against 041-t7's 0.7%, and it is
**100% `egFloor` / `egRadius` — `hullStrike=0` for all 800 generations**. The aircraft is descending
through the 25 m AGL arena deck, not hitting ground.

⛔ **M1 charges NOTHING for that.** `EnableHullCrashPenalty = 0` and `OobCrashPenaltyWeight = 0.0`
(`autoc.ini`; the comment says "M1 keeps score-stop"), so `applyCrashPenalty()` returns on its first line
for every M1 genome. The entire cost of an arena egress is the points forgone from the bust tick to the
end of that scenario.

⭐ **And the streak rule makes the trade actively favour pressing on.** `FitStreakMultiplierMax = 5.0`
ramped over `FitStreakRampSec = 5.0` s, with the counter reset to **0** on a cliff the instant
`stepPoints < 0.5` (`fitness_computer.cc:64-71`) — no decay. Breaking a streak costs the whole 5 s climb
back from 1× to 5×; busting the floor costs only the scenario tail. **Late in a scenario a floor bust is
cheaper than backing off.**

Why now and not before: ACRO lets the policy *hold* a commanded descent (zero pitch rate ≠ return to
level), and the energy objective rewards spending altitude for airspeed. Altitude became a cheap,
precisely-spendable resource with nothing pushing back.

**Lever**: `OobCrashPenaltyWeight` already exists — curriculum-ramped, smooth, never clamps to 0. Turning
it on for M1 *states the envelope constraint* rather than tuning the streak coefficient. ⛔ Per
[feedback_clear_objectives_not_tuning], the fix is making the objective clear, NOT dialing the multiplier
down — the multiplier is doing its job (pctInStreak 54.6% vs t7's 51.3%).

⚠️ Operator framing (2026-09-04): *"now that this thing trains super good we get to the point where the
streak overwhelms some crash — hence higher crash rate."* Confirmed structurally, not just correlationally.

---

### [043 t2 eval, filed 2026-09-04 · ⭐ HIGH VALUE · 🔶 ENTRY DITHER ACTIVE → 045 Phase 0c] It is excellent on the six paths we train, and does not generalize to the patrol/intercept start
> 🔶 **2026-11-30**: Candidate (2)'s entry-position-dither recommendation (`EntryPositionRadiusSigma` / `EntryPositionAltSigma`) is **active in 045 Phase 0c (US8, T101)** for the fresh 045 M1 800-gen baseline bake; the cold-start random acquisition probe runs at T112.

**The decisive measurement**, gen-800 genome, identical config, ONLY `PathGeneratorMethod` changed:

| generator | first-tick dist to rabbit | median ticks | terminal AGL (floor 25) | completed |
|---|---:|---:|---:|---:|
| `aeroStandard` (trained) | **0.2 m** | 418 | 54.7 m | **279/294 (94.9%)** |
| `random` | **30.9 m** (min 25.1) | 80 | **25.4 m** | 83/294 (28.2%) |

⭐ **`random` not co-locating the rabbit is INTENTIONAL — it is the real patrol → intercept case**
(operator 2026-09-04). So this is not a harness defect; it is the generalization gap stated plainly. The
policy starts 25–39 m behind, never enters the scoring cone, dives to close, and lands on the deck.

Score comparison on random courses (same 49-scenario harness, 038-t5 genome vs 043-t2):

| genome | avg score | avg strkSteps |
|---|---:|---:|
| 038-t5 (`autoc-038-t10-m1-random49-eval`) | 141.7 | 127.1 |
| 038-t5 (`autoc-040-t5-m1-novel-eval`) | 155.2 | 151.5 |
| **043-t2 gen800** | **94.3** | **95.1** |

⛔ Two confounds, recorded so the number is not over-read: (1) those older evals ran a **different arena**
— radius 80, floor **5 m AGL** — so their 0% crash rate is substantially the floor being 20 m lower, not
better airmanship; (2) 043-t2's random scores are depressed by early termination (fewer ticks ⇒ less
accumulated score). A clean comparator would be **per-tick score rate**, not per-scenario totals.

⚠️ Operator framing: *"it is so good, but only for the paths we have, including a single patrol/intercept
hard coded case."* History: there used to be many random courses, then two, then one seed; there was even
a period of training on `random` alone. **Hardening candidate**: put random/patrol-intercept geometry back
into the TRAINING mix rather than only the eval mix.

---

#### ⭐ UPDATE 2026-09-04 — the mechanism is OOD SATURATION, and the geometry is exonerated

**Not the arena.** Pinned-seed sweep, `random`, arena the only variable — floor **25 → −25 m AGL** (80 m
below engage) and radius 70 → 90: completion **26.2 / 26.5 / 25.5 / 26.2 / 26.5%**. Flat.
⛔ Retracts the earlier claim in this file's sibling entries that the old 0%-crash random evals were
"substantially the 5 m floor". They were not. (⚠️ The first attempt at this sweep was invalid twice over:
it ran `Seed = -1` so each arena drew a DIFFERENT scenario table, and it ran against the M1 arena bug
below. Only the pinned-seed post-fix numbers are valid.)

**Not the entry move either** — it went the helpful direction: 037 had **20 m** below engage (engage 25,
floor 5) and completed 100%; today has **30 m** (engage 55, floor 25) and completes 26%.

**Not where `random` is placed** — rabbit radius med 25.0 / **max 42.0** against a 70 m cylinder, and
rabbit AGL med 72.7 / **min 54.0** against a 25 m floor. It never even descends below engage.

⭐ **It is the policy railing on an unseen initial condition.** Of 294 random scenarios, **218 die on the
floor at 3.8 s**, mid-cylinder (radius 31 of 70) — the ones visible at the cylinder EDGE are only the 38
long 49 s flights. Through those 3.8 s the policy commands sustained nose-down (`out_pt` median **−0.927**,
`gyrQ` −0.141 rad/s, signs agreeing 82% — the ACRO rate loop tracks fine) and descends at **9.3 m/s** while
the rabbit sits ABOVE it at 54–87 m AGL.

| pitch command railed (\|out_pt\|>0.95) | |
|---|---:|
| `aeroStandard` (trained) | 2.3% |
| `random`, survivors | 1.1% |
| **`random`, floor-dying** | **33.5%** (33.2% on the nose-down rail) |

**15× the in-distribution rail rate.** Handed a target 29 m away instead of 0.2 m, the network pegs one
output and holds it into the ground — the same policy whose in-distribution command stream is the smoothest
ever measured (pitch `<|Δ|>` 0.235 → 0.109). Compounds with ACRO exactly as `spec.md` § What ACRO is warns:
zero pitch command means *keep descending*, there is no self-levelling, and training never required the
policy to learn recovery because the rabbit was always already glued to it.

#### ✅ DECISION 2026-09-04 (operator) — 043-t2 IS FLYABLE; this is next-run work

The real flight puts the rabbit **right ahead** — first-tick distance 0.2 m, i.e. the `aeroStandard`
geometry, which is the **94.9%** case. The 26% case is patrol/intercept, which this article does not fly.
So this does **not** block the 043-t2 flight. It blocks the patrol/intercept ambition.

⛔ **OPEN ROUTING QUESTION**: fix it in a 043 follow-on, or accept and move to **M2 / 044**? Inputs to that
call — the two candidate fixes are cheap and independent:
1. `OobCrashPenaltyWeight` > 0 (the sibling entry above) — makes the deck cost something.
2. Put `random` / cold-start geometry back into the TRAINING mix — makes the state distribution cover it.
⚠️ Neither is tuning: (1) states the envelope constraint, (2) fixes a coverage hole. But both need a bake,
so the cost is a run either way.

---

#### ⭐ UPDATE 2026-09-11 — 043-t3 ran candidate (1) ALONE. It bought most of the gap, and the saturation MIGRATED.

t3 = t2 + `OobCrashPenaltyWeight 0 → 10.0` (plus plant/aircraft alignment: latency 30→10 ms, `rc_expo`
20→0, gyro Kalman off). ⛔ Candidate (2) was **NOT** activated — the training mix is still 6 `aeroStandard`
paths, and `EntryPositionRadiusSigma` / `EntryPositionAltSigma` are still **0.0**, so every one of the 294
training scenarios still starts the rabbit **glued at ~0.3 m**. Entry-geometry diversity in the regiment
is literally one sample. This gap is untouched by t3.

**Candidate (1) alone moved cold-start completion from ~28–34% to 84.7%.**

| | 043-t2 | **043-t3** |
|---|---:|---:|
| `random` completion | 83/294 (28.2%) · 49/144 (34.0%) on the 12×12 tier | **122/144 (84.7%)** |
| `aeroStandard` completion | 279/294 (94.9%) | **294/294 (100%)** |

⭐ **The OOD pitch saturation this entry diagnosed is GONE**, measured the same way:

| pitch railed (\|out_pt\|>0.95) | 043-t2 | **043-t3** |
|---|---:|---:|
| `aeroStandard` (trained) | 2.3% | 1.2% |
| `random`, survivors | 1.1% | 1.0% |
| `random`, floor-dying / crashed | **33.5%** | **0.0%** |

⚠️ **But the saturation MIGRATED to throttle** — it did not resolve. The residual 22 failures rail the
*other* axis:

| throttle at idle (`out_th` < −0.9) | 043-t3 |
|---|---:|
| `aeroStandard` (trained) | 6.9% |
| `random`, survivors | 8.5% |
| **`random`, crashed** | **100.0%** |

Every crashed tick is at idle throttle. The aircraft no longer pitches into the deck; it now **glides**
— throttle pinned at −0.99 from tick 1, `dist` growing monotonically (38 → 75 m), `maxStrk=0`, descending
into the floor at ~150 ticks having never entered the cone. Same OOD story, different axis, and consistent
with [project_bangbang_axis_migration](../.claude/projects/-home-gmcnutt-autoc/memory/project_bangbang_axis_migration.md):
the railed axis moves when the pressure on the previous one is priced.

**Aggravating factor, not the cause**: crash rate rises monotonically with initial heading error (0% below
60°, 3.8% at 60–120°, 17.9% at 120–150°, **72.2% above 150°**). ⛔ Heading is NOT sufficient on its own —
`aeroStandard` carries the same heading spread (median 106°, 13.9% above 150°) at **zero** crashes, because
at 0.3 m range the heading barely matters. **Range at t=0 is the discriminator**; heading only bites once
you are far enough away to have to turn and close.

⇒ **Routing input**: (1) is banked and did the heavy lifting. What remains is squarely (2), and it is
cheaper than this entry assumed — it does **not** need `random` in the training mix or a pathgen change.
`aeroStandard` / `progressiveDistance` / `longSequential` all anchor path[0] at (0,0,0) (only
`GenerateRandom` does not), so **dithering entry position — some standoff distance plus attitude — covers
the geometry using the existing generators and the already-plumbed
`EntryPositionRadiusSigma` / `EntryPositionAltSigma` knobs** (they flow through `VariationSigmas::fromDegrees`,
`src/autoc.cc:2010`, as meters). Operator 2026-09-11: *"we can dither the entry position up to any attitude
and some distance. Prob enough."*

⚠️ **Eval-threshold caveat for whoever reads the next suite run**: `run_eval()` fails tier2-random /
tier3-stress below 95%. That bar has never been met by any M1 genome (t2 28%, t3 85%) and describes the
trained geometry, not this one. Treat those two tiers as an **acquisition probe with its own baseline**
(t3's 84.7% is the number to beat) rather than a pass/fail gate, until the threshold is re-derived.

---

### [043 t2 eval, filed 2026-09-04 · ⭐ HIGH VALUE, config correctness · 🔶 INTERIM MITIGATION ACTIVE → 045 Phase 0c (US8)] Move off hand-rolled ini to a standard, validated config format
> 🔶 **2026-11-30**: The cheap interim `inih` mitigation is **active in 045 Phase 0c (US8, T101)** — `INI_INLINE_COMMENT_PREFIXES ";#"` (after auditing every `#` across all `.ini` files, incl. `LexicaseEpsilonMode`), unknown-key fail-loud pass, parse error line numbers, and `INI_MAX_LINE ≥ 2048`. Full TOML migration / typed schema remains deferred here.

⛔ **The config format fails silently in three separate ways, and all three bit on the same afternoon.**
This is not a style complaint — a config that lies is indistinguishable from a code bug, and costs a run
to find.

**1. Inline `#` silently poisons string values.** inih ships
`INI_INLINE_COMMENT_PREFIXES ";"` — only `;` terminates a value inline. A trailing `#` becomes *part of the
string*. Numeric keys survive it (`atoi` stops at the `#`), which is exactly why it hid for months.

Live case, found 2026-09-04: `autoc.ini:32` reads `LexicaseEpsilonMode = mad        # 035 FR-003 …`, and
`autoc.cc:1775` tests `cfg.lexicaseEpsilonMode == "mad"` → **false**. Since `eb769dd` (2026-06-05) **every
run has used `constant` epsilon while its config said `mad`** — 035-t6, 038-t5, 041-t7 and 043-t2 all log
the identical poisoned value. The run's own startup echo looks correct at a glance, which is what made it
survive: `LexicaseEpsilonMode: mad        # 035 FR-003 …`.
⚠️ Not yet fixed deliberately — flipping those 5 lines to `;` ACTIVATES MAD and changes selection
behaviour in the next bake. That is an operator decision, not a cleanup.

**2. A missing key is silent.** `config.cc:112` is
`config->field = readIniField<type>(reader, key, config->field)` — absent ⇒ keep the compiled default.
`autoc-eval.ini` was missing all five 043 craft-IMU sigmas; the eval ran on compiled defaults that
*happened* to match `autoc.ini`, so it was accidentally correct. The next time a default and an ini
disagree, the eval silently measures a different aircraft than the one trained.

**2b. A key can be read into config and still never reach the sim.** `FlightArena{Radius,FloorAGL,
CeilingAGL}` were **dead keys for M1** until 2026-09-04 (fixed, `54c3dd8`): `buildWorkerInit()` assigned
them below the tracker-only early return, so pathgen workers ran the compiled default `{70, 25, 105}`.
The startup echo AND the dmp's `RecordedRunConfig` both reported the *ini* value — `autoc.cc:176` even
claimed "the recorded cylinder is the enforced one" — so log, dmp and config all asserted an arena the sim
was not enforcing, and it hid because the defaults happened to equal the ini. ⛔ A validated format does not
catch this one; it argues for **echoing what the WORKER received**, not what the parent parsed.

**3. A typo'd key is ignored entirely.** Nothing reads keys the X-macro does not name, so
`CraftCmQSigmaa = 0.5` parses fine, changes nothing, and reports nothing.

**Requirements for the replacement**
- ⛔ **Unambiguous comment syntax** — one comment character, and strings that can contain it must be quoted.
- ⛔ **Fail loud on unknown keys** (catches typos and stale keys after a rename) and on **type mismatch**.
- ⭐ **Explicit missing-key policy per field**: required vs defaulted, declared in one place — never
  "silently inherit whatever the struct initialiser said".
- **Typed values** — no `atoi`-stops-at-junk semantics.
- **Echo the PARSED value, not the raw line**, at startup. The current echo prints the poisoned string and
  looks right.

**Candidate: TOML** (`toml++`, header-only). `#` is *the* comment character, strings are quoted, values are
typed, and the file stays diff-friendly and hand-editable — which the ini format was chosen for and TOML
keeps. YAML is more expressive than this needs and brings its own footguns; JSON has no comments, which is
a non-starter for files whose comments carry the derivation.

⭐ **The migration is mechanical.** All **153** keys are already enumerated with their C++ types in one
place — `AUTOC_CONFIG_FIELDS` in `include/autoc/util/config.h:~440-600`. The same X-macro that reads them
can generate the schema, the unknown-key check, and a one-shot `.ini → .toml` converter. The blast radius
is the parser and the config files, not the call sites.

**Cheap interim mitigation if the full move is deferred**: keep inih, but (a) add
`INI_INLINE_COMMENT_PREFIXES ";#"`, (b) add an unknown-key pass over the X-macro name list that dies on a
miss, (c) echo parsed values. That kills all three failure modes without a format change — but leaves the
untyped `atoi` semantics.

⚠️ **Related**: `[040 wrap] A baseline's WEIGHTS expire when the dmp schema moves` is the same family —
a stored artifact whose meaning drifts out from under its label.

---

## Post-041 direction (roadmap, filed 2026-08-16)

### [operator 2026-08-16] M2 is TWO-FOLD, and M3 forks after it

Recorded because it is the first time the M2 goal has been stated as two distinct deliverables rather
than one, and because the first half is already firmware scope that was flagged unfiled during the 041
smoke session.

**M2, phase 1 — a virtual target, on the real aircraft.** Load a **virtual M1 into the flight hardware**
and fly it against a **synthetic camera**: the beacon projection + CEP run ON the nRF52840, fed from an
M1-derived virtual target rather than from a real optic. This is the cheapest possible way to fly the
whole M2 stack — perception, envelope, control — with no second aircraft and no lens dependency, and it
isolates "does the controller work in the air" from "does the camera see".
⚠️ Implies porting beacon projection + CEP to the xiao. That is real firmware scope and is NOT in 041
(041's flight test is M1: T079/T080).

**M2, phase 2 — chase an actual craft carrying beacons.** The real optic, the real target, the real link
budget. Everything phase 1 deliberately faked becomes real, one layer at a time.

**What M2 demonstrates when both halves land**: all-attitude flight control and a *generalized* controller
— i.e. one that holds up outside the trained envelope and against a target it does not script.

**M3 forks, deliberately undecided** (operator: *"we'll see"*):
- **(a) the target stops broadcasting** — passive/vision-only acquisition. Kills the beacon crutch and
  makes perception the whole problem. Note the 031 link-budget work argues the temporal-code side is the
  strong one, so removing it is a *large* step, not an increment.
- **(b) strategy — offense/defense.** See the entry below; this changes the problem CLASS, not just its
  difficulty.

The fork is not scheduled. Which branch M3 takes should be decided on what M2 phase 2 actually shows.

### [operator 2026-08-16] Per-step supervised prediction + learned context — the 042 candidate

Operator: *"we're gradually casting off the genetic programming core here — so, let's discuss how we'd take
a series of inputs, and a 'context' and predict the next outputs (only 3 of them)."* Filed as a **042
candidate**, not 041 scope.

**The prize, stated numerically**: today the search sees **one scalar per ~1000 ticks** (aggregate episode
fitness). Per-step supervision is ~1000× denser. That is the entire argument for the change.

⚠️ **"Score each step" is TWO different projects, and conflating them wastes the effort:**
- **per-step REWARD** → still RL. No teacher needed, but temporal credit assignment is owed (a good tick
  now can be a crash in 2 s). We ALREADY have this — `stpPt` per tick, recorded in every dmp since 041
  T035. What is missing is machinery that can *use* it, not the signal.
- **per-step TARGET** → supervised. Cheap and stable, but something must say what the right output WAS,
  and the sim does not. The operator's phrasing ("predict the next outputs") is the supervised shape, so
  **the real question is where targets come from**, not which architecture.

**Why GP survived here** — any replacement must beat this: the objective is non-differentiable, the sim is
a black box, and the crash boundary is a hard discontinuity. ES/GP is indifferent to all three. Replacing
it means acquiring gradients (differentiable sim, or policy gradient) or targets (a teacher). Neither is
free and both dislike the crash boundary.

**FIRST EXPERIMENT — free, and it reframes everything. Do this before choosing an architecture.**
Every dmp already records the **exact input vector the net saw and the exact outputs it produced**
(`nnInputs_` / xiao `TickRecord.inputs`, the honest-recording contract). That is a supervised corpus of
(inputs → 3 outputs) pairs, hundreds of thousands of rows per run, **already on disk** — including the
041 t1 run now baking. So: **behavior-clone an elite from its own dmp**, minutes of CPU on a 2211-weight
net. It is diagnostic either way:
- **clone FAILS** ⇒ the inputs do not determine the outputs — an *observability* result. The policy is
  leaning on recurrent state carrying something the input vector lacks, and that names what to add.
- **clone SUCCEEDS easily** ⇒ the policy class is not the bottleneck, **search is** — the strongest
  possible argument for changing learning machinery, bought for an afternoon.

**"Context" has three levels**, and we own the first two: recurrent hidden state (16r today) · explicit
history window (6 ms-based lags today) · learned latent over the tick sequence (transformer/SSM — this is
what needs hardware). For offense/defense, context means something else again: a **belief about the
opponent's policy**, inferred online. A per-episode scalar cannot teach that.

**Offense/defense changes the problem CLASS.** A maneuvering adversary is not a stationary MDP, it is a
game: the environment is non-stationary by construction, "optimal" is undefined without naming the
opponent, and self-play brings cycling/overfitting pathologies. Two consequences: per-step prediction gets
*more* valuable there (predicting the opponent's next move is a supervised target with a **free label** —
you observe what they did), and **041's predictor head is this idea in miniature** — T088's verdict is
early evidence about how much opponent structure is predictable at all.

**Suggested order**: (1) behavior-clone diagnostic → (2) value/critic head, reusing the recorded per-step
reward and 041's extra-head machinery → (3) PPO on the existing sim (4669 sims/s measured — sample cost is
the usual blocker and we are unusually well placed) → (4) self-play / opponent modelling.

⚠️ **Do not buy hardware ahead of step 1.** The net is tiny; a GPU buys nothing for behavior cloning.
Hardware binds at step 3 (PPO sample counts) and step 4 (larger contexts), not before.

---

### [043 Phase 8 / FR-030, filed 2026-08-31 · DEFERRED from 043] Arm's-length inputs — does the outer loop need to see the inner loop?

⚠️ **Deferred by the operator 2026-08-31**, after the 043-t2 bake was already running. 043's plan had
T062 (the verdict) as a hard predecessor of T064 (the bake), because a "yes" changes the NN input vector.
That ordering was not honoured — the bake launched without the question being settled.

**The candidate**: rate-tracking error as a 46th input. The Gaussian attenuation means loop authority
*falls* as commanded rate rises, so a large setpoint is tracked worse and nothing in the current 45
reports it. Measured on the arm-A smoke, the policy achieved only 57% of what it commanded.

⭐ **The case weakened while it sat.** The motivation was a policy pegged at the attenuation floor
(aP ~0.035). The production bake does NOT peg — roll 0.2% / pitch 6.0% of ticks at full command, aP 0.290
roll / 0.122 pitch. The inner loop is closed and damping, so the policy is not obviously blind to
something it needs. The earlier saturation was substantially a smoke-config artifact (16 scenarios, one
longSequential path, ramp off).

**How to settle it cheaply**: rather than 043's prescribed separate 45-input baseline (T060), the t2 bake
itself is the baseline — measure rate-tracking error over its dmps and ask whether it carries information
the existing 45 do not. Only add the input if that says yes; it costs an input-vector change plus a
re-bake and a xiao forward-pass regeneration.

## 041 deferrals

### [041 P2-8 follow-up, filed 2026-08-20 · ⭐ HIGH VALUE, LOW COST · partly → 046 (quick domain check only)] Formal input normalization — measured statistics, not hand-derived constants
> 🔗 **2026-11-30**: The quick tracker input-domain check (former 045 FR-022) moved to [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.3, changing a constant only where an input is saturated or dead; M1 inputs stay roughly as they are. **This formal item stays here.**

**Trigger**: P2-8 fixed input scaling **by hand**, and the hand-fix was the third swing at the same problem.

⛔ **The recurring failure, stated plainly.** A unit sees `Σ wᵢxᵢ`, so an input's influence is weight ×
**spread**. Xavier init makes every weight comparable, so at gen 1 influence is proportional to spread. When
the spread across slots ran 200:1 (`CLOSING_RATE` 7.53 → `DIST_TO_BOUNDARY` 0.036), the quiet slots were
never selected on **at all** — across t5 gens 1→475 every input's weight investment sat at ~1.0 and
`eff_rank` went 11.2 → 10.9. Not "weakly used": never differentiated. Downstream symptom was throttle
pegged 99.3% of ticks vs the prior M1's 37.7%, because with no audible energy signal "more thrust is never
worse" is correct.

⚠️ **And it flip-flopped, silently, across three features:**
* **030 M11.preA.2** normalized airspeed + dist-to-boundary — for **tracker mode only**.
* **041 P2-2** "unified" the shared airspeed slot on **RAW**, resolving an M1/M2 split by taking the raw
  side and discarding 030's deliberate normalization. Nothing failed; nothing warned.
* **041 P2-8** re-normalized by hand from measured p95, and extended it to dist / closing-rate / gyro.

Every step was locally reasonable. The scheme lived in prose and four scattered constants, so nothing could
detect that a slot had been left — or put back — in raw units.

**Proposal: running observation statistics, frozen at export.**
* Track per-input mean/σ over experience during training; normalize by those.
* ⭐ **Zero genome cost — they are MEASURED, not evolved.** This is the whole point (see the rejected
  alternative below).
* ⛔ **Freeze and serialize the stats with the weights at export.** Non-negotiable here: training and flight
  must normalize identically, and replay must be bit-reproducible. No online adaptation in flight.
* Mechanically this is what `kEnergyScale_m` / `kScoreGradScale` / the P2-8 constants already are — derived
  automatically and completely instead of by hand and partially.
* Adding a new input then costs nothing and can never be silently mis-scaled, which is the actual win.

⛔ **REJECTED: a learned normalization layer.** Considered 2026-08-20 (operator: *"does this argue for
another layer in the NN to help auto normalize? i know it costs search, but…"*). It **relocates the problem
rather than solving it**: a scale parameter on a quiet input is itself only useful once large, and reaching
it is the same fitness-neutral random walk that stranded the raw weights. Under backprop this works —
BatchNorm receives gradient directly. Under **evolution** the only signal is fitness: mediated and noisy.
You would pay 45+ new parameters to meet the original problem one layer up. Supporting evidence already in
the tree: **T-102 tried 16r → 32r and lost by 700–1500 points consistently** — capacity has been bought once
here and did not pay.

⚠️ **Depth for STRUCTURE is a separate question and is not rejected** — the operator's fast-inner-loop /
slow-outer-loop split is a structural prior, and structural priors tend to pay in evolution where
undifferentiated depth does not. Do not let this entry be cited against that.

**Related**: `041 P2-9` (tasks.md) — `nn2cpp` `static_assert`s the input COUNT but not the SCALES, so a
pre-P2-8 genome compiles clean and flies wrong. A stats block serialized with the weights would close that
hole by construction rather than by a hand-maintained assert list.

**Evidence** — [t5-wrap.md](041-m2-depth/t5-wrap.md), commit `747a522`, and the p95 table in
`include/autoc/nn/nn_inputs.h`.


### [022 T024, re-filed 2026-08-18 · ⭐ TRIGGER HAS NOW FIRED] Streak-threshold curriculum ramp

**It was never built.** Planned at 022 (`e76981a`, 5 Apr) — the commit message ends *"Streak threshold ramp
(0.1→0.5) planned for next iteration to provide early evolutionary signal."* Deferred three times since, each
with a reason, and the reasons are worth having in one place:

| when | disposition | stated reason |
|---|---|---|
| 022 T024 | deferred to backlog | *"betterz2 converged without it"* |
| 023 Q5 | not in 023 | *"022 verdict holds… **Revisit only if Milestone A shows an early-generation 'no streak signal' problem**"* |
| 041 §6.5 | *"actively unwanted"* | *"curriculum stays OFF for weak-signal work"* |

⭐ **023's revisit condition is exactly what t4 is showing.** At gen 100: `avgMaxStreak` **3.0–3.1 ticks**
(0.15 s) unmoved across every generation of the run, `pctInStreak` declining 1.4 → 0.9 %, while survival
improves hugely (completions 18 % → 81 %, egress deaths 240 → 55). That is an early-generation *no streak
signal* problem, stated in the words the trigger was written in.

**Why it matters mechanically, not just as a metric.** 022's design rests on one claim:

> *"a brief 2 m flyby earns a few good points at 1x. 25 consecutive steps at 2 m earns at up to 5x. **The
> sustained tracker wins overwhelmingly.**"*

The 5× compound is what makes "tracks well for 50 steps" beat "wanders at 20 m for 200 steps". Reaching it
needs `stepPoints ≥ FitStreakThreshold` (0.5) held for `FitStreakRampSec` (5 s = 100 ticks). The t4
population lives at a mean `stepPoints` of **0.058** with a best streak of 3 ticks — so **the multiplier has
never left 1.0×**, the compound has never operated, and what remains of the objective is a plain
`Σ stepPoints`, under which the wanderer wins. 022 designed against precisely that outcome.

⚠️ **This is NOT a request to lower the threshold.** A lower constant is tuning, and the standing rule is
that values are gradient bumps, not knobs. The ramp is a different thing: the threshold *starts reachable and
tightens as the population improves*, so the 5× rung exists from generation 1 and the final objective is
unchanged. Same curriculum idea as `VariationRampStep`, and it has 022's provenance rather than being
invented at the point of frustration.

⛔ **The 041 objection is real and must be answered, not skipped.** §6.5 rules it out because *a moving
objective swamps the small signals* — the same reason `VariationRampStep` went to 0 at P0-5. That objection
has a **scope**: it protects work that is *measuring a small delta*. It does not obviously apply to a run
whose problem is that one term of the objective has never activated at all. Whoever picks this up owes an
explicit answer to: does a ramped threshold make the energy/aggressiveness comparison unreadable, and if so,
can the ramp finish before the measurement window opens?

**Suggested shape** (not a decision): ramp `FitStreakThreshold` low→0.5 over the early generations, driven by
the existing `computeVariationScale()` so there is one curriculum clock rather than two.

⚠️ Also found while digging: `include/autoc/eval/fitness_decomposition.h:142` still documents a
`variationScale` parameter *"used for streak threshold ramp"* on `computeScenarioScores`. **The parameter
does not exist** — the signature is `computeScenarioScores(EvalResults&)`. A stale comment describing the
very feature that was never built; delete it or implement it, but it should not keep claiming both.


### [041 P3-4 tooling, filed 2026-08-18 · ✅ RESOLVED 2026-08-25 by 043 T022] `nnextractor -g` takes the FILE number; `dmp-dump --gen` takes the GENERATION

✅ **DONE (043 T022).** `nnextractor -g` now takes the **actual generation**, resolving against
`extractGenNumber` (the shared 10000-N decoder) so it agrees with `dmp-dump --gen`. `--help` records that
the meaning CHANGED and the misleading `-g 50 # generation 50` example is corrected. Kept below for the
history; no further work.


⛔ **Same flag name, opposite meaning, on two tools used in the same breath.** The dmp filename encodes
`10000 − actual_gen`, and the two readers disagree about which side of that the operator is expected to do:

| tool | `-g` / `--gen` means | to get actual gen 5 |
|---|---|---|
| `dmp-dump` | the **actual generation** | `--gen 5` |
| `nnextractor` | the **file number** | `-g 9995` |

Hit live during the 041 P3-4 verification: `nnextractor -g 5` failed on a run that plainly had generation 5.
It is not silent — the error names the convention explicitly and lists the first/last file numbers, which is
why this is a backlog item and not a defect. But the operator has to hold the inversion in their head at
exactly the moment they are chasing something else.

**Fix**: make `nnextractor -g` take the ACTUAL generation, matching `dmp-dump`. The inversion becomes an
internal detail of the fetch, which is where it belongs.

⚠️ **It is a breaking change to a habit, not just to a flag.** Any script or note that currently passes
`-g 9995` silently starts fetching generation 9995's file (i.e. actual gen 5 → file `gen5.dmp`, which will
not exist) — so it fails loudly rather than quietly, but every existing invocation needs revisiting. Worth
a one-line note in the tool's `--help` recording that the meaning CHANGED, since the old form was documented
behaviour for years.

Related: [reference_dmp_filename_gen_encoding](../.claude/projects/-home-gmcnutt-autoc/memory/reference_dmp_filename_gen_encoding.md).

### [043 T025 / FR-074, filed 2026-08-25 · DEFERRED from 043 Phase 4] Simulator sampling-time variation (20 Hz tick dither)

⚠️ **Deferred, not dropped.** 043's Phase-4 housekeeping did the build-hygiene + tooling items (T021/T021a/T022)
but held T025 back: real hardware jitters the sensor→command cadence around the nominal 20 Hz, and dithering the
sim tick would model that. It is **not** open-file housekeeping — it is a new **determinism-affecting** variation
feature (the dither must be per-scenario seeded and bit-replayable, drawn draw-and-discard so toggling shifts no
other class), and it changes trained results, so it carries bake risk. It is also the FR-074 member of the 043
implementation-strategy cut list (cut T023/T024/T025 first if the path tightens). Land it as its own change with
its own determinism check, ideally alongside the Phase-5 plant work where the inner-loop cadence is already under
review. Owner call on whether it rides the 043 bake or waits.


### [041 TA03 follow-up, filed 2026-08-17 · ⚠️ DOWNGRADED 2026-08-18] The virtual coordinate origin sits half-way up the band

⚠️ **DOWNGRADED, not withdrawn.** Operator 2026-08-18, asked which side should win the band-placement
disagreement: *"maybe we should keep it as is because in the general sense z sign should never matter… So
revisit the need to change arena origin."* The 041 fix is now the **geometry** (same radius/height both
sides, engage mid-cylinder in both) with the origin left alone — see 041 P2-3. This entry survives as a
*question* rather than a plan: it is only worth doing if a consumer is found that genuinely cares where z = 0
sits, and none has been.
⚠️ Two forward-looking reasons NOT to commit to a floor-anchored origin: *"hard deck or ground will
eventually vary"* (real terrain), and *"at some point we are at trigger and craft enters arena and stays
there is quite plausible"* (outside-in entry). Both would invalidate a frame anchored to today's deck.

Operator 2026-08-17, choosing the `SPECIFIC_ENERGY` datum: *"our virtual coordinate system with origin
half way up, well, we could consider some changes down the line — this sort of thing is where sim to real
gets messy."*

`SIM_INITIAL_ALTITUDE = -25 m` puts the virtual origin **25 m AGL**, mid-band, so "z = 0" is neither the
ground, nor the floor, nor the ceiling — it is the altitude a scenario happens to start at. Consequences
that keep surfacing:

- every altitude-derived quantity needs an explicit datum conversion, and each conversion is a place to be
  wrong (the sibling entry above — sim/flight band **placement** disagreeing — is one instance already
  shipped);
- "energy" measured from that origin would be measured from an arbitrary offset, which is why 041 chose
  height above the **arena floor** instead;
- a reader of `pz` cannot tell whether they hold virtual, raw-NED, or AGL without tracing the call site.

**Candidate**: put the virtual origin at the **arena floor** (hard deck). Then `z` is directly "height in
the operating band", altitude inputs need no conversion, and `Es ≥ 0` holds by construction rather than by
observation.

⚠️ **Fitness-affecting and wide-reaching** — it moves the frame every recorded dmp is expressed in. Only
sane inside a format break with a re-bake, and it interacts with the band-placement decision above; do them
together or not at all.

**Not urgent.** 041's mitigation (measure from the floor, normalise by the band) makes the inputs correct
today. This is about removing a standing source of conversion errors, and the trigger should be the next
format break that is happening anyway.

### [041 TA03 follow-up, filed 2026-08-17] The arena band is PLACED differently in sim and in flight

Found while choosing the datum for the new `SPECIFIC_ENERGY` input. Not caused by it — it affects every
altitude-derived input **that already ships**, including `DIST_TO_BOUNDARY`, which the TA01 ablation just
measured as the **third most important input in the vector** (−40.7% pooled, −25.0% on the field path).

| | floor rel. engage | ceiling rel. engage |
|---|---:|---:|
| **sim** — `checkArenaBounds`, 5–100 m AGL with engage at 25 m AGL | **20 m below** | 75 m above |
| **flight** — `resolveEngageArena`, `floor_z_ned = z_engage + K`, K = 47.5 | **47.5 m below** | 47.5 m above |

Same 95 m band, different placement. A policy trained with 20 m of room beneath it flies with 47.5 m, and
every altitude-derived observation shifts accordingly.

**Why it is like this**: 039 D5 made the baked arena a geometry *template* whose *placement* is
engage-scoped, because the aircraft does not know ground height. That is sound reasoning for flight; the
gap is that the sim never adopted the same placement rule.

**Options, none free:**
1. **Centre the sim arena on engage** to match flight. Fitness-affecting (changes the vertical envelope
   every M1/M2 run trains against) ⇒ a re-bake, so it belongs in a format-break bundle.
2. **Ground-reference the flight arena** when altitude is trustworthy. Needs a reliable AGL source the
   aircraft currently does not have.
3. **Normalise every altitude input by the band** so the slot means "fraction of usable vertical band"
   rather than metres. Cheapest, and what the `SPECIFIC_ENERGY` proposal adopts — but it makes the inputs
   agree while the *geometry* still differs, so it mitigates rather than resolves.

⚠️ Worth deciding before the next M1 bake, since option 1 is only free during a format break.

### [041 smoke session, filed 2026-08-13] Portable run review — the renderer is bound to an X display, and that is now a workflow tax

**Operator 2026-08-13**, mid-smoke: *"the current renderer isn't a portable web page — we prob should do
that soon — so i pull the code over to where i can do x display at decent performance."*

**The cost, observed the same day.** Reviewing a run currently requires the *build host* and the *display
host* to be the same machine, or a code push and a rebuild to move between them. During the 041 M1 smoke
that meant: push both repos, pull on the render host, `submodule update`, clean rebuild — to look at a run
that was already sitting complete in S3. The artifact is portable; the viewer is not.

It also cost a debugging cycle. A renderer segfault could not be reproduced on the training host (only
software-GL `xvfb` was available there), so the crash could not be attributed to code versus display path
without moving machines. A viewer that runs anywhere would have made that a one-minute question.

**Shape, roughly.** The renderer is VTK/X11/GPU-bound. A browser-based viewer reading the same dmp — via a
small exporter, or a WASM/three.js front end — decouples "where the run was produced" from "where it is
looked at", and makes a run shareable rather than reproducible-on-request.

⚠️ **Do not scope this as a port of the current renderer.** It has accumulated a lot of surface (playback,
FOV pyramids, beacon trails, per-tick HUD, xiao-log overlay, tracker POV). The useful first version is the
*review* subset — trajectory, target, score/streak over time — not feature parity. Deciding which subset
is the actual work.

**Adjacent, already filed**: the T024 entry below ("make 'is every renderer surface on the same tick?'
ANALYTIC instead of visual") points the same direction — several things currently answered by *looking*
should be answered by *reading numbers*, which shrinks what a viewer has to do at all.

**Not 041.** No dependency either way; 041's reads are CSV-and-metrics driven (`dmp-dump`, Study A), and
none of them need the 3D view.

### [041 T036 discussion, filed 2026-08-10] Standing direction — PRUNE the complexity we are not going to use

**Operator 2026-08-10**, alongside the T036 reframing: *"we just don't need compat because if things get
better with our additional complexity we keep it — gradually pruning out stuff we're likely not going to
use (variations ramp is a potential)."*

Not a task, a **standing direction**: 041's clean-slate rule (no compat, no shims) has a corollary that has
not been acted on — complexity that was added speculatively and never earned its keep should be *removed*,
not merely tolerated. Every carried-but-unused mechanism is search space, config surface, and one more
thing a reader has to model.

**Named candidate: the variation RAMP.** Distinguish carefully — per-scenario *variations* are load-bearing
(034 US4 craft, 040 US6 camera). It is the **ramp** — the gradual per-generation escalation of variation
magnitude — that is the suspect. Evidence already on file that it costs more than it returns:

- Late-run training fitness includes variation-ramp pressure, so cross-run and ablation comparisons must use
  a fixed eval to be meaningful at all ([[project_late_run_fitness_interpretation]]). That is a permanent tax
  on every comparison the project makes.
- `rampSc` threads through the objective, the dmp, `dmp_dump`, the renderer and the analytics as a column
  that mostly reads 1.0.

**Before removing**: confirm against a run whether the ramp measurably helps early convergence, since that
was its original justification. If it does not, deleting it simplifies the objective, the recorded schema
and every downstream reader at once. Other pruning candidates should be added to this entry as they are
identified rather than filed separately.

### [041 T024, filed 2026-08-10] Make "is every renderer surface on the same tick?" ANALYTIC instead of visual

**Operator 2026-08-10**: *"is tough objectively to see if the hud, display, clock, controls, streak are all
on exactly the same entry — but we can dig later and make it analytic."*

**Why this is live.** 041 T024 fixed a real one-tick lead in the camera HUD: the code derived an index by
walking the **state** timestamps and then used it directly to index the **camera** list, while
`cams[j] ↔ states[j + 1]`. The same file documented the true relationship forty lines lower, in the `mountQ`
block, which compensated correctly — so the file contained both the true statement and the false one, and
the code followed the false one. At 20 Hz continuous playback that is 50 ms and invisible; stepping tick by
tick, the HUD moved before the aircraft did.

The fix is verified only by eye, which is the problem. It is also the FOURTH instance of this bug class
found in 041 (objective target read, `prediction_score`, `dmp_dump` target pairing, renderer HUD) — every
one a series starting one tick later than the states, every one invisible in continuous operation.

**The actual defect is structural**: each display surface derives its own index from `currentTime`
independently — HUD, tape/aircraft geometry, stopwatch tick readout (`currentTime / tickSec`), the playback
controls, and the streak/telemetry overlays. There is no single answer to "which tick is on screen", so
there is nothing to be right or wrong against.

**Shape of the fix** (not designed, just scoped):

1. Resolve the playback tick **once** per frame — one `struct PlaybackCursor { int tick; size_t stateIdx;
   size_t camIdx; gp_scalar time; }` — and have every surface read it instead of re-deriving. That alone
   makes disagreement unrepresentable, the same move the grouped record made for the recorded data.
2. Make it **checkable**: a debug key that prints each surface's resolved index for the current frame, and
   /or a headless test that drives playback across a synthetic dmp whose per-tick values are distinguishable
   (tick number encoded in position, span, and streak) and asserts every surface reports the same tick.
   The synthetic-fixture trick is already proven in `tracker_dmp_roundtrip_tests.cc`.
3. Worth including in the sweep: the stopwatch's `currentTime / tick_s + 0.5` rounding, which is a THIRD
   independent derivation and can disagree with both index paths at a boundary.

Deferred from 041 deliberately: the T024 fix is correct and the feature's remaining work is training, not
rendering. This is a tooling-confidence item, best done when the renderer is next opened.

### [041 US1 implement, filed 2026-08-10] Reorganise `EvalResults` BY TIME — stop having independent lists to synchronise at all

**Operator framing, 2026-08-10**: *"try not to sync independent lists — rather we refactor the whole thing
by time. Big ripple effect for later on."* That is the actual target, and it is deliberately larger than
what 041 does.

**What 041 did, and where it stopped.** US1 replaced the per-**tick** parallel lists with a grouped record —
`tickList[i][k] = {state, cameraView, targetSample}` plus a separately-named pre-loop initial state — which
retires the offset bug class on that axis by construction (the `stepIndex - 1` clamp is deleted, not
relocated). It did **not** touch the per-**scenario** axis, where `EvalResults` still carries eight
collections indexed by the same `i`: `crashReasonList`, `pathList`, `aircraftStateList`, `scenarioList`,
`debugSamples`, `physicsTrace`, `arenaEgressCount`, `hullStrikeCount`.

**Why it stopped there** (recorded so the decision is not re-litigated as an oversight): grouping the
scenario axis is strictly larger than the change 041 was already taking, and it would have landed in the
**same commit as the M1 bake's schema** — the one commit 041 cannot afford to get wrong (FR-005, one
contract break, one owed rebake).

**What the follow-on should actually do.** Not "group the scenario axis too" — make **time the organising
principle** so there is no set of independent series to keep in step. Concretely, the things that make the
current shape fragile:

- The eight scenario-axis lists are only safe because they are appended **in lockstep in one place**
  (`inputdev_autoc.cpp:1030-1054`). Nothing enforces that; a future producer that appends to seven of eight
  compiles fine.
- `physicsTrace` and `debugSamples` are appended only `if (evalData.isEliteReeval)`, so on a non-elite dmp
  they are **empty while the others are full**. Every consumer bounds-checks today; nothing makes it
  mandatory.
- `physicsTrace` is worse than offset — it is a **different rate** (200 Hz FDM substeps vs 20 Hz control
  ticks) living in a struct whose other members are per-tick, with a timestamp that only advances per
  control tick. 041 dealt with this by joining on recorded time in the one consumer (`dmp-dump --physics`);
  a time-organised structure would make the rate difference explicit instead of implicit.
- `ScenarioMetadata` serves **two lifetimes** in one struct — `EvalResults::scenario` (per-eval RPC) and
  `EvalResults::scenarioList` (persisted). This shape cost a launch on 2026-08-02.

**Ripple** — this is a dmp schema change plus every reader (`dmp_dump`, `renderer`, `tracker_dmp_inspect`,
`source_dmp_loader`, the analytics CSV consumers), so it wants its own baseline moment and its own owed
rebake, exactly as 041's did. Full evidence and the per-class classification:
[041 index-coupling-inventory.md](041-m2-depth/index-coupling-inventory.md).

### [041 camera-model pass, filed 2026-08-10] The FOV / topology outcome space — 041's predictor verdict is an input to it

Not a deferral so much as the **decision frame** the camera items below sit inside. Operator 2026-08-10: these
are *all* live outcomes, and which one lands depends on how the photon budget and the predictor actually read.

| outcome | when it wins | cost |
|---|---|---|
| **~90° single camera** | 120° is marginal on photon budget **and** the predictor can carry the extra blind time | smallest, cheapest optic; leans hardest on 041's predictor result |
| **120° single camera** (current baseline) | budget holds at 120° and the predictor is at best neutral | status quo; V = 75° per FR-029 |
| **~270° from several cameras** | nothing narrower closes the geometry — *"if we just can't get there without, so be it"* | multiple cameras, registration problem, mass/power, inter-camera alignment |

Two couplings that make this a real trade rather than a preference:

- **Narrowing buys range quadratically** (background-limited SNR ∝ 1/FOV²) and costs blind time. Blind-time
  budget ∝ √(half-field), so the predictor is the thing that pays for narrowing — **a working predictor is what
  makes 90° affordable, and a dead one forces the field wider.**
- **Training is the cheap side** ([camera-era-knobs.md](031-beacon-camera/camera-era-knobs.md) knob 6): FOV
  alternatives can be trained and compared in sim before glass is bought. The optics decision should be *made*
  against a trained policy, not assumed and then trained around.

**This is why 041's predictor go/no-go and its measured blind-gap distribution are hardware-purchase-relevant**
(1.8 mm vs 2.x mm), and why both must be recorded with their evidence rather than as a verdict alone.

### [041 camera-model pass, filed 2026-08-10] Birded two-camera pair — deferred, and the real cost is alignment variation

041 keeps `CameraCount = 1`. The [031 handoff](031-beacon-camera/handoff-041-camera-model.md) asked for the
bird-pair-vs-single-fisheye fork to be **compared in training**; deferred, for reasons that got stronger as the
numbers firmed up:

- **The handoff softened its own case.** The single-fisheye signal penalty narrowed from ×6.5 (rectilinear
  1.1 mm) to **×2.2** once commodity 1.7–1.8 mm F/2.0 IR-corrected fisheyes entered the picture
  ([camera-era-knobs.md](031-beacon-camera/camera-era-knobs.md) knob 6 refinement). And the fork was
  conditioned on *"if the link budget reads marginal"* — with bright-day post-correlation SNR pencilling to
  100–110 m class at 4×4 defocus, it does not.
- **The cost the handoff did not price (operator 2026-08-10): inter-camera alignment and calibration
  variation.** A two-camera rig adds a *relative* pose error between the cameras on top of the per-scenario
  mount misalignment 040 already models. That is a new variation class, not a doubling of an existing one, and
  it is exactly the axis the camera PRNG slot was scoped for (mount-alignment 6-DOF first). Training a policy
  against an uncalibrated pair is a materially harder problem than training against one uncalibrated camera.
- **Input-vector cost**: the beacon block (36 slots) roughly doubles; the multi-camera *interface* exists from
  030 FR-003b but has never been exercised.

**What the pair would buy** (unchanged, and still real): ~120–125° combined H from 2×72° splayed ±26°, a ~20°
central overlap giving **parallax ranging** (disparity = baseline/r — 10 px @20 m, 4 px @50 m, 2 px @100 m:
weak far, strong exactly where the endgame is), doubled photon budget in the overlap, and cross-validated code
locks. Hardware note: one CSI port per Pi Zero 2 W ⇒ two Zeros (11 g each) or a Pi 5.

**The registration problem may itself want a NN (operator 2026-08-10)** — and this reframes the cost above
rather than just adding to it. Cross-camera auto-correlation ("do these two blobs are the same beacon, and at
what disparity") plus the shifts/warps needed to bring two uncalibrated views into a common frame is plausibly
**a learned function, not a calibration constant** — a small network in the perception front end that outputs
the registration transform.

Two consequences, in tension, and both should be stated when this unparks:

- **It absorbs the cost.** If the registration net is *trained against* alignment variation, then uncalibrated
  mounting stops being a tax and becomes the thing the net is robust to — which inverts the "new variation
  class" objection above. That is the operator's point and it is a good one.
- **It moves the architecture.** A learned registration stage sits **inside the perception front end**, which
  is the territory of the *"Parallel perception-front-end — camera pixels → (x, y, CEP)"* item further down this
  file, not of the control network. The clean interface (front end emits `(x, y, CEP)`; control NN consumes it)
  survives — but the front end grows a trained component, and the "photons in, control out" story gains a
  second learned stage with its own training data requirements (real footage, or a sim that models two
  uncalibrated views faithfully enough to train against).

**"Something for later"** — explicitly not scheduled.

**Trigger**: static range testing says the single wide optic is marginal, OR the 041 predictor verdict says a
narrow field is untenable, OR parallax ranging becomes load-bearing for the endgame. Pairs with the camera PRNG
slot item (alignment variation is the shared prerequisite) and with the perception-front-end item.

### [041 camera-model pass, filed 2026-08-10] On-the-fly camera mode switching — close-and-bright goes centre-bore

The 453 fps mode's crop-vs-bin geometry may make the *effective* field two-regime: if it is a centre crop,
tracked-state FOV is ~20°×15° while acquisition FOV is the full field
([031 handoff](031-beacon-camera/handoff-041-camera-model.md)).

**Operator framing 2026-08-10, sharper than the handoff's**: the interesting version is not
acquisition-vs-tracked, it is **target-state-driven** — in tracker mode, *when the target is close and bright,
go centre-bore*; stay wide otherwise. Close + bright is exactly when you can afford a narrow field and most
want the angular resolution, and it is a condition the policy can already perceive (range proxy + signal
quality are both in the input vector).

**Shape decided (operator 2026-08-10): the mode is an NN OUTPUT knob**, not a front-end rule. That makes it a
control problem, and the two interesting parts are consequences of actuating it:

1. **Transition lag.** A crop change plus a code relock is **at least the ≈155 ms warm-relock floor**, probably
   more. So the policy must *anticipate* — command the switch before it needs the narrow field — which is a
   harder learning problem than reacting. Lag magnitude is the first thing to measure.
2. **Mode state as a feedback input.** The net needs to know which mode it is in, and plausibly how far through
   a transition it is. That is the **same wiring shape 041 builds for the predictor innovation** (FR-025c–f:
   an output whose consequence is fed back as an input next tick, computed in the stepper, no output-layer
   recurrence). If 041 lands that pattern, this item inherits a working template rather than inventing one —
   worth sequencing after 041 for that reason alone.

Remaining open: how to represent the two-regime field in the sim cheaply; whether the knob is binary or a
continuous zoom; whether a mis-timed switch (narrow field commanded while the target is still wide) should be
punished by the objective or left to be its own consequence.

**Trigger**: the A8-2 arrival measurement that reads the actual 453 fps mode geometry from registers (crop vs
skip vs bin) — until then the premise is unverified. Filed as **future research**, not scheduled work.

### [041 clarify, filed 2026-08-07] The scoring envelope is position-only — should "in streak" also require the target to be VISIBLE?

**The defect.** `stepPoints` (and therefore streak credit) is computed from **relative position alone** — the
along/lateral decomposition against the trail rabbit. Nothing tests whether the chase can actually *see* the
target. So a chase can earn tracking credit while pointed the wrong way. The clean instance is a **head-on
crossing**: at the crossing instant the chase is geometrically inside the scoring cone while the target sits
outside any plausible field of view.

**Magnitude is small** — roughly one tick per crossing (operator 2026-08-07). But the *definition* is wrong,
and this project's record on small-but-wrong definitions is bad: a 28% trail-distance error survived four
features because it was invisible in recorded data.

**Why it was pulled out of 041 rather than fixed there.** The question *"can you be in streak and not
visible?"* opens a design tree, not a one-line fix:

1. **Gate the score, or only the streak?** Gating `stepPoints` is one definition in one place, and the streak
   follows automatically since it tests `stepPoints`. Gating only the streak has a smaller blast radius but
   keeps paying base points for blind position — the same defect in smaller print.
2. **A hard gate punishes every short excursion with a zero.** That is harsh *precisely* in the regime that
   narrowing the field of view would create more of, and it plausibly pushes the controller back toward the
   wide standoff that already generalizes fine while tight tracking does not (040 T085: inside-5 m halves,
   15.3% → 8.4%, on novel geometry). Making the objective *more* punishing at close range is the wrong
   direction if standoff is already the failure mode.
3. **A grace window fixes (2) but adds a parameter** — and an added coefficient is exactly what
   [feedback_clear_objectives_not_tuning] warns against. If a grace window is used, its length should be
   derived from the measured blind-gap distribution (041 Study B produces one), not chosen.
4. **Hysteresis may be required.** A flag that chatters at the field-of-view boundary resets the
   envelope-duration accumulator repeatedly, which is worse than either steady state.
5. **M1 has no perception at all**, so it needs a **geometric FOV proxy** — target within a forward cone about
   the chase body axis, half-angle matched to the modelled camera. Without it M1 and M2 optimize *different*
   tasks, which undermines the M1→M2 source relationship the whole two-stage architecture rests on.
6. **It is an OBJECTIVE change**, so it needs a baseline moment — it should ride a rebake (as 041's contract
   bundle did), never land between a run and its comparator.

**Where 041 leaves it**: known, written down, and deliberately unaddressed. 041's `IN_ENVELOPE` input will
assert "in envelope" for ~one tick per crossing while the controller cannot see the target. Recorded as an
edge case in [041 spec.md](041-m2-depth/spec.md).

**Interaction that decides the timing**: the tradeoff in (2) *sharpens as the field of view narrows*. If the
041 predictor work clears its go/no-go and a 120° → 90° reduction becomes real, this item should be designed
**together with** that change rather than before it — the right gating rule depends on how often and how long
the target actually leaves frame.

**Trigger**: the next M1/M2 rebake moment (an objective change needs one), **or** the field-of-view-narrowing
feature — whichever comes first. Pairs with 041's envelope-input work and with the blind-gap distribution 041
produces.

---

## 042 deferrals & Camera Receiver Roadmap (`048` → `049`, updated 2026-12-21)

### [042 closeout, queued for `048` · Primary Goal] Fixed-Camera Ground-to-Air Tracking out to 100 m + Real-Flight-Track Simulation Lab

**Primary field objective:** Tripod-mounted `beaconpi5` camera (looking primarily skyward — intentionally
cleaner `0.0 ADU` backdrop through the 850 nm bandpass) tracking real flight hardware carrying 300 mA
Code A + Code B emitters as the aircraft flies in and out of FOV. Goal: **measured, predictable cold/warm
acquisition and tracking out to 100 m** (honest envelope, relock distribution, bearing residual).

**Core deliverables for `048`:**
1. **Real-flight-track simulation & injection research (`T045`):** Build a deterministic synthetic beacon
   injector driven by **actual `046`/`047` M1/M2 flight tracks** (both fixed-camera target trajectories
   AND moving-chase ego-motion + background motion) composited onto real recorded outdoor `.bcnr` clips
   (`sunpan.bcnr`, `rng71ft_sweep.bcnr`, `pend5.bcnr`). Use it to systematically compare acquisition &
   tracking filters (event-differential, sync-first matched filter, many-candidate beam-TBD / particle
   filters) with exact ground truth AND export empirical **L1–L4 curves** (`rate_knee`, `rate_max`,
   `terrain_penalty_db`, `detection_range_m`, `cold_acq_ms`) directly back into `autoc` M2 `REALISTIC`
   training.
2. **Receiver core upgrades (`src/core/`):**
   - Always-on dual-code acquisition (`engine.c`: remove hardcoded Code B `1u` and `if (!have_confirmed)`
     lockout so Code A + Code B acquire and track simultaneously).
   - Receiver-global phase sync-first & many-candidate differential/event acquisition (`T081`, `T050`
     cold/fast remainder; eliminates the 31× redundant phase search in `trail.c` and replaces raw-brightness
     `mx` nomination with temporal differential / spatial high-pass).
   - Weak-track scale-ladder separation (`T084`: decouple `cep`-lost from `q`-weak so 100 m weak tracks
     do not widen and pull in `√k` background noise).
   - Acquisition unit tests (`T052` `test_acquire.c`) + regression wrapper (`T068`).
3. **Tabletop & fixed-tripod verification:**
   - Weak-SNR `'P'` attenuator ladder (emulating 15 → 100 m flux), deliberate mirror-reflection test
     (`T055`), checkerboard lens calibration (`T075`), Code A arrival + two-code near-far (`T054`/`T057`).
   - Outdoor tripod ground-to-air sorties with real flight craft (300 mA emitters) crossing in/out of FOV
     out to 100 m; thermal/throttle sidecar logging (item below).

### [042 closeout, queued for `049` · Wave 2] Moving-Camera Quad Flight, IMU/AHRS Ego-Motion Derotation & Sunlit Terrain Clutter

**Objective:** Carry the `beaconpi5` camera on a moving quad tracking a fixed ground beacon (and then a
moving airborne target) — the much harder regime dominated by **sunlit grass/foliage IR reflection** and
**continuous camera ego-motion** (`3,635` events/frame measured outdoors vs `37` for the sun).

**Core deliverables for `049`:**
1. **IMU/AHRS ego-motion feed-forward derotation (`T071`):** Warp/register prior frame(s) from known
   chase `(p, q, r)` angular rates before temporal differencing so static terrain/foliage cancels by
   construction (also handles featureless sky where visual registration has no texture).
2. **Outdoor clutter promotion bar (`T085`) & local noise-floor thresholding:** Prevent high-contrast
   moving person/foliage edges from transiently promoting at `q_lock = 0.55`; track noise floor locally
   (sky half vs ground half simultaneously) rather than globally.
3. **3-rung moving-camera field matrix (`T079`):** Treeline-arc driveway fixture → moving quad / fixed
   ground beacon → both moving (with logged IMU/AHRS + GPS/RTK truth), plus 940 nm vs 850 nm A/B
   evaluation against sunlit grass/foliage if range requires it.
4. **Deferred until proven necessary by profiling:** async acquire thread (`T053`), NEON `mac_i16`
   (`T073`), WSL2 cross-build verification (`T069`), constant-speed loop (`T078`, superseded by real-track
   injector + pendulum + quad).

### [042 bring-up, filed 2026-08-20] Thermal-event sensing + logging on the flight hosts — REQUIRED before outdoor/flight use

The Pi 5 throttles unforgivingly and the flight article will sit in an enclosure, in the sun, doing
sustained 100+ MB/s NVMe writes with a DRAM-less SN7100S (a known hot-runner) and a camera pipeline whose
deadline miss rate (§11.1) is exactly the thing throttling silently destroys. Bench bring-up 2026-08-20
started at 40 °C with the active cooler in free air — the best case this hardware will ever see.

**What to build** (small; belongs with T062's deadline instrumentation in `beacon_trackd`, or a sidecar):
1. **Sample at ~1 Hz**: SoC temp (`/sys/class/thermal` / `vcgencmd measure_temp`), NVMe temp
   (`nvme smart-log` / hwmon), and **`vcgencmd get_throttled`** — the load-bearing one: its STICKY bits
   distinguish "under-voltage occurred", "freq-capped occurred", "throttled occurred" since boot, so a
   transient event survives until read.
2. **Log alongside the record stream** (timestamped file next to the recording, not inside the versioned
   record — no schema change), so post-flight analysis can correlate thermal events with deadline_margin
   dips and frame gaps.
3. **Alert on state change** — a throttle bit flipping mid-sortie should be loud in the trackd stderr /
   telemetry, not discovered post-hoc.
4. Field data informs the enclosure/airflow design for the flight pod (spec §16.5's power section already
   flags the Pi 5's undervolt sensitivity; heat is its twin).

**Why filed rather than done now**: bench Phases 3-5 (camera move, A/B gate, high-fps evening) come
first; thermal logging matters the moment sustained outdoor runs start — build it before the first
parking-lot session, not after the first mystery brownout.

---

## 040 deferrals

### [040 wrap, filed 2026-08-06] t1′ — the attributable camera-variation delta (LOW priority, probably not worth it)

The one experiment 040 could not run cleanly. `68f64ab` corrected the M2 objective's one-tick target
offset **between** t1 (no camera variation) and t4 (±10°), so the t1↔t4 training-curve delta mixes a
perception-robustness change with a change in the definition of the task. t1′ — variation off, current
code, 800 gens — would isolate it. Cost ≈53 h of bake.

**Why it is probably not worth running**: T085 already answered the question a different way. On 49
novel scenarios under one binary and one objective, t4 and t1 came out **indistinguishable** (0.7% on
fitness, same crash scenarios, differences ≤10% pointing both directions). That is a head-to-head with
weights as the only variable, which is exactly what t1′ was meant to supply. Run it only if a future
result makes the camera-variation cost load-bearing.

### [040 wrap, filed 2026-08-06] A baseline's WEIGHTS expire when the dmp schema moves — decide what we do about it

Found closing T085. The 038-t9 elite — the M2 baseline every 040 number is quoted against — **cannot be
loaded by a 040 binary**: `nnextractor` dies with `vector::_M_default_append`, a cereal schema
mismatch. 040 grew the dmp schema, and by standing policy we do not version it
([[feedback_no_cereal_versioning]], and that policy is right — backward compat on a research schema is
a tax with no payer).

The policy is not the problem; the **unstated consequence** is. `retain=keep` on a milestone dmp reads
as "this baseline is preserved", and it is not: what is preserved is a blob that only its own build can
open. In practice a pinned baseline survives as *logged numbers*, never as a controller you can re-fly.
That silently downgrades every "vs the prior baseline" claim from a head-to-head to a metric
comparison, which is what happened to 040.

Options, cheapest first — **this is a decision to make, not obviously work to do**:
1. **Write it down and move on.** Amend Principle VIII so `retain=keep` states the guarantee honestly
   ("numbers survive, weights do not travel across schema changes"). Zero cost.
2. **Pin the weight file, not the dmp.** `nn_weights*.dat` is NN01, a stable format that predates and
   outlives the EvalResults schema. Archiving the ~11 KB weights next to a milestone dmp would have
   preserved t9 completely. Nearly free, and it is the option that actually buys the capability.
3. Version the dmp schema. Rejected before, still rejected.

Trigger: any feature that wants a true elite-vs-elite comparison across a schema boundary. 041 will, if
it re-baselines M1.

### [040 wrap, filed 2026-08-06] Novel-geometry eval source — pin it and reuse it, or it is not a comparator

T085 generated `autoc-eval · autoc-9223370250819561192-2026-08-06T16:53:34.615Z/` (7 random paths × 7
winds, flown by the pinned M1, 49/49 complete) and it needs `retain=keep`, because a regenerated source
is a *different* 49 scenarios and cross-run generalization numbers stop being comparable. Same applies
to the 038 t10 source, which is already pinned. **Two pinned novel sets now exist** — using both is the
cheap way to tell a real generalization difference from a 49-scenario sampling artefact.

---

## 039 deferrals

### [039 wrap — GATED on n>1 flight articles, set 2026-07-13] Pitch marginal-stability levers — choose after the next articles fly

First 20 Hz flight (wrap.md §3): the flight article is ~neutral CG; pitch oscillation under NN
control is **closed-loop plant sensitivity, not command roughness** — pitch-rate RMS by regime:
INAV acro untuned PID 24 °/s ("on a rail" at launch), pilot MANUAL 50 ("on edge"), NN-direct 141
(NN spans run `MANUAL|MSPRCOVERRIDE` — raw surfaces, no inner loop). Command-domain per-axis
reports (t5-class dCtrl) are blind to this by construction; the NN's pitch commands were the calm
axis. **Operator decision 2026-07-13: NO sim recalibration from this n=1 airframe** — the towed
streamer alone is a large effect; new flight articles are being built.

Levers to choose among when n>1 (not exclusive):
- **Forward CG ballast** on the article (hardware, cheapest, restores the static margin the sim
  plant already has).
- **Sim match**: reduce hb1_streamer static margin / pitch damping (Cm_alpha/Cm_q class) to the
  measured article; acceptance test = reproduce ~141 °/s pitch RMS vs ~95 roll replaying the
  recorded 20 Hz command stream (`flight-results/flight-20260713`, `specs/039-…/flight_report.py`).
- **Static-margin craft-variation axis** (034-style static-per-scenario) — trains robustness
  across CG placement instead of tuning to one article.
- **Architectural**: NN over INAV's rate loop (acro+override instead of manual+override) — the
  untuned PID already damps this plant to 24 °/s. Changes the action space (setpoints, not
  surfaces); sim must match; a feature of its own, NOT a tweak.

Related standing data from the same flight: routine ±7–8 g z-loads (peak +9.6 g in acro recovery
outside spans) + throttle 86% saturated → energy/smoothness objective (035-line) material.

**Data point 2 (flight 2026-07-20, `flight-results/flight-20260720/`)**: same config except the
tail boom re-seated (it had slid ~3/4" aft on broken dowel ends → 07-13 flew with CG further aft
than intended). Cleanest possible A/B: the NN's pitch command stream was statistically identical
across both flights (⟨|u|⟩ 0.374/0.376, dCtrl 0.315/0.313). Path-matched (paths 0/2/3) NN-direct
pitch-rate RMS 138.6 → 128.6 °/s (−7%), pitch/roll ratio 1.39 → 1.25 (−10%, the wind-resistant
number — roll went UP on ~8% hotter roll commands). Acro-PID floor unchanged (~28–37 °/s), so the
plant still rings at ~4.5× damped baseline. Read: aft-CG explains maybe a quarter of the excess
pitch motion, NOT the root cause; the too-steep wing leading edge on this article (known pitch
destabilizer on prior craft) + streamer remain in the confound pool. Reinforces waiting for the
new articles. Also: **new load record +11.2 g / −8.4 g** (span 2) on identical policy — loads
creeping up flight-over-flight; inspect airframe between flights.

### [040-fed, filed 2026-07-28] FDM propeller is the wrong part — 5.0×4.5 modelled vs 5.5×4 flown; fix only as part of a re-tune

Found during the 040 Stage-A airframe-fidelity check
([airframe-fidelity.md](040-camera-redo/airframe-fidelity.md), T004). **Everything else agrees** — mass
(0.515 vs 520 g), span and chord (exact), wing area — so this is the sole plant-affecting discrepancy.

| | modelled | flown |
|---|---|---|
| `crrcsim/models/hb1_streamer.xml` `<propeller D H>` | **0.127 / 0.114 m** (5.0 × 4.5) | **0.1397 / 0.1016 m** (5.5 × 4) |
| Δ | — | **+10% diameter, +21% disc area, −11% pitch** |

The modelled value is the airframe vendor's *stock recommended* prop; the flown one is the Master Airscrew
GF 5.5×4 confirmed by photo (Windsor Propeller). Both are legitimate — they are simply different props.

**⚠️ Do NOT fix this in isolation.** `hb1_streamer.xml` is a **stability-derivative model tuned against
observed flight** across 021/023 *with these propeller values already in place* — `Cl_da` alone was revised
four times to match measured roll rates. Whatever thrust error the wrong prop introduced has been silently
absorbed by the tuning. Correcting `D`/`H` alone would break that fit and could make the model **less**
faithful, not more. It is only meaningful as part of a re-tune against flight data.

**Home**: the flight-model fidelity re-tune — the same work as the pitch marginal-stability levers above,
which is already gated on **n>1 flight articles**. Pairs naturally with the deferred "less pitch
aggressiveness" direction (operator 2026-07-28) and with the static-margin craft-variation axis.

**Also worth carrying**: eCalc's wing-area entry of 17.42 dm² (270 in²) implies a ~9″ mean chord against a
measured 7″; the simulator's 0.136 m² is correct. That is a third-party data-entry error, and it
contaminates the **airspeed** axis of any eCalc partial-load table — fit throttle→RPM, never airspeed→RPM.

**Trigger**: the flight-model re-tune feature (n>1 articles), or any 040-successor that changes the plant
and must therefore rebake M1 anyway.

### [039 — BACKLOG, set 2026-07-10] Redefine flight boundaries generally for open flying — not the training cylinder

**Operator (during the 039 arena-placement clarifications)**: the training cylinder (R=80 m, ±K
band, engage-centered) is a *training construct* the 039 firmware carries only so the 038 NN's
arena inputs mean what they meant in training — its limits are **safety-only** this phase, and 039
deliberately dropped even the min-elevation clamp (arm-too-low = operator error). Once we get to
**open flying** (beyond the park test field; M2-era chasing of a real target), the boundary concept
needs a general redefinition, NOT an extrapolation of the training cylinder:

- **Geofence based on where we fly, not where we arm/engage** (the 039 spec's out-of-scope note) —
  a boundary owned by the operation/airspace, decoupled from the NN's per-engage arena inputs.
- Open questions to scope then: boundary shape/representation (cylinder vs polygon vs
  terrain/altitude-aware), who enforces it (NN input pressure vs supervisor/failsafe layer vs
  both), how the NN's trained arena-input semantics map onto an operational geofence (retrain with
  geofence-shaped inputs vs translate at the input boundary), and the altitude reference
  (arm-relative vs AGL/MSL — the 039 park≈sea-level shortcut won't survive terrain).
- **Trigger**: first open-flying / real-target-chase planning (M2 flight era), or any flight site
  where the engage-centered ±K construct stops matching the airspace we're allowed to use.
- Links: 039 spec Clarifications (arena vertical rule, 2026-07-10) + Out of Scope (geofence note);
  camera/M2 040 items below.

---

## 039 leftovers → 040 candidates (post-wrap triage 2026-07-27)

### [040 scope note — operator 2026-07-27] 040 likely SPLITS: enhanced simulation + additional M1 flight tests, while 031 gates the camera redo

Operator direction at the 039 ledger reconciliation: **040 is likely to split** rather than go straight at
the camera redo —
1. **Enhanced simulation** — the reopened sim-fidelity thread: does the sim latency model
   (`COMPUTE_LATENCY` 30 ms + servo v2) match measured 20 Hz hardware reality; amend + retrain or not
   (the analytical core 039's T022 memo never assembled; T024 holds the amend+retrain playbook). Absorbs
   [project_sim_latency] ("amend sim latency model + retrain M1; gates the deferred local-IMU / FR-006").
2. **Additional M1 flight tests** — more flights/articles on the standing v3 log + correlate tooling;
   builds the **n>1 articles** dataset that gates the 039 pitch levers (see "pitch levers" below/in wrap),
   and keeps sim-real in the loop per [project_038_regression_gate]. Per-flight clock-anchor fit remains
   required practice.
3. Meanwhile **031's 1-pixel flight tests** verify emitter/sensor RANGES in the field — the [040 — camera
   redo] items (perception front-end + representation, further down this file) **wait on those results**
   before committing to a camera spec.

### [039 leftover] 460800 baud-raise experiment (unexercised latency lever)

039 T021 was never run — 115200 proved sufficient in flight (zero overruns, 1339 engaged ticks), so the
baud raise is an **unexercised latency lever (D7: latency, not bandwidth), not a disproven one**. Cheap
bench experiment (`xiao/src/msplink.cpp:342` + INAV side) whenever pipeline latency becomes the binding
concern — natural companion to the enhanced-simulation latency work above.

## 038 deferrals

### [038 US3 follow-on — PULLED FORWARD from 040, likely next step 2026-07-07] Spherical/equidistant projection so `span` (|gap|) means one thing everywhere on the display

Surfaced by the t6 US3 predictor run (2026-07-07). The predictor forward-models the direct observable
`beacon_pair_span`, but today's **rectilinear** sim projection (`screen = tan θ / tan(fov/2)`) makes the
same angular wingspan read **wider toward the frame edge** — so `|gap|` depends on *where the target lands
on screen*, an ego-pointing contamination in the very quantity we predict. **Direction (operator)**: switch
the sim to a **spherical/equidistant** projection (`screen ∝ θ`) applied to **all** coordinates so `|gap|`
is a clean, position-invariant angular quantity wherever the target sits; then model the *actual* chosen
lens's projection once hardware is picked. This is an **objective-clarity** move (make the predicted signal
mean one thing), not tuning — see [feedback_clear_objectives_not_tuning].

- **Why now / next**: it directly sharpens the US3 forward-model (removes ego-contamination from `span`
  before asking the net to anticipate it) and is the operator's leading candidate for the step after t6.
- **Full rationale**: recorded once at [040 — camera redo / research] **Question 3** below (pulled forward
  here) and in [specs/038-accurate-m2/outcome.md](038-accurate-m2/outcome.md) → "US3 predictor — design
  rationale".
- **Implementation scoped (2026-07-09 recon — CHEAPER than first thought)**:
  - **Blast radius correction**: NO M1 source rebake and NO format/schema break. Camera projection runs
    CHASE-side at M2 train time (`TrackerStepper` → `projectBeacon`); the M1 source dmp records world-frame
    trajectories only. `BeaconObservation` fields, input count (58), dmp schema all unchanged — this is a
    pure semantic change of one function. Old M2 elites are invalid vs the new NDC (retrain = the next run
    anyway); cross-projection comparability breaks, as expected.
  - **Math (true equidistant / f-theta)** in `projectBeacon` (`src/eval/camera_projection.cc:166-182`):
    replace `u = y/x, v = z/x` + `fovHalfTan` normalization with θ = atan2(√(y²+z²), x),
    image-plane direction (y,z)/√(y²+z²), `screen_x = θ·dir_y/(fov_h/2 rad)`, `screen_y = θ·dir_z/(fov_v/2
    rad)`; clip |screen|>1; keep the x≤0 early-out (also guards the θ→π degenerate direction) + add a
    √(y²+z²)<eps center guard (→ 0,0). CEP edge factor + int8 quantization operate on NDC — unchanged.
  - **Anchor tests survive**: FOV-edge geometries map to ±1 in BOTH projections by construction (e.g. the
    existing `tan(60°)` edge test: equidistant gives 60°/60° = 1.0 too), center stays 0 — only mid-field
    values move (30° off-axis: 0.333 rectilinear → 0.500 equidistant). Add NEW tests: mid-angle = angular
    ratio, and the span-invariance property (same angular gap center vs off-axis ⇒ ≈same NDC span).
  - **Residual anisotropy to document**: per-axis normalization (120°H/90°V) keeps ±1 = FOV edge but makes
    span scale differ H-vs-V by the fixed ratio 60/45 — a KNOWN CONSTANT (tilt-coupled), unlike the
    position-dependent tan-stretch being removed.
- **Trigger**: operator 2026-07-09 — implement immediately after t8 stops (no build while it runs), as the
  t9 config. **DONE 2026-07-09 — baking as t9.**
- **t9 early finding (2026-07-09, gen ~57) + HYBRID fallback design**: t9's evolution near-froze (elite
  unreplaced ~57 gens, pop avg climbing ~5× slower than t8; ALL sensor pipelines verified clean — no
  deg/rad/sign/range error, no NaN, span·dist ≈ 0.98 as equidistant predicts). Mechanistic read: the
  rectilinear tan-stretch we removed was **accidentally a training aid** — NDC gradient at the frame EDGE
  was ~2.3/rad under rect vs a flat 0.955/rad under equidistant, and the first skill every M2 bootstraps is
  keep-in-frame (an edge phenomenon). Removing the ego-contamination also removed the edge alarm.
  **Operator direction (2026-07-09)**: if t9 stays flat → **HYBRID**: x/y perception PLANAR (rectilinear —
  edge amplification is a steering feature, and positions then match the classic planar sensor natively),
  while **span (and the predictor target) goes spherical-only** — compute the true ANGLE between the two
  beacon rays (reconstruct rays from NDC+FOV; great-circle separation), position-invariant AND free of the
  per-axis H/V anisotropy the equidistant NDC span carries. Small delta: revert projectBeacon to rect, swap
  compute_pair_span (+ span_rate + predictor realized-span) to the ray-angle form; same call sites.
  Decision point: t9 @ gen ~150.

### [038 US3 follow-on — IMPLEMENTED + RUNNING as t7, 2026-07-08] Share the M1 source's env/craft seeds with the M2 chase (do the two craft fly the same airspace?)

**STATUS 2026-07-08 — implemented, verified, baking as t7.** Knob `TrackerChaseUseSourceScenarioSeed`
(config.h + `chaseScenarioSeedAt()` at the 3 seed sites in `src/autoc.cc` + loud-fail 1:1 guard; field-count
test 97→98). Chose the **whole-`scenarioSeed` swap** (not per-class): the wind field is seeded worker-side
from `meta.scenarioSeed` (`inputdev_autoc.cpp:618`), so sourcing wind forces whole-seed granularity — which
covers wind/thermal/gust/entry/craft/crash-hull together; NN mutation + camera stay on the M2 seed. Gates
passed: **(a) knob-off bit-identical** — eval reproduced t6 gen344 `-13382.484965` exactly (`NN_EVAL_SAME`);
**(b) seed-sharing** — t7's scenario table == t5 source's, **294/294 seeds bit-identical**, ramp-independent
(pre-scale draws); **(c) t7 determinism** — eval of t7 gen4 elite `NN_EVAL_SAME`. Run: `autoc-038-t7-m2-
shared-env` (`autoc-m2/...9223370253324834099...`, master seed 1783529939, knob=1, same t5 gen800 source as
t6). **Open**: judge t7 vs t6 on fixed-eval competence (does shared airspace lift fitness/depth off t4's
plateau); per-class isolation (e.g. wind-only) is a follow-up needing a worker-side per-class seed override.

**Hypothesis (operator, gen ~318 t6 read):** M2 tracking looks "not too bad given the far more complex path,"
but the source path is the M1 **gen800** trajectory — recorded at ~full variation-ramp (scale mult ≈ 1.0):
strongest wind/gust/thermal + craft + entry. Meanwhile the M2 **chase** draws its *own, independent*
wind/thermal/gust/craft/entry from the fresh M2 seed — so **chase and target are in different air masses and
different airframes.** Since environmental + craft effects are large fractions of craft speed, this mismatch
may be inflating tracking error unphysically (the chase is fighting wind the target never flew, in a
differently-performing craft). **Does it matter? — the whole question.**

**What's already known (partial step 1 done 2026-07-08):**
- All per-scenario variation derives from one `scenarioSeed` → `deriveClassSubSeeds()` → 5 sub-seeds, FROZEN
  slot order **wind / rabbit / entry / craft / camera** (`include/autoc/util/scenario_prng.h:101`). Camera
  slot already reserved (future).
- The **M1 source dmp records `scenarioSeed` per scenario**, and `source_dmp_loader` already loads it into
  `traj.variation` (`src/eval/source_dmp_loader.cc:138`) — but only `windVariantIndex` is consumed today. The
  source's full variation provenance is loaded-but-unused (the "infra set, not used" the operator flagged).
- Today the M2 chase's {wind, entry, craft} come from the **M2** `scenarioSeed`, independent of the source.

**Research steps:**
1. **Examine the seeds available from the M1 dmp** — confirm `scenarioList[i].scenarioSeed` (+ resolved
   craft/entry/wind draws) is present and sufficient to reconstruct the source's wind/thermal/gust/craft
   fields via `deriveClassSubSeeds`. (Mostly done above; verify craft draws + entry are fully recoverable,
   not just the index.)
2. **Determine the plumbing + per-class provenance split.** Which classes should the chase inherit from the
   source vs draw fresh from M2:
   - **wind/thermal/gust** — strongest case to SHARE (same air mass). Derive chase wind sub-seed from the
     *source* `scenarioSeed_M1`.
   - **craft** — debatable: share ⇒ chase ≈ target airframe/performance; fresh ⇒ chase is a different
     aircraft. Operator leans "reconsider" given magnitude. Decide (and make it a knob).
   - **entry** — likely stays M2 (chase's initial *relative* pose in the cone is inherently chase-specific,
     not the target's own entry).
   - **NN mutation + camera(future)** — always the fresh M2 seed (the evolving thing + M2-only perception).
   - **ALSO resolve the magnitude/scale question**: sharing the *seed* isn't enough — the source flew at its
     recorded `variationScale` (~1.0 at gen800), but the M2 chase applies its *own* ramp (≈0 early). To truly
     share the air mass the chase's wind *magnitude* must also match the source's recorded scale, not the M2
     ramp. Decide seed-only vs seed+scale.
   - Identify the exact code point where the M2 worker seeds chase variations from `meta.scenarioSeed`
     (`src/autoc.cc` worker meta assignment ~848–904 / `applyVariationScale`) — that's where the per-class
     source-vs-M2 selection lands.
3. **Do the change as an ini knob** (e.g. `TrackerShareSourceEnvSeed` / per-class flags) so it's an A/B, not
   a fork — then run a **t7 alongside t6 on the same t5 gen800 source**, sharing ON, and compare tracking
   competence (mode_progress: perception / range / blind-streak; per-axis control quality). Determinism +
   replay must hold (`project_variation_design_principles`, `feedback_replay_scope_within_build`).

**Verification (operator requirement 2026-07-08 — "prove the seeds give similar results even under ramp
scaling"):** the seed-sharing is verifiable **ramp-independently**, because `ScenarioMetadata` records every
variation draw at **raw full magnitude, pre-scale** (`include/autoc/rpc/scenario_metadata.h` — "Drawn at full
magnitude per scenarioSeed... per-eval applied magnitude is scaled by `applyVariationScale()`"); `ramp_scale`
only multiplies the APPLIED value worker-side, never the recorded draw. Acceptance test, needs no new tooling:
- `dmp-dump --meta-only` on the **t5 source** and on **t7** both already emit, per scenario, the derived
  `seeds: {wind, rabbit, entry, craft, camera}` sub-seeds + raw `wind_dir_offset_deg` + `ramp_scale`
  (`tools/dmp_dump.cc:374`). With the knob ON, assert **t7's `wind`/`entry`/`craft` sub-seeds == t5's, and
  `wind_dir_offset_deg` == t5's, per matched (path_variant, wind_variant) scenario** — bit-exact, at ANY gen,
  because these are pre-scale. Sub-seed equality ⇒ every downstream draw is identical (pure fn of sub-seed +
  sigmas). (Optionally extend `--meta-only` to also print the raw entry offsets + craft deltas for a
  belt-and-suspenders check, but sub-seed equality is the rigorous primitive.)
- **Ramp story to confirm, not fear**: applied_env = raw_draw × `ramp_scale`. The t5 source was recorded at
  its gen800 `ramp_scale` ≈ 1.0; t7's chase applied env matches the source's **at scale 1.0** (t7's late gens
  / eval) and is a *known fraction* (raw × scale) earlier. Operator accepted this ("scaling is an M2 process
  thing... the final M2 path IS ramp=1"). So: seeds prove identical *fields*; scale is a separate, inspectable
  multiplier — verify both from the one `--meta-only` dump.

**Success = an answer to "does it matter":** t7 (shared airspace) vs t6 (independent) on the fixed-eval
competence comparators. If shared-airspace lifts tracking, it's a source-of-truth fix, not tuning. Pairs
with the spherical-projection item above (both sharpen *what the tracker is actually asked to do*). Files:
`src/autoc.cc` (worker variation seeding), `src/eval/source_dmp_loader.cc`, `src/eval/tracker_stepper.cc`,
`include/autoc/util/config.h` + the tracker inis (new knob).

### [038 follow-on — US3 predictor VERDICT + re-target design, 2026-07-09] Persistence baseline: the current prediction objective is structurally worthless — re-target to blindness-bridging horizons or drop the head

**Finding (t8 data, persistence baseline added to predictor_analysis.py 2026-07-09)**: the "predict
span(t+h)=span(t)" no-change bar sits at **≈0.01 NDC** for all three horizons (+50/100/150 ms) — the head's
error is 0.4–0.7 (~50× worse), AND even a *perfect* head would add ~nothing (persistence is already below
the σ-floor: span barely moves in 150 ms at 20 Hz). Compounding it, `computeSpanPredictionError` CEP-gates
BOTH pair endpoints — **blind gaps are excluded from scoring**, i.e. the objective measures only the regime
where prediction is information-free and skips the one (reacquire-through-blindness, the documented M2
bottleneck) where a forward model would pay. Answer to the operator's keep-the-head question: **not as
posed — structurally cannot provide useful signal.**

- **Re-target design (if kept)**: (1) horizons 0.5–2 s where span/bearing autocorrelation actually decays;
  (2) score across occlusion: pairs (t visible → t+h = reacquisition) — predict reappearance
  bearing/span; persistence collapses there, information content is real, and it aims at the ~8 s
  worst-blind problem; (3) CONSUME the forecast (feed aux outputs back as inputs / into the streak-proxy) —
  t6 proved passive tie-break scoring doesn't couple to control.
- **Else**: drop the aux head at the spherical-projection retrain (topology 7→3 back, or keep the wiring
  and re-purpose the 4 slots for the re-targeted quantities).
- **t9 UPDATE (2026-07-10) — small signal confirmed; operator decision: ELEVATE, WITHOUT TUNING.** Under
  the t9 angular target, all four error curves (3 horizons + closure) grind down **monotonically**
  post-takeoff (~0.74–0.86 @ gens 70–100 → 0.57–0.61 @ gen 331; closure dipping to 0.47) — the first run
  with a consistent downward trend (t8 only oscillated). The tie-break axis CAN couple when the target is
  honest; at ~−0.05/100 gens it's just ~900 gens too slow. Per [feedback_clear_objectives_not_tuning] the
  elevation must be STRUCTURAL (presence/coupling), not coefficients:
  1. **Consume the forecast** — feed aux outputs[3..6] back as NN inputs next tick (self-consumed forward
     model; closes the perception→prediction→control loop that passive scoring never did);
  2. **Promote the axis to first-class** — prediction as a full lexicase axis alongside score/energy
     (structural presence change, not an ε/weight tweak);
  3. **Re-target across blindness** (above) — score (t visible → t+h reacquisition) pairs where the
     information content actually lives.
  Candidate next-feature experiment: (1)+(3) together; (2) if the grind stays too slow.
  **Experimental-condition note (operator 2026-07-10)**: keep the curriculum OFF (`VariationRampStep=0`,
  the t8/t9 config) for these weak-signal experiments — a STATIONARY objective + bit determinism is what
  lets a third-order selection signal accumulate over hundreds of gens instead of being washed by a
  shifting landscape; t9's monotone grind is plausibly visible only because the ramp was off.
- **040 t1 UPDATE (2026-07-31, measured @ gen 179) — the t9 grind REVERSED, and there is now a second,
  purely mechanical reason the head cannot form. Routing: this is 041 material (operator 2026-07-31);
  040 stays camera-engine fidelity.**
  - **Observed**: all four curves rise instead of grinding down — err150 **0.40 (gen 1) → 0.74 (gen 179)**,
    err_rate 0.29 → 0.63. Against the permanent baselines in the same cache: persist150 = **0.0066**
    (the head is **113×** the no-change bar) and `span_scale` (σ of realized span) = **0.044 rad** (the
    head is **17× worse than emitting a constant 0.0**).
  - **New root cause, introduced by 040's own camera work**: T023-T035 / T033a moved bearings from ±1 NDC
    to **radians** and span to a great-circle angle, shrinking the predicted quantity ~20×. The aux
    outputs are raw **tanh, bounded ±1** (every layer applies `fast_tanh` — `src/nn/evaluator.cc:125`,
    `:217`). So the entire signal now lives in ~4% of the output range while the shared trunk saturates
    (W_hh spectral radius 4.73; control axes 97-100% over the amplitude budget) and drags the aux outputs
    to the rails. **err150 ≈ mean |aux output|** — the curve is now a *saturation* readout, NOT a
    prediction-skill readout. Do not read it as predictor progress while the head is in this state.
  - **The 038 elevation package is UNSTARTED**: `predictor` appears **0×** in `specs/040-camera-redo/`
    spec.md and tasks.md. Outputs `[3..6]` remain write-only leaves — not actuated
    (`src/nn/evaluator.cc:591-595`), no forecast slots in `TrackerInput`, output layer non-recurrent
    (`TRACKER_NN_RECURRENT = {false,false,true,false}`). t1 is the t6 predictor config with a new camera.
  - **Design note for 041 — prefer the structural re-target over rescaling.** Rescaling the aux target
    into tanh range is a coefficient fix on an objective the persistence bar already calls worthless, and
    it cuts against [feedback_clear_objectives_not_tuning]. Re-targeting to blindness-bridging horizons
    (0.5-2 s, visible→reacquisition pairs) collapses persistence, gives the head something only it can
    do, AND moves the target into a tanh-representable range as a side effect — one structural change
    instead of two.
  - **Cheap ablation while it sits**: `EnablePredictorHead = 0` costs nothing to try and answers whether
    the dead head + its lexicase axis are actively taxing the control search (119 output weights + one
    test case per scenario currently buying nothing).

### [038 follow-on — ~~BACKLOG~~ → **VALIDATED 2026-07-10 (t10, the 038 wrap exercise)**] M2 novel-path eval harness — measure M2 generalization

**Ran end-to-end at 038 wrap (t10)**: t5 M1 elite → `autoc-eval.ini` `random` 7 paths × 7 winds seed −1
(49/49 complete, per-scenario parity with training → M1 has no random-geometry gap) → repoint
`autoc-eval-tracker.ini` at that dmp in `autoc-eval` → t9 M2 elite 49/49 complete, **zero hull/OOB**.
Numbers + the read in [038 wrap §2](038-accurate-m2/wrap.md). **Metric lesson (operator)**: raw
per-scenario score is length-confounded (random scenarios ~2× longer, 896 vs 451 steps) — compare
**per-step rate** (0.076 vs 0.117 pts/step ≈ 65%) / pctInStreak (3.7% vs 7.5%) / error distance (same
~17 m band); and the random class plays as a mostly-continuous random-intercept problem, so a lower
streak fraction is partly path-class, not pure generalization. Harness is now config-only standing
practice = the wrap-gate for future M2 features. Original scoping below (eval-mode `generate_pngs`
comparator is the remaining nice-to-have).

**Gap (operator)**: every M2 judgment to date — training fitness, fixed-eval repro, all t4–t9 comparisons —
runs on the SAME 294 scenarios (the t5 source's 6 paths × 49 winds, and under
`TrackerChaseUseSourceScenarioSeed=1` even the same realized env). There is **no way to evaluate an M2
controller on paths/envs it never saw** — no OOD/robustness read exists for M2 the way path-5
random-intercept serves M1 ([project_path5_random_intercept]).

- **Canonical flow (operator 2026-07-10)** — the four-step pipeline that makes this a standing practice,
  not a one-off:
  1. **Run a real M1 training** (production bake) → pin the best M1.
  2. **Run a FEW eval configurations on that best M1** (nnextractor → `EvaluateMode=1`; different
     `RandomPathSeedB` / path mixes incl. the random-intercept class, fresh master seeds ⇒ different
     wind/entry/craft draws) → each produces a source-format dmp saved in the **autoc-eval bucket**
     (per-mode bucket contract; pin the keepers).
  3. **Run the M2 training off the real M1** (the step-1 training source, as today).
  4. **Eval the best M2 across the step-2 M1 eval results** (repoint `autoc-eval-tracker.ini`
     `TrackerSourceRun`/`TrackerSourceBucket` at each; knob=1 keeps shared-airspace semantics) →
     per-novel-source competence vs the training-set numbers = **the M2 robustness proxy**.
  All deterministic given seeds ("we have strong determinism").
- **Metric**: the generalization gap — mode_progress-class competence (perception / range / blind / streak)
  on the novel set vs the training set, same elite. A robust M2 shows a small gap; a memorized one
  collapses.
- **Also enables**: honest cross-feature M2 comparisons (today's are all in-distribution), and the
  train-across-multiple-sources robustness direction ([project_library_based_training], 031 library
  curation).
- Files: none new for v1 — it's config + operator workflow (bake novel M1 eval source → repoint M2 eval);
  optionally a `generate_pngs.sh` eval-mode comparator later.
- Panel now carries the persistence bar permanently (dashed per-horizon + diamonds; cache schema grew, old
  cache rows auto-refetch).

### [038 follow-on — CANDIDATE sensor input, 2026-07-09] Streak/in-envelope input — close the reward↔observation gap

**Operator (t8-era synthesis)**: we score streaks (the 5× multiplier is the dominant fitness shaping) but
the NN has **no way to know it is in one** — no clean "you are in the tracking regimen, go tighter" signal.
**The sharp version**: `FitStreakRampSec = 5.0 s`, but the NN's whole perceptual history window is **0.8 s**
— the reward is conditioned on ~6× more history than the policy can observe (a Markov violation from the
NN's seat). It cannot represent "how deep into the pocket am I", yet that's what the multiplier pays for.
This is an objective-PRESENCE gap per [feedback_clear_objectives_not_tuning], not tuning.

- **Design (camera-derived, deployable — operator: "rough equivalent from camera data")**: do NOT feed the
  fitness machinery's true streak state (sim-only privilege, violates the direct-observable principle).
  Instead derive from existing camera slots: `in_envelope(t)` = both beacons CEP-visible AND span within
  [lo, hi] AND pair centroid within a centered radius; `streak_proxy(t)` = min(consecutive-in-envelope time
  / 5 s, 1), resetting on dropout — one or two new tracker inputs (envelope flag + normalized duration).
  Proxy needn't match stpPt exactly; it needs to correlate — the NN learns the mapping. ms-based ⇒
  cadence-invariant. Works on real hardware (it's just camera history integration).
- **Cheap**: tracker-only input growth (58→59/60) — the T023 split AircraftState serialize means **no M1
  source rebake** (built exactly for this). Topology/fixture regen only.
- **Relation to the other levers**: this is "perceptual history" targeted at the ONE quantity the reward
  actually cares about — a features-version of US1/US2's longer memory, far cheaper than either. Pairs with
  predictor-head improvements (both are "give the trunk the tracking-regime state").
- **Context**: all M2 runs (t4/t6/t7/t8) learn fast then settle at ≈ the same fitness/competence regardless
  of ramp, env sharing, extra sensors, predictor — eliminated so far: reward shaping (037 t11–t15), env
  fidelity (t7/t8), situational sensors (t4), passive predictor (t6), W_hh capacity (rnn_capacity eff-rank
  ~11/16 stable). Remaining suspects: perceptual history depth, NN representation, craft physical limits
  (chase == target airframe ⇒ pure tail-chase of a max-performance gen-800 path can't close except by
  corner-cutting; the ~17 m median floor may sit near the physics limit — "looks decent" in playback
  supports this). Operator expectation: spherical projection + predictor polish = no big jump; this item is
  in the same "sharpen, don't expect miracles" class.

### [038 — follow-on lever, deferred 2026-06-30] US2 two-timescale recurrence (structural slow channel)

Deferred out of 038's **initial ablation wave** (operator 2026-06-30). 038 picks the two "add state" levers
— **US1 deeper history + US3 predictor head** — because a read of 037 leans "not enough state," and M2's
long loss-of-signal windows (several seconds → effectively a re-acquire) reward levers that add trajectory
state. **US2 (a fixed-leak slow recurrent channel) overlaps US1** (both add temporal memory) and is the
least-orthogonal of the three generic studies, so it is held back rather than run in parallel.

- **Launch-ready**: the starting config (hidden-2 16-wide fast + 8-wide fixed-leak slow, α≈0.9) and the
  format-break surface are recorded at [specs/038-accurate-m2/research.md](038-accurate-m2/research.md) §2,
  [data-model.md](038-accurate-m2/data-model.md) §2, and tasks **T019–T022** (held, not launched). It bakes
  off the same post-P0-D baseline (038 T013) when unparked.
- **Unpark trigger**: US1+US3 do **not** move an SC-001 ceiling, OR "not enough state" persists as the M2
  bottleneck after they land. Then run T019–T022 as the next ablation arm (and re-open the combine node).

### [038 — direction, discuss-after-baselines 2026-07-03] Learnable feedback + self-history + larger search space

**Lean (operator 2026-07-03)**: 038 favors **learnable feedback (internal memory / recurrence)** over piling
on more **hand-built calibrated input features**. Spectrum: hand-built (`closing_rate`, `span_rate`,
`dist_to_boundary`, `inward_body`, a proposed `jerk`/rate-history) → `US1` deeper history (hand-picked lags
as inputs) → `US3` predictor (learned + hand-designed aux target) → **`US2` two-timescale recurrence (the
net learns the feedback)**. The lean pulls toward the US2 end.

- **Key asymmetry**: current config gives *deliberate history to the TARGET* (perception channels carry the
  6-slot 0.8 s window) but **none to SELF** — `quat`/`airspeed`/`gyro` are instantaneous. Internal/self
  memory is the gap. "Overrun" = the chase **overshooting the target** (pursuit dynamics), NOT arena egress;
  the on-lean fix is learnable anticipatory feedback + more internal memory, NOT a hand-fed jerk sensor.
- **Instinct**: the right combination is **larger search space (pop) + more internal memory (recurrence)** —
  and those are the same coin: learnable feedback costs more evolutionary search (the +128-input FR-P0H
  enrichment already delayed t3's takeoff ~100 gens; added recurrent capacity is similar-or-worse + the
  basin lottery), so paying for it wants the pop/gen budget.
- **Judging shift**: `rnn_capacity` eff-rank + the evolution-chart feedback panels (`whh_xh_ratio`, block CV)
  become **primary "is it learning feedback" signals**, comparable to 037 — a ceiling lift with a *flat*
  eff-rank is off-thesis. Reconsider the US2 deferral above against this lean (US2 is the most on-thesis
  lever, yet it's the parked one).
- **History buffers are a FUDGE for weak internal memory (this inverts US1).** Historically internal-state
  evolution (recurrence) was tried, didn't take, so "direct memory" — the 6-slot hand-built lag buffers —
  was fudged in instead; it helped hugely and is why perception carries history. So **US1 (deeper history)
  doubles down on the crutch**, off-lean. Corollary: if internal memory genuinely cracks, we can **shed the
  raw input buffers** (the net evolves its own state) → smaller input vector, *less* enrichment tax. Cracking
  memory is the lever that **removes** tech debt, not adds it.
- **Candidate architecture — "deeper shift registers."** A middle path between free RNN and fixed input
  buffers: a couple of deeper shift-register-like delay lines the net reads/writes, deeper than today's
  single 16-wide recurrent layer (US2's two-timescale slow channel is one instance of this family).
- **Escape hatch**: if learnable/structured memory doesn't take, **brute-force the input buffers** — the
  known-to-work fallback (that's what the current history is).
- **Sequencing decision (2026-07-03)**: lead the initial wave with **US3** (learnable anticipation → directly
  targets M2 overrun / overshoot); **demote US1** to a gated M1-only control that must clear a *meaningful*
  bar to justify its format-break + xiao tech debt, OR drop it in favor of **un-parking US2**. Judge on
  *learnable-mechanism-used* (US3 predictor tracks realized optical state; US2 eff-rank / used modes), not
  just "a number moved."
- **Arc**: this supersedes the old "traditional inner-loop controller + SLM strategist" two-tier concept —
  now end-to-end **"photons in, control out."** 038's systematic input changes + regression discipline gave
  the good control-quality base to build the memory work on.
- **Trigger**: DISCUSS once the enriched M1 (t3) baseline **and its paired M2 baseline** have signal — then
  read the feedback-evolution panels vs 037 and decide pop-size + US2-unpark-vs-US1 + shed-buffers-if-memory-
  cracks.

---

## 030 spin-offs (deferred from 030 spec at plan-research scoping)

Items extracted from the [030 tracker-mode spec](030-tracker-mode/spec.md) on 2026-05-04, before plan-research begins. These were architecturally part of the 030 epic but earned defer-status under the smoke-test-first scoping (D13 / D16). Some are 031 (sibling-feature) candidates, some are pure backlog. Tagging as such; final 030/031 split is plan-research's call.

### [PARKED — camera bench era, relocated 2026-07-28] Camera hardware phase — recorder chain, clip format, loader

**Where it lives**: [`specs/040-camera-redo/camera-hardware-phase/`](040-camera-redo/camera-hardware-phase/)
— `plan.md` (the original 031 Phase-1 camera plan), `data-model.md`, `quickstart.md` (build-a-pod /
build-a-recorder walk-throughs), `recorder-status-codes.md`, `contracts/` (clip byte format, FPGA-recorder
contract, Python-loader contract, JSON sidecar schema), plus the `beacon-viewer/` and `beacon-loader/`
Python packages.

**Why it moved**: 040 was specified 2026-07-28 as *sim-side perception fidelity only* — none of this
material is in scope. Four of its filenames (`plan.md`, `data-model.md`, `quickstart.md`, `contracts/`)
collide with `/speckit.plan` output and would have been overwritten in place. Filed here so it stays
findable rather than being rediscovered by accident.

**NOT obsolete — actively referenced by the running 031 build**: `cad/beacon-eval/verified-bom-eval.md`
(§(a) hand-off to the cube-mounted target), `specs/031-beacon-camera/tasks.md` (T033 pod hand-build),
`schematic.md`, `spec.md`, and both `firmware/flight-recorder/` READMEs link into it. Links were rewritten
at the move; do not relocate again without re-running the sweep.

**Unpark trigger**: a camera bench exists — article 1 plus raw uncompressed high-bandwidth capture (the
same trigger as the deferred photon budget in the 040 spec). ⚠️ Re-validate first: these documents predate
the 031 1-bit acquisition phase and the 20 Hz / 480 fps / 200 Hz / 75 ms baseline, and carry legacy
240 fps / 100 Hz / 150 ms numbers.

### [040 — camera redo] Parallel perception-front-end — camera pixels → (x, y, CEP)

> Re-homed to feature **040 (camera redo)** on 2026-06-20: 031 narrowed to the 1-bit single-IR-sensor acquisition-research phase; the camera pipeline (this item + the FOV/representation item below) is the separate 040 effort. Emitters are shared; 040 replaces the single-sensor analog front end with a camera + bigger FPGA. The old camera `specs/031-beacon-camera/spec.md`+`plan.md` are 040's reference.

- **Trigger**: real-flight beacon hardware build / virtual-beacon flight test (staged-path row 5+).
- **Scope**: the FPGA / DSP pipeline that bridges raw camera pixels to the `(x, y, CEP)` triple 030 consumes — thresholded centroid extraction per color channel, cluster-spread (CEP) computation, threshold-fail sentinel emission. **Includes**: prop-arc occlusion modeling (rolling-shutter resonance with prop RPM, banding artifacts at certain RPMs, intermittent global-shutter occlusion at non-resonant rates); airframe self-occlusion mesh refinement beyond 030 v1's coarse body proxy; LED wavelength + emission-cone tolerance characterization.
- **Why parallel rather than 030-internal**: shares only the `(x, y, CEP)` interface contract with 030; the engineering surface (FPGA design, threshold tuning, color-channel separation, real-camera characterization) is image-domain work that runs alongside 030's controller-side training without touching it. The two features inform each other through the contract: 030's per-scenario PRNG variation experiments tell perception-front-end what camera-spec tolerances need to be met; perception-front-end tells 030 what int8 noise floor and CEP magnitude distribution to actually quantize with.
- **Source design notes**: 030 spec D7 (DMP versioning + parallel feature), D10 (camera v1 baseline + prop-occlusion deferral).
- **Files likely**: new `src/perception/` module (or top-level `perception/` peer to `crrcsim/`), new spec dir `specs/040-camera-redo/` when this unparks.

### [040 — camera redo / research] Perception representation — event-camera + non-linear / dual-FOV optics (FOV + variations input)

- **Trigger**: research thread for post-beacon perception (when 031 perception-front-end above unparks, or sooner if the 030 dual-camera variant experiment needs it). Capture as research now so it informs the camera-spec → resolution-budget conversation when we leave beacons.
- **Question 1 — Event-camera representation**: today the NN sees `(x, y, CEP) × history×6` for each wingtip beacon — a sampled raster of an underlying image-plane process. Once we drop beacons for full-image perception, the natural representation becomes either a dense pixel grid (huge input dim) or an event-stream representation (per-pixel intensity-change events with timestamp + polarity, native to event cameras / DVS sensors). Event-camera reps are sparse, latency-friendly, and naturally encode motion direction; they may be a better match for the controller's cone-tracking task than dense rasters.
- **Question 2 — Optics with non-uniform angular resolution**: a 120° FOV with uniform pixel pitch wastes resolution on the edges where the target rarely sits, and starves the center where it does. Two candidate architectures:
  - **Dual-camera**: wide (~180°) for acquire/orbit-recovery + narrow (~60°) for hi-res tracking. NN sees both feeds (concatenated or as separate channels). Mirrors how birds-of-prey use peripheral + foveal vision.
  - **Single non-linear lens**: fisheye / log-polar / panomorph optics that compress edges and expand the center on the same sensor. Lower hardware cost, but introduces lens calibration and non-linear NDC math; the NN has to learn the warp implicitly.
- **Question 2b — RAPTOR BINOCULAR arrangement: two IDENTICAL wide cameras, splayed, overlapping forward (operator 2026-07-28, "might be what we wind up doing after M2")**. Distinct from the wide+narrow sketch in Question 2 above — that one mimics the *foveal* adaptation (peripheral + high-acuity); this one mimics the *binocular* adaptation (lateral coverage + forward depth), and looks stronger. Two identical 120° cameras on the wing leading edge at ∓8″ (the 040 baseline mount, [040 input checklist](040-camera-redo/input-data-checklist.md)), splayed outward by α:

  | splay α | total coverage | binocular overlap | prop shadow |
  |---:|---:|---:|---|
  | 0° | 120° | 120° | in frame, 41–61° inboard |
  | **20°** | **160°** | **80°** | **gone** |
  | 30° | 180° | 60° | gone |
  | 45° | 210° | 30° | gone |

  **Solves three problems at once**: (a) **blindness** — 160–180° coverage attacks the documented M2 ceiling head-on ([project_m2_tracking_ceiling]: reacquire-through-blindness, ~8 s worst-case blind windows, reward-invariant ⇒ perception-capped); (b) **range where it matters** — the binocular lobe sits forward, exactly where a tail chase terminates, and stereo yields range from a **single** visible beacon, which is the case precisely when the target banks and hides a wingtip (beacon-separation ranging fails there); (c) **prop occlusion vanishes for free** — the shadow lies inboard, so **any splay > ~19° rotates it outside a ±60° field**. The splay chosen for coverage is the splay that kills the occlusion.
  - **Baseline caveat (carry the right expectation)**: ∓8″ ⇒ a 0.41 m stereo baseline vs the target's 0.772 m beacon separation, so as a *ranging-accuracy* upgrade it is ≈1.9× coarser than just using the target's own wingspan. Its value is **robustness, not precision** — single-beacon range, plus geometric rejection of ground-bounce/glint false blobs (a genuine beacon appears in both views at consistent disparity). Judge it on those, not on range error.
  - **Cost**: the NN input vector grows to two cameras' worth of observations — a real feature, not a tweak. Also doubles the perception front-end. Symmetric mounting cancels any asymmetric drag from a single LE camera.
  - **Trigger**: after M2 (operator). Natural pairing with the rear-facing-camera idea (same blindness target, different geometry) and with [031-fed] CEP realism.

- **Question 2c — PAN/TILT (and eventually zoom) single camera: decouple instantaneous field from coverage (operator 2026-07-28, "at some point that may be better than two cameras… we've done a bunch of pan tilt so far")**. The third architecture on the table alongside Question 2 (wide+narrow foveal) and Question 2b (raptor binocular). It attacks the **central tension** the 040 optics analysis exposed — *you cannot have 120° FOV and 100 m range on a 320×240 sensor* ([040 input checklist](040-camera-redo/input-data-checklist.md) §B4) — because a gimbal is the only option that gets both, at the cost of seeing **one place at a time**.

  - **Why it works quantitatively**: background-limited SNR ∝ f² ∝ **1/FOV²**, so narrowing buys range *quadratically*. Against the measured ~40 dB shortfall of a 120° optic: narrowing to **30° buys +12 dB**, to **15° buys +18 dB**. Combined with the ~20 dB available from emitter drive, aiming, sensor format and aperture (same §B4 lever budget), **a 15–30° gimballed camera is roughly what 100 m actually needs** — a normal lens on a normal gimbal, not the 3.4° exotic the original narrow design assumed.
  - **It matches the patrol/engage mode split better than any fixed arrangement.** Patrol wants ~100 m detection over a wide search volume and *can afford to sweep* because nothing is manoeuvring yet; engagement wants the target near boresight. That is a description of what a gimbal does. Fixed optics must trade instantaneous field against range; a gimbal trades *time* instead.
  - **Prior art in-house**: operator reports substantial pan/tilt experience, which materially lowers the build risk versus the dual-camera paths.

  **Costs and the real risks**:
  - **Slew rate is the binding constraint.** Target angular rate at terminal geometry: **~248°/s at 3 m** (13 m/s crossing), 74°/s at 10 m, 30°/s at 25 m. On top of that the gimbal must *reject body motion* — 039 flight data shows pitch-rate RMS 128–141°/s with roll capability to ~500°/s. So the gimbal is simultaneously stabilising and tracking, and terminal geometry is where it is hardest.
  - **Acquisition gets worse, not better.** A narrow field must *search* to acquire — cold acquisition becomes a slew pattern, potentially far slower than a wide fixed camera that simply sees everything. This is the classic trade (wide acquires fast and tracks poorly at range; narrow the reverse) and it argues for either a fast search mode or pairing with a wide fixed sensor.
  - Moving mass and power on a 520 g airframe; **moving parts on an aircraft whose mission involves collisions**; a second control loop with its own latency and dynamics.
  - **Pointing knowledge**: prefer resolving to body frame *in the front-end* so the NN interface stays unchanged, rather than adding gimbal angles to the input vector.

  **Zoom** (operator: "I get ahead of myself") would give the dual-FOV benefit — wide to acquire, narrow to track — on **one** sensor, at the cost of heavier/slower optics and a focal length that becomes a live variable the front-end must track for calibration.

  **Trigger**: post-M2, alongside the Question 2b evaluation — these are alternatives to each other, not a sequence, and the choice should be made against a calibrated camera link budget (article 1 + raw capture) rather than on paper.

- **Question 3 — Projection model: go spherical/equidistant, not rectilinear (operator direction 2026-07-07)**. *[PULLED FORWARD 2026-07-07 as a likely near-term step after t6 — see the promoted entry under "038 deferrals" at the top of this file; full rationale + blast radius stay here.]* Today the sim projects rectilinearly (pinhole): `screen = tan(θ)/tan(fov/2)` ([camera_projection.cc:168](../src/eval/camera_projection.cc)). Because NDC ∝ `tan(θ)`, a *fixed angular* wingspan reads **larger toward the frame edge** than at center — so `beacon_pair_span` (and `tilt`, `span_rate`, the CEP edge factor, and every raw beacon NDC input) carries an **ego-pointing contamination**: where you aim the camera changes the reading. This surfaced in the 038 US3 span-predictor discussion (2026-07-07): it muddies "what span means" — span is *meant* to be a clean range×aspect closure signal, but the tan-stretch injects an ego term. **Direction**: switch the sim to a **spherical / equidistant** projection (`screen ∝ θ`) applied uniformly to **all** coordinates, so NDC is ∝ angle and span becomes ego-pointing-invariant (a clean angular quantity). Then, once real camera hardware is chosen, **model that specific lens's projection function** (rectilinear / equidistant / equisolid / panomorph) in sim to match — projection becomes a *modeled physical property of the chosen optic*, not an arbitrary sim convention, and lens choice becomes a first-class sim variable (ties to the dual-FOV / non-linear-lens options above). **Blast radius**: `camera_projection.cc` `screen_x/y` + the FOV clip + CEP edge factor; changes every beacon NDC input + all derived features → a perception-representation change, so M1/M2 source dmps are invalidated and need a rebake (greenfield, no cereal bump per project practice). Couples to [031-fed] CEP-realism below and `project_cep_realism_backlog`. Span itself stays the metric — operator: "span is nice, keep it"; this only makes it mean one thing everywhere.
- **What the early minisim playback informed**: the 120° FOV + raw-NDC-projection presentation gives narrow beacon spacing close-in (~0.26 NDC at 10ft), and the controller learned an emergent orbit-to-reacquire when the target left the FOV — useful evidence that the current rep gets some way, but reacquisition cost in crrcsim's harder dynamics may push the topology budget higher than 030 v1 plans for. A richer rep (event stream) or smarter optics (dual-FOV / non-linear) could lower that topology demand instead.
- **Why research-track, not implementation**: needs a dataset + simulator camera model upgrade (or recorded event-camera bench data) before any controller work; coupled to the 031 perception-front-end FPGA / DSP scoping.
- **Source design notes**: this thread; 030 D10 (single-camera v1 baseline that this would supersede); see also `[BACKLOG] Multi-camera variant experiments` below for the controller-side experiment shell once a camera spec is chosen.

### [040-fed, filed 2026-07-28] Detection-quality degradation modes — make the detection envelope emergent instead of asserted

040 **asserts** the detection envelope (sensor good to ~100 m) and proxies signal-to-noise into the quality
value, rather than letting the signal budget set a cutoff ([040 spec](040-camera-redo/spec.md) FR-033a).
That was deliberate: the budget is not calibrated well enough to be trusted as a *limit*, and the physics
that would set a real limit is shelved. Operator framing 2026-07-28: *"we operate with uncertain or
tentative information — let's just say the sensor is good to 100 m for now with some s/n proxied in the
CEP; later we can add a lot more."*

**What would make the envelope emergent** (roughly in order of expected effect):

- **Ambient level / time-of-day** — the measured dominant limiter. 031 field tests: full sun rails a
  DC-coupled front end; direct-sunlight lock fell to 4.5–6 m bare/unfiltered vs 12.5 m dark. Needs sun
  position in the simulator.
- **Sun angle in or near the FOV** — no filter helps with in-band sunlight; also the AGC-response question
  (couples to the flight-data trigger already recorded for sun/glint).
- **Glint** — specular water/metal returning false point sources. Unknowable until a camera exists.
- **Atmospheric**: dust, haze, scintillation — blob spreads across more pixels, dimmer per pixel.
- **Sensor variation** — QE spread, read noise, well depth, exposure tolerance; needs article 1.
- **Optics degradation** — dirty lens, filter aging.

**Trigger**: a calibrated camera link budget exists (article 1 + raw uncompressed capture — the same
trigger as the deferred photon budget), OR field data shows the asserted 100 m envelope is materially wrong
in a way that changes M2 behaviour. Pairs with the [031-fed] CEP-realism items below and with the camera
PRNG slot item that follows.

### [BACKLOG — camera variations, scoped 2026-07-09] 5th PRNG class slot: mount-alignment 6-DOF first, then FOV/aberrations/noise

**Operator scoping (2026-07-09, during the t9 equidistant-projection change)**: camera variations are
**mostly an ALIGNMENT problem** — per-scenario **6-DOF camera-mount pose error** (3-axis rotation + 3-axis
translation of `camera_mount_chase_body` / `camera_orientation_chase_body`) is the main axis; then "perhaps
a little on FOV" (intrinsics tolerance), "maybe some aberrations" (residual lens-distortion after the
front-end's planar→angle calibration remap — see the PHYSICAL-CAMERA ASSUMPTION note in
`camera_projection.h`), and some perceptual noise (couples to the [031-fed] CEP-realism items, which stay
the noise-model home).

- **Plumbing is already reserved**: the `camera` class sub-seed is slot 5 of `deriveClassSubSeeds`
  (FROZEN order wind/rabbit/entry/craft/camera, `scenario_prng.h`), and `ScenarioMetadata` has the
  documented `cameraSeed` append point after `craftSeed`. Draw-and-discard convention like entry/wind/craft;
  σ knobs in the ini per the craft-variation pattern. Camera stays on the M2 seed even under
  `TrackerChaseUseSourceScenarioSeed=1` (chase-only perception).
- **Why rotation alignment is the headline**: real-hardware precedent — the INAV board-alignment 170°-vs-180°
  issue put a ~10° pitch bias into flight data ([project_board_alignment]); a mount-rotation error is exactly
  that class of defect for the camera. Under the t9 ANGULAR NDC a camera-rotation misalignment ≈ a constant
  additive NDC offset (clean, learnable robustness target — under rectilinear it was position-dependent).
- **Trigger**: pre-real-hardware M2 training (the run whose controller flies a physical camera), or 040
  front-end characterization telling us actual tolerance numbers — whichever first.

### [BACKLOG — M2 realism, filed 2026-07-31] Chase and target must eventually be DIFFERENT craft — share the air mass, not the airframe

**Current state (verified 040 t1, 2026-07-31)**: `TrackerChaseUseSourceScenarioSeed=1` shares ONE
`scenarioSeed` with the M1 source, and every class sub-seed derives from it — so the chase inherits the
target's **craft** draws along with wind/thermal/gust/entry/crash-hull. The two aircraft are therefore the
**same airframe realization**: identical CG, drag, trim, thrust, pitch/roll authority, servo slew, thrust
tau. The startup log says as much (`…wind/thermal/gust/entry/craft/crash-hull seeds…`).

**This is deliberate for now (operator 2026-07-31)**: the current question is "can we roughly track in the
same *temporal air environment* with an identical craft" — holding the airframe fixed isolates the
environment/perception question, which is what t7 was built to answer. Not a defect; a scoping choice.

- **Eventual target**: the air mass stays shared (both aircraft fly the same wind/thermal/gust field —
  that part of the seed sharing is physically right), but **everything else about the two craft becomes
  independent**. A chase that can only track a copy of itself has learned a weaker skill than one tracking
  an airframe with different speed, turn rate, and energy state.
- **Implementation shape**: split the shared seed by CLASS rather than sharing it wholesale — keep
  `wind` from the source, draw `craft` (and `entry`) from the chase's own M2 seed. The plumbing already
  distinguishes classes (`deriveClassSubSeeds`); what's missing is a per-class share/independent policy
  instead of today's all-or-nothing `chaseScenarioSeedAt()` swap. Same pattern the camera slot uses
  (chase-specific even under seed sharing — 040 US6 T070).
- **Trigger / relation to other work**: **co-evolution** is the likely forcing function (an evolved or
  adversarial target is by construction not the chase's twin); also any real-hardware M2 where the target
  is a different physical aircraft. Pairs with the library-based-training direction
  ([project_library_based_training]) — recorded real flights are inherently not the chase's airframe.
- **Watch item when it lands**: expect tracking difficulty to rise; the current M2 ceiling numbers were
  measured against a twin, so they are an OPTIMISTIC baseline for the differing-craft case.

### [031 CANDIDATE] Variable-rate / real-flight source robustness

- **Trigger**: real-flight-recorded trajectories become available (post-virtual-beacon flight test).
- **Scope**: exercise the FR-018 timing model under realistic xiao+INAV telemetry jitter and dropped samples. Confirm determinism end-to-end at non-real-time sim speeds (contract test). 030 v1 timing model is *built to handle* variable-rate sources but is *exercised* only at uniform-rate pathgen-derived sources.
- **Source design notes**: 030 D14 (timing-model exploration row).

### [031 CANDIDATE] Library curation + turn-direction mirror-pairing

- **Trigger**: when 030 smoke-test green and operator wants real-target-class generalization, OR when the controller fails an OOD turn-direction test in early eval.
- **Scope**: library composition tooling — mirror-pair every recorded trajectory into a left-turn / right-turn matched set during ingest (flip Y in NED + flip roll quat + flip rcData[0]); cross-source-run mixing (sim + real, geometry-filtered); auto-bootstrapping (winners-of-tracker-runs feed back into the library). All currently in 030 spec's Out of Scope or C1 / C5 open considerations; collecting them here.
- **Source design notes**: 030 spec C1 (turn-direction symmetry trap), C5 (pathgen vs library decision matrix).
- **Why deferred from 030**: not load-bearing for the smoke test; matters once the operator wants generalization beyond what a single source dmp delivers.

### [031 CANDIDATE] Renderer "exotic goodies" — reverse-projection + dphi-overlay + crash-strike viz + FOV dome

> **FOV-dome design (2026-07-09, deferred — reticle ticks landed instead)**: render the camera's angular
> acceptance as an in-world spherical cap mounted on the chase (camera at center, radius a few m), beacon
> dots ON the dome at their true ray directions. The t9 equidistant NDC inverts exactly:
> `a=sx·fovh/2, b=sy·fovv/2, θ=√(a²+b²), dir=(a,b)/θ, ray=(cosθ, sinθ·dir_y, sinθ·dir_z)` → rotate by
> chase/camera pose, `dot = cam_pos + R·ray`. Span = great-circle arc (constant size anywhere by
> construction); dot-ray vs true-target ray makes perception error VISIBLE in 3-space (pairs with the
> reverse-projection overlay below); the dome patch is the exact per-axis angular clip region and would
> replace the FOV pyramid whose straight corners are now approximate (true corners reach ~75°). Interim
> step DONE 2026-07-09: 15°-step angular reticle ticks on the 2D POV panel (even spacing == linear-in-angle
> statement; `tools/renderer.cc` updateCameraPOVMiniPanel).

- **Trigger**: post-smoke-test, when operator finds analytics-experimentation needs them to debug specific failures.
- **Scope** (from 030 D15):
  - **Reverse-projection overlay** — given chase pose + recorded perception output `(x, y, CEP)`, compute via reverse camera model (inverting aberrations + int8 quantization, propagating CEP into a 3D uncertainty cone) where the controller "thinks" the target is. Compare to where M1 target actually is (also in M2 dmp per FR-015). Visualizes perception error in 3D — directly diagnostic for "lost fitness because of perception, or because of control?"
  - **Old-style dphi/dtheta overlay** — from chase pose + M1 target's true position, compute what pathgen-mode's old `(dphi, dtheta, dist)` projection would have shown, render alongside the new beacon view. Comparison tool for debugging whether the new representation delivers equivalent or richer information than the old.
  - **Crash-hull strike visualization** — mark hull entries (and `p_crash` fires) in 3rd-person view; aids hull-curriculum tuning.
- **What stays in 030 v1 from D15**: error bars on the camera-POV display (CEP as visible ellipse spread) — cheap, directly load-bearing for smoke-test signal-or-not assessment.
- **Why deferred**: research-grade analytics; not required for smoke-test 4th deliverable.

### [031 → 043 — TRIGGER FIRED 2026-08-21] OG0VA design-house inquiry (register spec + eval module)

- **Trigger**: when the OG0VA moves from paper-primary to an actual bring-up target (camera/040 work resumes, or the emitter power/osc study needs the real integration-time + FSIN/STROBE timing).
- **Scope**: OEM/design-house engagement (OmniVision direct, or Leopard Imaging / e-con) for (a) the full OG0VA register spec — exact integration-time min/granularity, FSIN/STROBE timing diagrams, gain map; (b) a stocked eval module or the OC0VA CameraCubeChip; (c) lead time + MOQ. Resolves research R4.
- **Why deferred (2026-07)**: sticking with OG0VA on paper for now. The [product brief](https://www.ovt.com/wp-content/uploads/2022/06/OG0VA-PB-v1.3-WEB.pdf) (480 fps @ 320×240, 60% QE @ 850 nm, global shutter, FSIN frame-sync + built-in STROBE, 1-lane MIPI, manual gain) is enough to design against. Exposure range is bounded mechanically (~tens of µs → ~2 ms full-frame @ 480 fps); exact numbers only needed at bring-up.
- **TRIGGER FIRED 2026-08-21** (platform discussion): the single-board flight article makes OG0VA a real
  bring-up target, and OEM lead time is calendar that cannot be compressed later. This is a phone call,
  not engineering — **run it during 042, not after.** The board is laid out for OV9281-on-a-flex unless
  R4 returns in time (see the 043/044 flight-article entries).
- **What to actually ask** (channel: OmniVision direct, else Leopard Imaging / e-con / Arducam OEM):
  1. **Availability first** — is there a *stocked* eval module, or the OC0VA CameraCubeChip? MOQ, lead
     time, and unit price at qty 5 / 25 / 100. If the answer is "1 k MOQ, 26 weeks", the rest is moot and
     OV9281 wins by default.
  2. **Register spec under NDA** — full map, not the product brief.
  3. **Integration time**: exact min and granularity (the brief only bounds it mechanically, ~tens of µs →
     ~2 ms full-frame @ 480 fps). This sets the bright-day saturation floor — see 042 spec §289, where the
     OV9281 already bottoms out inside ~2 m.
  4. **FSIN / STROBE timing diagrams** — setup/hold, latency from FSIN edge to integration start, STROBE
     assertion window vs actual integration. This is the load-bearing one for chip-phase locking.
  5. **Gain map** — manual gain steps, linearity, and where read noise sits per step.
  6. **Driver situation** — is there a reference Linux/V4L2 driver, or is it write-from-scratch? Ask
     specifically whether anything exists against libcamera / the RPi kernel tree.
  7. **QE curve** at 850 nm, not just the headline 60 % — and dark current vs temperature for a sensor
     that will sit in a sunlit enclosure.

### [031 — STUDY] Code-derived shutter sync + sub-100% chip-on pulsing

- **Trigger**: after the emitter power/cooling + RC-osc-stability bench is characterized; when the emitter pulse regime (peak / duty) is being optimized against the camera.
- **Scope**: two coupled ideas —
  - **Adaptive exposure gating**: acquire wide-open (max shutter, to *locate* signal), then once a code is decoded, derive a per-emitter chip-phase/sync pulse from the code decoder and *narrow* the camera exposure to just around the expected pulse — improving background rejection and letting the emitter run a short pulse. Each emitter has its own independent RC clock, so this is a per-code phase estimate; **two emitters = two independent clocks**, so one narrowed window can't serve both at once (harder, not impossible — interleave, or narrow only after single-target hand-off).
  - **Sub-100% chip-on duty**: pulse the LED for only a fraction of each ON chip (e.g. 25%) instead of full-on, cutting average power / heat / di-dt (see the power-cooling budget thread). Bounded below by the async frame-capture floor (LED-on ≥ ~1 frame period so an un-synced camera never misses an ON chip); the code-derived sync above is what would let the pulse go *shorter* than that floor.
- **Payoff**: lower emitter average power → cooler LEDs, longer runtime, smaller supply-load transient → **better RC-osc stability (the 031 objective)**. Trades against matched-filter oversampling margin; needs the FSIN/STROBE + decoder-phase plumbing.
- **Flight caveat**: emitter (target craft) and camera (tracker craft) can't be genlocked in the air — the code-derived sync is receiver-side only (camera locks to the decoded code phase; emitter stays free-running).

### [030 v1 — UNPARKED 2026-05-08] CRRCSim mod_inputdev tracker integration (M11.preA)

- **Status**: UNPARKED. Routing decision 2026-05-08: m91 minisim run showed loop closes structurally, but smoke results that matter for sim-to-real must run on FDM-driven physics. Pulling crrcsim integration forward from `[030 v1+]` BACKLOG into v1 path before formal smoke + analytics.
- **Scope**: mirror M6a-M6e strategy split (`PathgenStepper` / `TrackerStepper`) into `crrcsim/src/mod_inputdev/inputdev.cpp`. Sub-checkpoints T079-T083 in `specs/030-tracker-mode/tasks.md` Phase 6.
- **Trigger satisfied**: minisim m91 informal smoke green; operator routing 2026-05-08 chose FDM-grade smoke as v1 acceptance.
- **Why this entry stays separate from M11.preB**: mod_inputdev integration (M11.preA) = make tracker training WORK on FDM. mod_robots/RobotProgrammable (M11.preB, below) = make two-aircraft display VISIBLE during training. They're orthogonal; M11.preA is load-bearing for v1 smoke, M11.preB is optional.

### [030 v1 — UNPARKED 2026-05-08] Live two-aircraft display in crrcsim (RobotProgrammable + mod_robots) — M11.preB

- **Status**: UNPARKED, optional. Land alongside M11.preA only if operator wants to watch tracker training in crrcsim's 3D viewer mid-run (rather than playback the M2 dmp via the M9 renderer after-the-fact).
- **Trigger**: M11.preA outcome — if FDM-grade smoke needs live visual debugging, M11.preB unblocks it. Otherwise defer further (post-v1).
- **Scope**: new `crrcsim/src/mod_robots/robot_programmable.{h,cc}` — `RobotBase` subclass consuming an in-memory pose stream pushed from autoc; `Robots::AddRobot` integration so autoc-side registers the programmable target per scenario; per-scenario teardown / reset. ~150 LOC sketch per [reference_crrcsim_mod_robots.md](../../.claude/projects/-home-gmcnutt-autoc/memory/reference_crrcsim_mod_robots.md). Sub-checkpoints T084-T085 in `specs/030-tracker-mode/tasks.md` Phase 6.
- **Source design notes**: 030 spec FR-002 (original v1 deferral note); 030 plan M4 (was deferred milestone description); research.md R1 (decision rationale).

### [030 v1+ — POST-FLIGHT-PROOF] Xiao tracker-mode prototype (own milestone)

- **Status**: parked at v1+. Xiao firmware currently has zero 030 tracker-mode awareness — `TrackerInputs`, `gather_tracker_inputs`, mode select, and beacon source are all absent. Confirmed 2026-05-09: `grep -rn 'TrackerInput\|gather_tracker\|TRACKER' xiao/src` returns empty; `gather_tracker_inputs` is gated `#ifndef ARDUINO` in [src/nn/evaluator.cc:427](../src/nn/evaluator.cc#L427) so it's intentionally excluded from the xiao build.
- **Trigger**: serious training results in sim with cruise-norm + dist-tanh inputs (post-2026-05-09). Don't ship to xiao before the desktop signal proves the architecture.
- **Scope** (≈M11.preB-sized, not a patch):
  1. Compile-time mode select: `-DAUTOC_MODE=TRACKER` plumbing in xiao/PlatformIO; cherry-pick `TrackerInputs` struct + `kCruiseSpeed_mps` + `kDistToBoundaryScale_m` constants from [include/autoc/nn/nn_inputs.h](../include/autoc/nn/nn_inputs.h).
  2. Beacon source: either fake (synthesized from a target pose stream over MSP for bench-only verification) or real (xiao camera SoM + perception front-end — much bigger lift, ties into the 031 perception-front-end backlog item).
  3. Port `gather_tracker_inputs` body to ARDUINO build (currently excluded). Distance-to-boundary needs an arena-config source on xiao; consider hard-coding for v1 since real flight has no cylinder.
  4. Renderer / blackbox parity for tracker NN log lines (currently only pathgen format is parsed by [tools/renderer.cc:2239](../tools/renderer.cc#L2239)).
- **Why parked**: tracker-mode v1 is sim-only (no hardware deployment in this milestone). Premature xiao porting risks debugging firmware against unstable sim-side inputs. Once cruise-norm + tanh saturation prove out in long bakes, snapshot the contract and port as one coherent piece.
- **Bundle: xiao NN-forward-pass codegen optimization** (filed 2026-05-13). Surfaced from real-flight xiao log line `MSP pipeline: eval=2.3/2.6/7.4ms` for the 1923-weight pathgen NN. Pure-MAC estimate on Cortex-M4F @ 64 MHz is ~0.37 ms; actual measured mean is 2.6 ms = **~6.5× overhead** beyond pure MAC. The bottleneck is the generic table-driven loop in `nn_forward_recurrent` ([src/nn/evaluator.cc:160-249](../src/nn/evaluator.cc#L160-L249)): `std::vector::size()` + `operator[]` indirect lookups in hot loops, `getTopology()` + `getRecurrent()` building std::vector from static arrays each call, `fast_tanh()` function-call overhead per neuron, telemetry-pointer null-check per neuron, buffer-swap pointer dance per layer, generic 64-wide stack-scratch + heap-fallback path. Replace with true straight-line codegen that emits unrolled MAC sequences with weights as inline `.rodata` immediates, tanh inlined as polynomial. Estimated 3-5× speedup on Cortex-M4F (compiler can keep weights in FPU registers, no vector indirection, no function-call overhead). Becomes load-bearing as NN topology grows (T-102 32r tracker, 032 wider inputs, eventual M3 CNN/transformer). Tool change: `tools/nn2cpp.cc` emits straight-line code per (layer, neuron) instead of writing the existing table-driven shim.

### [BACKLOG] Multi-camera variant experiments

- 030 v1 ships single-camera. Multi-camera *interface* is in v1 (per FR-003b — independent per-camera parameter blocks, no assumption of matching configs). *Exercising* the interface is backlog: asymmetric wide+narrow, stereoscopic, wide+telephoto with parallax offset, forward+downward-tilted secondary. Trigger: when 030 smoke-test green and operator wants to use the sim as a camera-spec sandbox (US3-style sweeps) for hardware-design decisions.

### [BACKLOG] ~~Minisim retire / stub / remove~~ → **034 US1 DONE** (2026-05-30)

- Project-level decision surfaced by 030 scoping, captured in 030 D12. Three options: ignore (default), stub, remove. Decision happens at the moment a 030 schema change first forces a touch on `tools/minisim.cc`. Default-to-ignore until then; if 030 plan-phase work hits minisim, upgrade to remove rather than spend porting cost.
- Files: `tools/minisim.cc`, `CMakeLists.txt:100-106`, audit `tests/` for hard dependencies.
- **Update 2026-05-06**: trigger fired during 030 M6a (PathgenStepper extraction) + M6c/d/e (tracker-mode dispatch wired in minisim per session 2026-05-06 routing decision). Per operator call, minisim stays alive through v1 tracker mode rather than retiring. Retirement decision now contingent on 030 smoke outcome.
- **CLOSED 2026-05-30 (034 US1)**: `tools/minisim.cc` deleted, build target removed, config field renamed `Minisim*` → `Worker*` across all `.ini` files (no back-compat alias per Constitution III). `PathgenStepper.{h,cc}` deleted (was minisim-only). crrcsim is the sole worker path. Test-of-record was the M1 eval-parity gate, satisfied implicitly across all 034 bakes.

### [BACKLOG · ➡️ MOVED → 046-m2-tracking] Airframe self-occlusion calibration (re-enable D10)
> ➡️ **2026-11-30**: Seeded into [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.5 alongside `SignalAmbientKnee` field trials.

- **Surfaced 030 M8b (2026-05-07)**: spec D10 specifies airframe self-occlusion via a chase-body-frame AABB proxy; ray from camera to beacon hitting the proxy ⇒ beacon flagged occluded (sentinel). The placeholder hb1 proxy used through M5/M6/M8 is too coarse — `box ∈ [(-0.6, -0.6, -0.05), (+0.4, +0.6, +0.20)]` puts the camera mount (`z=-0.05`) **exactly on the proxy top boundary**, so any forward-and-slightly-down ray (the geometry seen at every M8b smoke tick) clips the proxy at t=0 and exits via the wing leading edge. Result: every beacon flags occluded for the first half-meter of any descending ray.
- **Workaround in M8b**: compile-time constant `kAirframeOcclusionEnabled = false` in `include/autoc/eval/camera_projection.h`. Production tracker mode currently runs **transparent** (no occlusion check). Per operator routing 2026-05-07: this is intentionally compile-time, not a runtime knob — once sim training shifts to real-flight prep, occlusion is on forever, so a .ini knob would just be lifecycle drag. One-line code change to flip when ready.
- **What's needed to flip back on**:
  - **(a) Real airframe geometry from operator** — actual hb1 fuselage + wing dimensions, not the placeholder. Operator committed to providing post-M8.
  - **(b) Camera mount with clearance** — either physical mast above wing top OR a tighter proxy that doesn't include the wing leading edge. Spec D10 may need refinement on what "top-of-wing-chord mount" means in the model.
  - **(c) Multi-shape proxy** — fuselage + wings as separate AABBs (or a coarse mesh) instead of a single union AABB. The single-AABB pessimism is the proximate cause; even with real dimensions, the bounding box of "fuselage + extended wings" includes a lot of empty space the camera CAN see through.
- **Test impact when re-enabling**: `tests/beacon_projection_tests.cc::AirframeProxyOccludesEmitsSentinel` and `AirframeProxyMissesDoesNotOcclude` construct AirframeProxy{} directly with `enabled` defaulting to `true` in the struct, so they exercise the occlusion-fires path regardless of the production constant. No test changes needed when flipping the constant.
- **Files**: `include/autoc/eval/camera_projection.h` (compile-time `kAirframeOcclusionEnabled` + `defaultAirframeProxyHB1()`), `src/eval/camera_projection.cc` (`projectBeacon` step 4c gates on `input.chase_airframe.enabled`).
- **Trigger to act**: when operator delivers real airframe geometry, or when smoke-test signal indicates training is hurt by the lack of occlusion (NN exploits an "X-ray vision" loophole that won't exist on the real hardware).

### [BACKLOG] ~~M1 vs M2 dmp disambiguation in S3~~ → **034 US3 DONE** (2026-05-31)

- **CLOSED 2026-05-31 (034 US3 / T033)**: chose option (A) run-id prefix. The run-id prefix is now caller-supplied per mode at the call site (`src/autoc.cc`): `tracker-` when `cfg.mode=="tracker"`, else `autoc-`. The mode→prefix decision is factored into the pure `autoc::runIdPrefixForMode()` (`include/autoc/util/run_id.h`) and unit-tested (`tests/run_id_prefix_tests.cc`, T034). Existing v=1 runs keep their `autoc-` prefix (no break).
- **Surfaced 030 M8b (2026-05-06)**: pathgen-mode (M1, source) dmps and tracker-mode (M2, output) dmps share the same S3 bucket (`autoc-storage`) and the same key shape (`<run-id>/genN.dmp`). The run-id format is identical (`autoc-<seed>-<timestamp>Z`) for both — there's no way to tell them apart from the key alone.
- **Why it matters**:
  - Tools that auto-pick "latest run, last gen" (renderer's no-key default, nnextractor's no-keyname default) will silently pick the WRONG kind. A v=2 tracker dmp picked by a v=1-only consumer (renderer pre-M9) chokes on `cameraViewList`; a v=1 source dmp picked by a tracker-aware consumer succeeds but misleads ("cameraViewList: empty (pathgen-mode dmp)" — operator wonders if their tracker run failed to record).
  - As more tracker runs accumulate alongside pathgen runs, the auto-pick mode becomes a coin flip.
- **Options**:
  - **(A) Run-id prefix convention**: tracker-mode autoc generates run-ids like `tracker-<seed>-<timestamp>Z` instead of `autoc-<seed>-<timestamp>Z`. Tools filter on prefix when auto-picking. Smallest change, easy to grep, doesn't break existing v=1 runs (they keep the old prefix).
  - **(B) Subdirectory split**: `autoc-storage/tracker/<id>/genN.dmp` vs `autoc-storage/<id>/genN.dmp`. Cleaner separation but more change.
  - **(C) Inline version suffix**: `genN-v2.dmp` per-file. Simplest filter rule but spreads the convention across every dmp filename.
  - **(D) Load + dispatch on cereal version field**: auto-pick scans S3 ListObjects, opens a few candidate files, picks the most-recent matching the wanted version. Wasteful for "auto-pick latest" since LIST is fast but GET is per-file.
- **My lean**: (A) — autoc reads `Mode = tracker` and prepends `tracker-` to its generated run-id. Operator-friendly grep + tools' auto-pick stays simple (`prefix=autoc-` for pathgen, `prefix=tracker-` for tracker).
- **Trigger to act**: when a non-trivial tracker run history accumulates AND the operator is mixing pathgen + tracker runs in the same workflow. Until then, manual key specification works around it.

### [BACKLOG] ~~AutocConfig auto-print / extensible parameter dump~~ → **034 US3 DONE** (2026-05-31)

- **CLOSED 2026-05-31 (034 US3 / T027)**: chose the X-macro option. `AUTOC_CONFIG_FIELDS(X)` is now the single-source field list; `include/autoc/util/config.h` (decl), `src/util/config.cc` (parse), and the `src/autoc.cc` startup print block all generate from it — the three-place edit is gone. The 034 craft σ knobs + `EnableCraftVariations` flag (T038) were added by editing the one macro list. A config-dump test asserts every active key prints (T028).
- **Surfaced 030 M6e (2026-05-06)**: `src/autoc.cc` startup logging is hand-coded `*logger.info() << "Key: " << cfg.field << endl` for every AutocConfig field. Adding the 030 tracker-mode block (~30 new fields across Source / Trail / CrashHull / Arena / Camera / Beacon) made the fragility obvious — every new knob requires both an AutocConfig field add, a parser line in `src/util/config.cc`, AND a manual print line in `autoc.cc`'s startup dump. Three-place edit per knob.
- **Why it matters**: future feature work (M7 tracker fitness, 031+ camera-config experimentation, etc.) will keep adding knobs. Drift between "config printed" and "config used" is silent — operator looks at the log, doesn't see the new field, assumes default; meanwhile the new knob is active in the run.
- **Options**:
  - **X-macro list** (`#define AUTOC_CONFIG_FIELDS(X) X(int, populationSize, 500) X(int, numberOfGenerations, 50) ...`): single source of truth, generates field decl + parse + print. Familiar pattern (already in tree for some structures?) but adds preprocessor density.
  - **Cereal-to-text adapter**: AutocConfig already could carry a `serialize` template; adding a JSON-archive output pass produces a structured dump for free. Cleaner from a typesystem perspective but requires cereal/json or hand-rolling.
  - **Reflection-via-tuple-of-members**: C++17 alternative — compile-time list of `std::tuple<std::string_view, MemberPtr>` pairs that print(field) + parse(field) iterate over. Modern but more complex to set up.
- **Trigger to act**: when the next milestone adds 5+ knobs (likely M7 tracker fitness), before the manual-print drift bites.
- Files: `include/autoc/util/config.h`, `src/util/config.cc`, `src/autoc.cc:1402-1462` (startup print block).

### [BACKLOG 037 · 🔶 PARTLY ACTIVE → 045 Phase 0c (`INI_MAX_LINE` + line numbers)] Config system: stack INI files (base + overrides, last-value-wins)
> 🔶 **2026-11-30**: The 2026-07-07 asks (`INI_MAX_LINE` bump + parse-error line numbers + unknown-key fail-loud + `;#` comment handling) are **active in 045 Phase 0c (US8, T101)**. Stacked multi-file INI / `[section]` TOML migration remains deferred here.

- **Surfaced 037 (2026-06-09)**: the six `autoc*.ini` files duplicate most keys, so any change (new key,
  retuned value) must be hand-applied to each and they silently drift -- the 037 `ControlIntervalMsec`,
  craft actuator-dynamics sigmas, and tightened entry sigmas each had to be touched in 3-6 files, and the
  `autoc-eval-*.ini` copies lagged. inih only parses a single file.
- **040 T021 data point (2026-07-28) — the drift is now a correctness hazard, not just tedium.** Reproducing
  the t9 M2 training run for a bit-identity gate required hand-aligning **four** fields in
  `autoc-eval-tracker.ini` — not just the obvious `TrackerSourceRun`/`Bucket` + `Seed`, but the scenario
  **shape** (`SimNumPathsPerGeneration` 7→6, `WindScenarios` 7→49), because the file had been left
  configured for the t10 novel-geometry exercise. **One shared eval ini is doing two incompatible jobs**
  (training-repro vs novel-geometry generalisation) with only a comment separating them.
  - It failed loud and correctly — *"seed table (49) not 1:1 with source list (294)"*, the 7×7 t10 grid
    against the 6×49 t9 source — so the guard earned its place. But the guard only catches the *count*
    mismatch; a config that differed in sigmas or enables would have produced a plausible wrong number.
  - **Open design question the operator named (2026-07-28)**: must an M2 run assume the *same scenario
    shape* as its M1 source? Today the 1:1 seed-table check enforces exactly that, and it is what couples
    the eval ini so tightly to whichever run it last served. Relaxing it (M2 shape independent of M1, or
    running more scenarios than the source provides) is the design fork that has stalled this item.
  - **Status: deliberately deferred 2026-07-28** — *"we have had various ideas… gave up for now and keep
    the ugly setup"*. Recorded so the next attempt starts from the fork above rather than rediscovering it.
  - Related: **Self-describing dmp** (record the config block in every gen dmp) below — the other half of
    this problem, since a run that carries its own config makes "reproduce run X" a lookup instead of an
    archaeology exercise. The two should probably be designed together.
- **Want**: replace the single-file load with a config system that supports STACKING multiple INI files
  in "last value wins" order, so e.g. `-i base.ini -i m2.ini -i eval.ini` composes (base + overrides).
  The eval / visual / tracker variants then become thin override files over one base, eliminating drift.
- **Options**: a small layered wrapper over inih (parse N files in order into one reader); or a more
  standard library (toml++ / libconfig / cpptoml) if we also want typed sections. Whatever lib must still
  feed the X-macro auto-parse/auto-print (`AUTOC_CONFIG_FIELDS`) and preserve determinism + the
  fail-loud-on-missing-required-key behavior (e.g. `ControlIntervalMsec`).
- **Care**: extend the existing single `-i` flag to a repeatable `-i` (order = precedence).
- **Also want `[section]` grouping (2026-06-17)**: the flat key list has no structure, so related keys
  drift apart and flags vs parameters blur — e.g. 038's `EnableHullCrashPenalty` (a flag, belongs with
  the other `Enable*`) vs `HullCrashPenaltyFactor` (a parameter, belongs with the fitness/`Fit*` block)
  had to be hand-placed into two different spots in all six files. A standard `[section]`-based reader
  (toml++ / cpptoml) would let the schema express `[variations]` flags vs `[fitness]` params so
  placement is structural, not manual. Pairs naturally with the layered-stack idea above.
- **Also: decouple unit/contract tests from the production inis (2026-06-20)**. `contract_tracker_config_tests.cc`
  reads the *mutable* repo-root `autoc-tracker.ini` and pins **tunable** values as "drift gates" —
  `FlightArenaRadius==80`, `CepGateThreshold==1.25`, `BeaconEmissionConeDeg==270`, `BeaconLeftMountY==-0.45`,
  … — so tuning any of them breaks the unit suite. Surfaced when changing `FitStreakThreshold` 0.5→0.3:
  an over-long inline comment pushed that line past inih's 200-char `INI_MAX_LINE`, failing
  `OperatorIniParsesClean` (good catch) — but it exposed that the suite is hostage to the file we
  deliberately change. **Principle**: unit/contract tests validate the *parser + schema + loud-fail*
  against **test-owned fixtures** (the `writeTempIni(...)` tests already do this correctly), never assert
  mutable production values. **Fix**: strip the tunable-value pins; keep at most a minimal "production ini
  parses clean + required structural keys present (`Mode`, `TrackerSourceRun`)" guardrail (or drop the
  production-ini dependency entirely and rely on autoc's startup fail-loud + fixtures). Pairs with this
  item because the layered base+override stack shrinks the production-ini surface a test would touch, and
  a typed `[section]` schema makes "valid config" a structural property to fixture-test, not a value list.
- **Recurred + two concrete asks (operator 2026-07-07)**: adding `EnablePredictorHead = 1` (038 US3)
  with an explanatory inline comment made the tracker-ini line 216 bytes — past inih's ~200-char
  `INI_MAX_LINE` — so autoc aborted at startup with a bare `FATAL ERROR: Cannot parse configuration
  file 'autoc-tracker.ini'` (`src/util/config.cc:53-54`), **no line number, no reason**. Cost a bisect to
  localize. Two fixes wanted, independently useful:
  1. **Allow long lines**: raise or remove the `INI_MAX_LINE` cap (bump the inih define, or switch to a
     reader that streams lines) so a legal `key = value  # long comment` never fails on length. Comments
     documenting a knob shouldn't have to be truncated or moved off-line.
  2. **Diagnose the fault**: `ini_parse` returns the offending 1-based line number in `ParseError()` —
     surface it. The message should read `Cannot parse '<file>': line <N>: <the line text>` (+ a hint for
     the common causes: over-length line, missing `=`, stray `[`), instead of the current opaque string.
- **Trigger to act**: the next time an ini-wide change has to be hand-applied across all six files.
- Files: `src/util/config.cc` (load + `ParseError()` line-number surfacing), `include/autoc/util/config.h`,
  `tests/contract_tracker_config_tests.cc` (decouple from production ini), the six `autoc*.ini`.

### [BACKLOG — pre-work for the feature after 039 · ✅ SUPERSEDED 2026-10-25] Trainer-populated (write-through) analytics cache — kill the S3 re-fetch tax

> ✅ **SUPERSEDED 2026-10-25** by the blob-level write-through/read-through dmp cache, now
> [045 FRONT TASK](045-m2-tracking/README.md#-front-task--write-through-dmp-cache-on-the-training-box-filed-2026-10-25)
> (indexed under § Infrastructure at the top). That cache sits under every report pass, so a trainer-side run-summary row no longer
> saves an S3 fetch. Kept for the history.

> **Scheduling (operator 2026-07-06)**: NOT an 038 item. Slate as pre-work / early task for the feature
> *after* 039 (touches the trainer hot-path + analytics format + generate_pngs; wants its own careful
> rebuild-perf pass, not a mid-038 insertion). Interim mitigation until then: `GENERATE_PNGS_CACHE=<persistent
> path>` so the cache survives reboots.


- **Surfaced 2026-07-06** (t5 PNG refreshes timing out on S3 fetch): `generate_pngs` derives the per-gen
  run-summary by pulling one dmp per gen from S3 and running `dmp-dump --run-summary`. During a live run
  (or right after a reboot wipes `/tmp/generate_pngs_cache`) that's hundreds of slow S3 round-trips for data
  the **trainer already had in-memory** when it computed the gen.
- **Want (operator 2026-07-06)**: have the **trainer append the per-gen run-summary row to the local cache
  as it runs**, right after the S3 dmp upload — a write-through cache in the volatile dir. `generate_pngs`
  then reads a warm cache and fetches nothing for gens the run produced; **S3 stays the source of truth /
  fallback** (missing cache ⇒ re-derive from S3 exactly as today). Pure optimization, no new correctness
  surface. Fixes the common case (live monitoring = always-warm cache); only post-reboot analysis of a
  *finished* run re-fetches.
- **Design**: factor the run-summary-row computation into ONE function used by both the trainer (live
  append) and `dmp-dump --run-summary` (post-hoc/fallback) so a trainer-written row is byte-identical to a
  dmp-derived one and can't drift. Write to the exact key `generate_pngs` reads
  (`${CACHE_DIR}/<run-id>__dmp<DSIG>_summary.csv`); the DSIG (dmp-build signature) keying already guards
  version splicing. Optionally also emit the `dynamics_progress` per-gen CSV row live (the other slow S3
  path). Consider `GENERATE_PNGS_CACHE=<persistent path>` as the interim mitigation until this lands.
- **Relates to**: `project_dmp_driven_analytics_backlog` ("run-summary slower than data.dat during live
  runs; cache to avoid re-fetch") and the log-slimming goal (the trainer already logs most of these fields
  in `#NNGen`/`#GenDiag`).
- **Files**: `src/autoc.cc` (per-gen live append), a shared run-summary-row helper (new or in
  `tools/dmp_dump.cc`'s run-summary path), `scripts/generate_pngs.sh` (already reads the cache — no change
  beyond finding it warm).

---

## 027 carry-forward → 028 deeper-rnn

[028 spec](028-deeper-rnn/spec.md) inherits the architectural and
incentive bets that 027 plumbed but did not validate.
[027 findings.md](027-recurrent-nn/findings.md) is the consolidated
record of what was built, what happened in rnn1/2/3, and the four
not-yet-disambiguated failure modes — required reading before
working any of the items below.

Items: either "in tree, restored later" (CADENCE7-REDUX markers —
flip to re-enable) or "investigate before retraining":

### [NEXT — 028] D-simple recurrent NN

- 1923-weight recurrent topology (16-wide layer 2 W_hh) plumbed in
  `include/autoc/nn/topology.h`, `src/nn/evaluator.cc`,
  `src/nn/population.cc`, `src/nn/serialization.cc`, `tools/nn2cpp.cc`,
  `tools/minisim.cc`, crrcsim `inputdev_autoc.{h,cpp}`.
- Currently disabled: `NN_RECURRENT[]` all-false in topology.h. Flip
  layer 2 to `true` and update `static_assert` from 1667 → 1923.
- Three rnn experiments (rnn1, rnn2, rnn3) failed to descend below
  cadence7 plateau — failure mode not yet diagnosed.

### [NEXT — 028] C2 stability lexicase axis (027 v4)
> ⭐ **SUPERSEDED 2026-10-05 → 043 T102 (excess rotation over the path's demand).** The amplitude form `Σ(|out|−1)` was the wrong quantity; the rate form `Σ|Δu|` was tried as a lexicase dimension in 015 and reverted (pegged output ⇒ Δ=0 ⇒ "perfectly smooth"); fixed-cap load forms are parameter tuning. The parameter-free measure is the craft's rotation **minus what the path demands** (measured 4.9× on t3) — see `043-acro-dual-loop/tempered-control-first-principles.md` § 6. This also realises the deferred "Path-Relative Smoothness" entry below.

- `Σ_t (|out_pt|-1)+(|out_rl|-1)` per scenario, on `ScenarioScore`.
- Plumbed in `src/eval/fitness_decomposition.cc` and
  `src/eval/selection.cc` (commented out behind CADENCE7-REDUX).
- Restore: uncomment the `pool.push_back({s,
  &ScenarioScore::stability_score, 0.5})` in selection.cc.

### [NEXT — 028] C2 energy lexicase axis (027 v3)

- `Σ_t (out_th-1)/2` per scenario, on `ScenarioScore`. Same plumbing
  pattern as stability above; same restore path.

### [NEXT — 028] rnn1/2/3 failure-mode disambiguation

- Required prework before any 028 retraining. Four candidate
  failure modes documented in
  [`027/findings.md`](027-recurrent-nn/findings.md) §"Plausible
  failure modes" — covered by one cheap experiment.
- Cleanest first experiment: **D-alone diagnostic** (D-simple ON,
  C2 axes OFF). Outcomes drive different 028 directions per the
  table in [`028/spec.md`](028-deeper-rnn/spec.md).

### [DEFERRED — post-028] Re-enable Selection027 multi-objective tests

- 4 tests renamed `DISABLED_` in `tests/selection_tests.cc:152+`
  for the cadence7-redux build. Restore once C2 axes are
  uncommented in selection.cc.

### [DEFERRED — post-028] Xiao-side recurrent forward pass

- `nn2cpp` already emits the C code (W_hh mat-vec, hidden-state
  array, `nn_reset()`), but `xiao/src/generated/nn_program_generated.cpp`
  is not regenerated/built/flashed.
- Triggered by 028's sim gate clearing — same discipline as 027.

### [041 CANDIDATE — operator direction 2026-08-01 · ➡️ MOVED → 046-m2-tracking] Make the predictor earn its keep
> ➡️ **2026-11-30**: Seeded into [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.1–3.2 (paired with audit finding **F-13a** `SPAN_RATE` aux predictor `tanh` clipping and the two 1-tick alignment bugs below).

**Status change 2026-08-01**: this entry was first written around *design*
hypotheses. It has been rewritten around **measurement** — the span/closure head
was instrumented on the live 040 t1 run and carries **no usable information**.
That closes several questions the earlier draft left open, and reorders the work.

---

#### MEASURED — the head is not learning, and rescaling will not save it

Reproduce with `specs/040-camera-redo/predictor_signal.py` (new script, not an
edit to `predictor_analysis.py`). Source: 040 t1 elite @ gen ~709, 294 scenarios,
132,690 ticks, ~93-97k visible (t, t+h) pairs per horizon.

| horizon | r(level) | **r(Δspan)** | **r²(Δ)** | raw \|e\| | after IDEAL rescale | persistence |
|---|---:|---:|---:|---:|---:|---:|
| +50 ms | −0.061 | −0.024 | 0.06% | 0.6828 | 0.0347 | **0.00407** |
| +100 ms | +0.036 | +0.005 | 0.00% | 0.6845 | 0.0346 | **0.00584** |
| +150 ms | **+0.103** | −0.008 | 0.01% | 0.5530 | 0.0342 | **0.00748** |
| closure rate | — | −0.018 | 0.03% | — | — | — |

Also: **best error at every horizon occurs at GENERATION 1** — the random
initialisation. 709 generations produced wander in the 0.5-0.85 band, nothing else.

**Three findings, in order of importance:**

1. **THE METRIC IN USE IS THE WRONG ONE.** `computeSpanPredictionError` scores
   mean \|predicted − realized_span\|, and that conflates offset/scale error with
   information content. Span is SLOW — it moves ~0.0075 rad per 150 ms against a
   ~0.049 rad level — so **persistence ("assume no change") is already right to
   within 15%**. Predicting the *level* is therefore trivial and beats nothing.
   The only statistic that matters is **r(prediction, Δspan)**, and it is
   **≈ 0 at every horizon**.

2. **The +150 ms "tilt" is real but is the head learning the MEAN.** Operator
   spotted a tilt in the +150 ms calibration scatter — correctly, it is the only
   horizon with a positive level-correlation (r = +0.103). But r(Δ) = −0.008
   there. The head has partly learned "span is about 0.06", a constant that
   persistence already encodes. There is a physical reason the tilt appears only
   at the longest horizon: at +50 ms the change is buried in grid quantisation,
   and by +150 ms the closure trend has cleared the noise floor. The horizon 038
   picked for actuation-lag reasons is also the shortest one with any SNR.

3. **The parameterisation is broken, and fixing it is NOT sufficient.**
   Predicted mean +0.27, sd 0.59 vs realized mean +0.062, sd 0.049 — a ~12×
   scale error, because `fitness_decomposition.cc:70` compares a raw bounded NN
   output directly against a 0.049-rad target with no scaling, wasting ~95% of
   the output range. But applying the **ideal** linear recalibration still leaves
   4.6-8.5× WORSE than persistence. Scaling is a necessary fix, not the fix.

*(Ruled out: lexicase ε is NOT the problem. `LexicaseEpsilonMode = mad` is on and
the 0.5 floor is skipped entirely in MAD mode — `selection.cc:123-134`.)*

This quantifies 038's "structurally worthless as posed" and supplies the mechanism.

#### The cost being paid right now

The prediction axis is **one of three axes × 294 scenarios** in the lexicase pool
— a third of all test cases — selecting on a channel with r² ≈ 0. Individuals win
on prediction luck and carry mediocre control through. This is not an inert
axis, it is an actively harmful one.

---

#### E1 — ablate the head (do this first; cheap, and may be a win on its own)

`EnablePredictorHead` 0 vs 1, everything else fixed. **Not a neutral ablation** —
it returns a third of selection pressure from a dead channel to axes that mean
something, so the prior should be that tracking IMPROVES. Run on **M1**, which
climbs fast and reliably at pop 3000 / single longSequential / 16 winds
([[project_m1_basic_learner_validated]]) — hours, not a 27 h M2 bake.

If E1 wins, that is the finding, and everything below is optional.

#### E2 — is the target learnable AT ALL from these inputs?

Before building anything, settle whether Δspan is predictable from the 58-input
history window by ANY model. Fit an offline regressor (ridge / small MLP) on the
recorded per-tick CSV — no training run, no simulation, minutes of work. If an
offline model cannot beat persistence on Δspan either, **the task is impossible
as posed** and no architecture change rescues it. That is the cheapest possible
kill-shot and it should precede E3.

#### E3 — if E2 says the signal exists: fix the objective, then actuate

Only worth building if E2 clears. In order:
- **Score Δ, not level.** Target `span[t+h] − span[t]` against a persistence
  baseline of zero, so the objective cannot be satisfied by learning a constant.
- **Scale the output** into the target's domain so the usable range is not 5% of
  one output unit.
- **Then** actuate — the wrap's package (consume forecast as input; first-class
  axis; re-target across blindness). Feeding the forecast into the SAME recurrent
  net may be redundant (the hidden state that made the prediction also makes the
  control); the non-redundant signal is the **prediction ERROR**, a
  Kalman-innovation term saying "my model is wrong right now".

#### E4 — value head instead of world model (the bigger swing)

`span` is a *world-model* target: where the target will be, not whether that is
good. The objective is `stepPoints`. A **value head** predicting accumulated
future score has four advantages: prediction accuracy IS objective accuracy (no
proxy gap); the horizon becomes a discount rather than a guess; the Monte-Carlo
target costs **zero extra simulation** (`fitness_decomposition.cc` already
computes `stepPoints` per tick); and it **ports to M1 unchanged**, where a span
head cannot go at all because span needs beacons.

It also enables cheap lookahead: with a value head you do not simulate futures,
you **evaluate candidate actions** — k forward passes on a 16×16 RNN
(microseconds) rather than k physics steps. Rollout on the true FDM is ~10×
throughput (~6,270 sims/s → ~40 min/gen → ~3 weeks/800 gens) and is dead.

⚠️ Scoring actions rather than states is closer to Q than V, and this GA has no
actor-critic machinery. Biggest swing here, lowest confidence.

---

#### Honest caveats

- E1's measurements are from ONE elite of ONE run. Confirm on M1 before
  generalising.
- E4 is a proposal. 038 validated the critique; nothing has validated the fix.
- The r(Δ) ≈ 0 result says the CURRENT head learned nothing. It does not prove
  Δspan is unlearnable — that is exactly what E2 exists to decide.

**Prerequisite**: 040 closes and its t2 bake lands, so the predictor is judged
against a finished perception model rather than a moving one.

### [041 / BUG — found 2026-08-02 · ➡️ MOVED → 046-m2-tracking] `prediction_score` is scored one tick out of alignment
> ➡️ **2026-11-30**: Seeded into [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.2 (must fix before E2).

**Found while chasing a renderer artefact** (the POV reticle swimming during
playback of a single scenario). The renderer bug is fixed; this one is real,
pre-existing since 038 US3, and touches TRAINING.

**The offset.** `inputdev_autoc.cpp:764` pushes the INITIAL aircraft state once
at scenario start, before any NN tick, while camera views only begin at tick 1.
So the two recorded arrays are **not** index-parallel despite the M8b comment
saying they are — 368 states against 367 camera views:

```
cameraViewList[j]  <->  aircraftStateList[j + 1]
```

**What it does and does NOT affect** (checked, not assumed):

| consumer | affected? | why |
|---|---|---|
| **Perception / NN inputs** | ❌ **no** | `trackerHelper_.tick(aircraftState, …)` computes from the LIVE state passed in. No index lookup anywhere in the sim path. |
| **score / energy / stability / streak** | ❌ **no** | derived from `aircraftStates` alone; never paired with camera views |
| `vis_frac` (avgVis diagnostic) | ⚠️ 1 tick | `fitness_decomposition.cc:256`, explicitly *"Observation-only; no effect on fitness or selection"*. 1 in ~370 — cosmetic |
| **`prediction_score`** | ✅ **YES** | `computeSpanPredictionError(aircraftStates, cameraViewList[i])` pairs `states[t]` with `cams[t]`. It is a **live lexicase axis** (`selection.cc:95`, `EnablePredictorHead=1`) |

So the NN's inputs and the main objective are clean. The **predictor axis** has
been scored against a target shifted one tick for its entire life: a +50 ms
prediction is compared against the span two ticks later, not one.

**Why this matters for [the 041 predictor work](#041-candidate--operator-direction-2026-08-01-make-the-predictor-earn-its-keep):**
E2 asks whether Δspan is learnable at all. That question is **confounded** until
this is fixed — the head has never been scored against the target it was
supposed to predict. A one-tick shift degrades a short-horizon prediction
badly, though it does not by itself explain the measured r(Δ) ≈ 0 at every
horizon *including* the closure rate. Fix it first, re-measure, then decide.

**Fix**: pair `cams[j]` with `states[j+1]` in `computeSpanPredictionError` (and
in the `vis_frac` lookup for tidiness). ⚠️ **This changes fitness**, so it must
NOT land while a bake is running — workers re-exec `build/autoc`, so rebuilding
mid-run would switch the objective underneath a live run.

**Trigger**: after the 040 t2 bake completes, and before 041 E2.

### [041 — BUG, DEFERRED ON PURPOSE 2026-08-02 · ➡️ MOVED → 046-m2-tracking] The main M2 objective scores against the target one tick late
> ➡️ **2026-11-30**: Seeded into [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.2.

**Found by asking "where else does this shape appear?" after three display bugs
of the same kind** — which is the leverage argument in miniature: feature work
found the display bugs; a cross-cutting question found the objective one.

`fitness_decomposition.cc:205` pairs `targetTrajectoryList[i][stepIndex]` with
`aircraftStates[stepIndex]`, on the comment *"parallel-indexed … both pushed in
lockstep by the worker."* They are pushed in lockstep — but `inputdev_autoc.cpp:764`
pushes the INITIAL aircraft state once **before** the loop, unconditionally. So

```
states = 1 + N        targets = N        cameras = N     (368 / 367 / 367)
=> targets[j]  <->  states[j + 1]
```

**This is the objective, not a diagnostic.** `rabbitPosition` and
`targetPosition` feed `decomposeStepScore`, so the chase at tick *k* has been
scored against where the target was at tick *k+1* — since 030.

**Magnitude**: 50 ms at ~17 m/s ≈ **0.85 m**. Against `FitDistScaleBehind = 7 m`
that is ~12%; but the rabbit is *meant* to trail by `TrailDistance = 3.048 m`,
so the effective trail is ~2.2 m — a **28% reduction in the intended trail
distance**, systematically.

⚠️ **`CopiedTargetSample` carries NO timestamp**, so this is invisible in the
recorded data. Nothing short of reading the push sites could have caught it —
which is why it survived four features.

#### Why it is DEFERRED rather than fixed on the spot

Two earlier bugs from the same family were fixed immediately, because neither
touched the comparison basis (`prediction_score` was a broken axis with no
baseline value; the recorded camera pose was display-only). **This one IS the
objective**, and t2's whole purpose is the delta `t2 − t1`. Fixing mid-flight
would make those two runs differ in *two* ways — camera variation AND the
scoring basis — which is exactly the unattributable delta 038 taught us costs a
run.

The offset is systematic and **identical in t1, t2 and the 038-t9 baseline**, so
it shifts every absolute number while largely cancelling in the delta Phase 9
actually reports.

**Fix as the FIRST item of 041**, with a fresh t1′/t2′ baseline pair. 041 is
already a new-baseline moment for the predictor rework, so the correction rides
along free. **Reverse this call** if t2 returns an anomaly the 0.85 m offset
could explain — it is exactly the size that could flatter or damn close-in
tracking.

**Fix**: `targets[stepIndex - 1]`, guarded for `stepIndex >= 1`, plus the
zero-error-style assertion (see `SpanPrediction.PerfectPredictorScoresExactlyZero`).
**Proper indexing, not extra storage** (operator 2026-08-02) — and see the
grouped-record entry below for the structural version that makes the class
unrepresentable.

⚠️ **041 NEEDS A RESEARCH PHASE FIRST** (operator 2026-08-02). Not just this fix:
a deliberate dig through the code for this risk class *before* implementing
anything, since one cross-cutting question produced a finding that four features
of feature-shaped work had missed. Scope it as a phase with its own output — an
inventory of index-coupled contracts and structs with two lifetimes — rather
than folding it into the predictor work as a side task.

---

### [INFRA — 2026-08-02] Systematic scan: index-parallel collections with no assertion

**Operator direction**: "the backlog is a larger scan for this sort of
inconsistency across all functions."

**The failure class, stated precisely** so it can be scanned for rather than
stumbled on: *two collections written by different code paths, related by index,
with the invariant recorded only in a comment.* Four instances found in one
session, all with a comment asserting parallelism and **none with a test**:

| pair | verdict |
|---|---|
| `aircraftStateList` × `cameraViewList` → `prediction_score` | **was wrong** (fixed 2026-08-02) |
| `aircraftStateList` × `cameraViewList` → `vis_frac` | **was wrong** (fixed) |
| `aircraftStateList` × `targetTrajectoryList` → **the objective** | **wrong** (entry above) |
| recorded camera pose × projected bearings | **was wrong** (fixed) |

**What made them survive**: every one is invisible in the recorded data.
`CopiedTargetSample` has no timestamp; `CameraViewSample` has no tick index.
Nothing downstream could detect a shift, so the only witness was the code.

**Scan scope** — not just these arrays:
1. Every `std::vector` pair indexed by a shared loop variable across a
   producer/consumer boundary.
2. Every struct serving TWO lifetimes (RPC-only vs persisted). `ScenarioMetadata`
   in both roles cost a launch on 2026-08-02.
3. Every value duplicated in two places (`CameraConfig` default vs
   `hb1AirframeObstruction()` — that one HAS a test, and is the model to copy).
4. Every "compiled-in default vs recorded config" read — the self-describing-dmp
   item is the structural fix for a whole family.

**The test pattern that works**: construct data whose correct answer is EXACTLY
zero, then assert zero. Any pairing error becomes visible regardless of
tolerances, and a companion "shifted input must score visibly worse" test keeps
it honest. Both live in `fitness_decomposition_tests.cc` as a template.

**Operator direction 2026-08-02 on the fix shape**: *"stick with proper
indexing. Not additional storage."* A tick index per sample was one option and
is rejected — it pays permanent bytes on every tick of every dmp to paper over a
structural problem.

**The structural fix instead — retire the parallel lists.** Replace

```
aircraftStateList[i][k]   cameraViewList[i][k]   targetTrajectoryList[i][k]
```

with ONE list of grouped per-tick records:

```
tickList[i][k] = { state, cameraView, targetSample }
```

Then the invariant is not asserted, documented or tested — **it is
unrepresentable to get wrong**, because there is no second index to be off by.
It also deletes the whole failure class at the root rather than instrumenting
it: no tick index needed, no comment to trust, no test to remember. The extra
pre-loop initial state either joins the group or is stored once beside it, and
that choice becomes explicit instead of accidental.

Cost: a dmp schema change (greenfield, no version bump per project policy — old
dmps orphaned) plus every consumer. Real work, but bounded, and it is the last
time this class can bite.

### [SECONDARY / DOWN THE ROAD — operator 2026-08-03, downgraded 2026-08-04] Online craft identification: null the variations in flight, not in the weights

**Operator**: *"all craft variations have a chance to be nulled — and this isn't
during a training run — this is a dynamic online discovery of a craft
characteristic — the hardest of all, but common for people — trim, camera, etc —
all the variations that are craft related."*

Started as camera-boresight estimation; the general case is **every per-scenario
craft constant**, and the generalisation is the point.

#### What it changes

Today the variation set (034 US4's eight axes + 040's camera axes) exists to
force **robustness**: fixed weights must cope with the whole variation manifold
simultaneously. That is a large function to learn, and it is precisely the
search-space squeeze the operator named on 2026-08-03 — *"we have gradually been
increasing the complexity without additional weights to go along."*

The alternative is **adaptation instead of robustness**: identify the parameters
in flight, then control the identified plant. The weights no longer encode
"handle every craft" but "estimate this craft, then fly it" — a far smaller
function, learned with the same genome.

**It also reframes what the variations are for.** They stop being difficulty the
policy must tolerate and become **the training signal for the identifier**. A
variation the controller can null is no longer noise; it is what teaches it to
null.

#### Every axis is a constant mapping command → response

| axis | how a pilot reads it | plausible online estimator |
|---|---|---|
| `craftTrimDelta` (Cm_0) | "it wants to nose up" | running mean of pitch command in steady flight |
| camera boresight / roll | "the sight is off" | running mean of bearing (tail chase averages to centre) |
| `craftPitchEff` / `RollEff` | "controls feel heavy" | rate response ÷ commanded deflection |
| `craftThrustScale` | "it's a bit gutless" | accel ÷ commanded throttle |
| `craftDragDelta` | "it won't hold speed" | steady speed at known throttle |
| `craftServoSlew`, `thrustTau` | "it's laggy" | phase lag between command and response |
| `craftCGDelta` | "it's twitchy in pitch" | pitch-rate dynamics; couples with trim |

The shared structure: **a constant parameter, observable in the residual between
what was commanded and what happened.** First-order filters, not a bigger genome.

#### The hard parts, which are the interesting parts

1. **Observability requires excitation.** Trim shows up in steady flight; roll
   effectiveness needs roll input. A passive tail chase may never excite some
   modes. A pilot gets a control check on the ground — **the chase does not**,
   unless we deliberately spend early-episode ticks on exploratory inputs and
   pay for them in tracking. That trade is a real design decision, not a detail.
2. **Parameter coupling.** Drag and thrust both move steady speed; CG and trim
   both move pitch. Some pairs may be **unidentifiable separately** from passive
   observation, so the estimator should target the *combination* that affects
   control rather than the physical parameter.
3. **The bias/signal confound.** A persistent tracking lag looks identical to a
   boresight offset. Symmetric tail chase averages it out; asymmetric patterns
   would not.
4. **Ephemeral state is the FR-020a trap again.** Per-scenario, reset at every
   boundary, identically in both execution paths — the same trap that caught
   `AcquisitionState`, and `resetPerceptionState` is the one place that knows.
5. **Never adapt on no signal.** Do not integrate while blind, or the estimate
   drifts through exactly the dropouts it exists to survive.

#### ⚠️ The evidence that pointed here has been RETRACTED

This section previously argued from the t2 cap. **That cap was the
mount-inside-the-wing bug**, and t4 subsequently trained fine at ±10° with no
adaptation whatsoever. Nothing currently demonstrates that fixed weights cannot
absorb craft variation at the complexity we run today.

What survives is the *structural* argument: adaptation is cheaper than capacity,
and a GA pays for capacity twice (representation AND search). That is a reason to
expect this to matter eventually, not evidence that it matters now.

#### The experiment, if and when it is promoted

Raise variation until competence genuinely caps — **and prove the cap is not
plumbing** (a pinned diagnostic from generation 1 is the bug signature; a real
ceiling shows improvement then plateau). Then A/B the estimator against that
run. Starting from a demonstrated ceiling is what this entry lacked the first
time.

**Start explicit and start with ONE axis** (camera boresight, or trim — both are
running means and both are strongly observable in a tail chase). Feeding the NN
raw material and letting it learn the correction is more general and lands
straight back in the search-space problem.

Related: [[project_perception_control_two_loop]] — this is a third loop beside
perception and control, on a slower time constant.

### [SMALL — surfaced 2026-07-30 during 040 t1 launch · ➡️ MOVED → 046-m2-tracking] `tracker_dmp_inspect` bucket + .zst warts
> ➡️ **2026-11-30**: Seeded into [`046-m2-tracking/README.md`](046-m2-tracking/README.md) §3.4.

Two papercuts hit while spot-checking the first gen of an M2 run. Neither is
load-bearing; both cost a few minutes each time.

1. **Wrong bucket for M2 dmps.** Given a tracker ini it resolves the fetch
   bucket from `TrackerSourceBucket` (`autoc-m1`, the M1 *source*) rather than
   `S3Bucket` (`autoc-m2`, where this run's own output lands), so inspecting a
   run's own gen dmp by S3 key fails with "specified key does not exist" — while
   the banner confusingly prints `bucket: autoc-m2`. It is reusing the
   source-dmp loader path. Workaround: `aws s3 cp` locally first.
2. **A local `.zst` path is not decompressed.** Passing a local `*.dmp.zst`
   feeds compressed bytes straight to cereal, which reads a garbage vector
   length and dies with `std::bad_alloc` — and the error text then blames a
   *version mismatch*, sending you hunting a schema bug that is not there. The
   S3 path decompresses; the local path does not. Workaround: `zstd -d` first.

**Fix**: honour `S3Bucket` when the key is not the configured source, and sniff
the zstd magic on local files. The misleading version-mismatch message is
arguably the worse of the two — it points at the wrong cause.

### [NARROWED 2026-07-30 — post-028] Renderer scrubbing with hidden state

> **Scope note**: 040 T065a shipped scrub over RECORDED playback, where a step
> back is an index decrement and no hidden state is involved. What remains open
> here is only the harder case this entry was really about — scrubbing a view
> that RE-RUNS the network, where RNN hidden state cannot be rewound.

- 027 plan open decision #5: when user scrubs the timeline
  backwards, does the recurrent hidden state get recomputed from
  span start, or persisted forward-only? Currently no
  reconstruction; documented limitation.

---

## Legend

- `[NEXT]` - High priority, ready to start
- `[DEFERRED]` - Lower priority, will revisit
- `[DONE]` - Completed in 015 or prior

---

## NN Training Improvements (015) — active

Tracked in [specs/015-nn-training-improvements/tasks.md](015-nn-training-improvements/tasks.md).

Current milestone: robust repeatable training → flight test.

BIG-aero1 complete: 266 gens, fitness 2,955, 294/294 OK, zero crashes.

Generalization eval complete (T180–T184): 86–98% completion across novel paths,
random geometries, and 120% envelope stress. Controller has significant headroom.

Remaining 015 work:
- Phase 7: Xiao-GP sensor sync (blocker for flight test) ← NEXT
- ~~Phase 6: Aircraft parameter variation (sim-to-real)~~ → **034 US4 DONE** (2026-05-31): per-scenario CG / drag / trim / thrust / pitch-eff / roll-eff via the ScenarioMetadata craft-class draw + ramped applyVariationScale; see `specs/034-energy-objective-cleanup/`
- Phase 8: Polish (data.stc, arena layout, legacy tearout, memory leak check) → **partially 034**: minisim retired (US1), smoothness retired (US2), and the US3 fold-ins landed — config X-macro auto-print, right-sized seed cascade, per-(path,wind) variation-table resolution, S3 run-id mode prefix, lighter eval return path. FR-013 (crash-hull PRNG) and FR-014 (mod_inputdev link) were dropped from 034 as **already-satisfied in-tree** (D2 — verified, no work needed). data.stc retirement queued as 034 T052–T055 / 035 prereqs.

---

## Future Features (separate from 015)

### [FUTURE FEATURE — depends on how M2 goes] Two-sim co-evaluation — live M1 target + evolving M2 chase (shared air)

- **Idea (operator 2026-06-16)**: instead of M2 chasing a *recorded* M1 trajectory (forced playback
  under the source's fixed, different wind), run **two live sims per scenario** — a **target** flying
  the trained **M1 NN** (a robust generalist) and the **M2 chase** flying the evolving network — both
  in the **same air mass**. The target adapts to the scenario's wind live, so target + chase share one
  wind by construction; the playback-vs-wind-mismatch question dissolves, and the recorded-trajectory
  dependency goes away.
- **Evidence motivating it (2026-06-16 wind-mismatch study, `src/analytics/wind_study.py`)**: M1-source
  vs M2-chase steady wind-DIRECTION offsets diverge ~38° mean (35% of scenarios >45°), yet that
  mismatch is **uncorrelated** with per-scenario score (corr +0.03), tracking (−0.07), or completion
  (the 20 incomplete avg 36° ≈ overall 35°). So reproducing M1's wind (the "M2 sim playback parity"
  item below) looks **low-value** — co-sim makes wind shared regardless. **Caveat**: the study only
  measured the *steady direction* offset; gusts/thermals are unrecorded (`wind_velocity`=0 — see the
  recording-gap item in Infrastructure) — confirm before fully discounting playback parity.
- **CRRCSim hook**: CRRCSim has a robot-craft notion (mod_robots / `RobotProgrammable` — see the
  "[030 v1] Live two-aircraft display" item + [reference_crrcsim_mod_robots](../../.claude/projects/-home-gmcnutt-autoc/memory/reference_crrcsim_mod_robots.md)).
  Here the target would be a second **FDM-driven** craft running the M1 NN, not just a programmatic
  pose stream.
- **Cost/risk**: two FDMs + two NN forward passes per scenario tick → ~2× eval cost; determinism must
  hold for both crafts; the M1 NN is fixed (constant per scenario, not evolving). Big lift, long-term.
- **Trigger**: depending on how the current playback-M2 approach goes — if it plateaus too low, or the
  gust component turns out to matter once `wind_velocity` is recorded. **Supersedes** the "M2 sim
  playback parity" bullet if it lands.

### [FUTURE FEATURE — split from 035, 2026-06-04] Hull-crash-cost as a lexicase fitness dimension (M1/M2)

> **→ 038 US1 candidate (2026-06-16)**: pulled into [specs/038-accurate-m2/spec.md](038-accurate-m2/spec.md)
> as the headline. **Reframed there** per operator 2026-06-16: OOB keeps score-stop; hull gets a
> **member-level** penalty — start with **×0.5 of the member's total fitness per strike** (death-penalty
> as escalation), NOT a per-scenario lexicase axis and NOT scalar compositing. No tick-weighting (the
> score-stop already encodes early-vs-late; the gap is the *late* banked crash). Clarify/dig deeper at
> 038 plan phase.

- **Origin**: split out of 035 FR-008b. Energy is 035's job; hull-crash-cost earns its own feature because its penalty design is the hard part.
- **Problem**: in tracker (M2) bakes, hull-strikes grow *monotonically with tracking skill* (030: ~1→11/gen; 032: ~3× faster) — the chase learns to fly *into* the target as it sharpens. This **gates real-flight deployment**. It is a *fitness dimension* (NOT 036/island-selection work). Applies to **M1 and M2 and beyond** — energy + crash incentives are both wanted across modes.
- **Design constraints (operator, 2026-06-04) — the hard part this feature MUST solve**:
  1. **Not a score-stop.** The penalty must NOT merely zero/halt the scenario score on crash.
  2. **Not a flat scalar.** An early crash is worse than a late crash — *any* crash is bad, but timing must register (crash at tick 5 vs tick 500 must be distinguishable). A scalar discount also re-creates the 033 Pareto-corner collapse trap (`project_scalar_multiobjective_collapse`).
  3. **Credit assignment is the core difficulty.** A single individual that crashes in only ~1 of ~300 scenarios is hard to penalize: across the scenario set its one crash barely differentiates it from clean-flying siblings under lexicase (one crash-case among 300 rarely becomes the deciding test case), so a naive per-scenario `crash_cost` gets drowned out. The feature must make a rare-but-fatal crash *selection-decisive* without collapsing to a scalar.
- **Candidate metrics to evaluate (none chosen)**: dedicated `crash_cost` field on `ScenarioScore` with time-to-crash weighting; a per-individual crash-rate aggregate axis (fraction of scenarios with a strike) so a 1/300 crash still registers population-wide; a lexicase crash-priority pass / dominance rule that elevates any crash above tracking ties.
- **Source**: 035 spec FR-008b + Clarifications 2026-06-04; `#GenCrash hullStrike=N` telemetry from 035's M2 baseline run quantifies the current escalation rate and seeds this spec.
- **Sequencing (operator, 2026-06-08): after 037.** 037 is M1-smoothness / loop-rate focused (the faster-loop, smoother-M1 path); hull-crash-cost is the **M2-safety** fitness dimension and naturally follows once 037's faster-loop + local-IMU stack enables the M2 real-flight path it gates. Queue: 035 → 037 → hull-crash (036 islands stays back-pocket; un-backlog only if an M2 bake proves lottery-prone).
- **Fresh evidence (2026-06-08)**: 035 M2 bake t7 (`autoc-…2026-06-08T15:44:25.312Z`) is logging the escalation live — `hullStrike=6/294` by gen 109 and climbing with tracking skill; its final hull-strike curve will be the up-to-date baseline for this feature's penalty design.

### [STUDY — M2 fitness gradient, 2026-06-19] Negative reward when the chase gets *ahead* of the target

> **→ 038 US5 (2026-06-19)**: pulled into [specs/038-accurate-m2/spec.md](038-accurate-m2/spec.md) as
> US5 + FR-009 (signed-ahead reward, ini-switched). Kept here as the originating study notes.

- **What**: study whether the tracking fitness should go genuinely **negative** when the chase
  overshoots *past* the trail point and gets **ahead of** the target — not merely score lower. Today
  the cone scoring is asymmetric (`FitDistScaleAhead=2.0` vs `FitDistScaleBehind=7.0`): being ahead
  decays the (positive) reward faster than being behind, but it never crosses zero into a *penalty*.
  Operator intuition (2026-06-19): "if you get ahead of chase the gradient actually goes negative" —
  i.e. a region of the encounter where the *right* thing is for the controller to feel an actively
  repelling gradient (you've blown past the rabbit / it's about to overrun you), not just a smaller
  carrot.
- **Why it matters now**: connects to the **t12 displacement finding** (038 T001) — the hull penalty
  pushed the chase to hold a large standoff and bail OOB rather than risk getting close/ahead. A
  fitness that explicitly *repels* the ahead-of-target geometry might shape the same safety behavior
  through the reward gradient instead of (or alongside) the crash multiplier, and might reduce the
  OOB flyaway by giving the controller a gradient to *follow back* into the trail position rather than
  a cliff to flee from. Also relevant to the from-behind-overshoot blind spot (spec Edge Cases: a
  forward camera can't perceive the overrun; a reward-shaping term is the only lever there).
- **Open questions**: where exactly zero-crossing should sit (at the target? at the trail point + ε?);
  whether a negative region destabilizes lexicase (negative + positive scenario scores mixing under
  epsilon); interaction with the ahead/behind scale asymmetry (is this just `FitDistScaleAhead` going
  steep enough to cross zero, or a separate signed term?); unitless/optical-only consistency (FR-008).
- **Source**: operator review of t12 (037 hull-penalty run), 2026-06-19. A reward-shaping sibling to
  the crash-penalty work; evaluate as an alternative/complement to the t13 dual-penalty exchange-rate.

### [DEFERRED — 031-fed] CEP realism — evolve the sim beacon-CEP model

- **What**: the sim CEP (beacon localization uncertainty fed to the tracker NN) is a linear off-axis
  geometric placeholder (`src/eval/camera_projection.cc` step 5). The **real** CEP is a classic
  position-uncertainty (circular error probable) the camera DSP estimates, magnitude driven by
  Gold-code decode/reacquisition confidence (partial decode ⇒ high CEP) + intermittency/occlusion +
  apparent crossing-rate over the multi-frame code-acquisition window. Per-frame blur is low (global
  shutter @~480 fps) but the ~150 ms code period is the smear window — NOT the frame rate.
- **When**: revisit CEP modeling when 031's optical chain produces real footage — BEFORE any
  tracker-NN retraining against real camera output. CEP is both an NN input AND the visibility gate.
- **Detail**: sensor inventory + FR-011 (position- vs signal-quality) in
  [specs/038-accurate-m2/spec.md](038-accurate-m2/spec.md).
- **Note**: migrated here from machine-local `~/.claude` memory (doesn't travel cross-machine) per
  Constitution X + the portable-agent-memory item.

### [031-fed] CEP — physical model (two-component) for a cleaner tracker-mode first pass

Concrete physical CEP model derived from the **031 single-PD acquisition study**
([`acquisition-sim/`](031-beacon-camera/acquisition-sim/acquisition-results.md) +
[`acquisition-research-plan.md`](031-beacon-camera/acquisition-research-plan.md)).
Replaces the linear off-axis placeholder with a CEP grounded in the code physics — usable
**before real footage exists**. Intended pickup: **038** (or a tracker-mode follow-on) to give
M2 a cleaner first-pass CEP. Builds on the item above.

**CEP = combine(temporal decode-confidence, spatial apparent-motion):**

1. **Temporal / decode-confidence** — measurable on the single-PD bench *now*:
   - Driven by the Gold-code correlation **margin** `M = (peak − max_sidelobe)`, normalized by
     integrated chips / noise floor.
   - **Lock ladder**: `none → tentative (M > low) → confirmed (M > high, sustained ≥2 code periods)` —
     the continuous, unsync'd, no-gap stream enables multi-period confirmation.
   - **Inflated by**: dropout/erasure rate, partial-code fraction (early in a period), reacquisition.
   - **Maps to CEP**: strong margin → small CEP; near-threshold → large/unstable CEP; lost → the
     existing sentinel CEP (visibility gate).

2. **Spatial / apparent-motion** — camera phase only (needs the 2D array):
   - Blob displacement across pixels during the **~75 ms decode window** (200 Hz chip / 480 fps —
     *updated from the 150 ms in the item above, which assumed the old 100 Hz / 240 fps*) → a spatial σ.
     Worse at high body rate / close range / wide FOV (exactly where beacons also merge toward one pixel).

**Quantitative shape to seed the CEP curve** (from the 031 sim):
- CEP collapses with SNR margin: ≤0 dB/chip → lock <50 % over one period (large CEP); +6 dB/chip →
  ~99 % in ~50 ms (small CEP).
- **Erasure-aware**: a *wrong* chip costs ~2× a *missing* one → weight erasures below flips when
  inflating CEP (mark fades/saturation as erasures, not guesses).
- **Builds over time**: CEP starts high (tentative) and decreases as the code integrates / confirms
  across periods — full code 75 ms = 1.5 ticks @ 20 Hz, early lock ~55 ms.
- **Two-beacon CDMA**: an equal-amplitude second beacon sharing the detector/pixel costs ~1 SNR tier →
  higher CEP when beacons merge.

**First-pass implementation (038 / follow-on):**
- Replace the linear placeholder (`src/eval/camera_projection.cc` step 5) with a **decode-confidence
  CEP** — a monotonic map from a synthetic per-beacon "correlation-margin" proxy (derivable in sim from
  range / aspect / occlusion) to CEP, shaped to the 031 sim curves. Cleaner than linear, grounded in the
  code physics, no footage required.
- Add the **apparent-motion spatial σ** when the camera lands (calibrated from real footage per the
  item above). `CEP_total = combine(temporal, σ_motion)`.
- **Calibration source**: the 031 single-PD field bench (Exp A/B) measures real margin / dropout /
  time-to-confirm vs range / aspect / sun → the temporal-CEP calibration; apparent-motion σ comes later
  with the camera. `(x, y, CEP)` NN interface unchanged throughout.

### [DEFERRED] Selection Strategy Alternatives
- NSGA-II Pareto: non-dominated sort on (tracking RMSE, energy, worst-case spread)
- Rank-based fitness shaping: CMA-ES style rank-derived weights
- sep-CMA-ES optimizer: pop 5000→50, per-weight step size adaptation
- Only pursue if/when epsilon-lexicase plateaus

### [DEFERRED] Path-Relative Smoothness
- Normalize Δu by path curvature: penalize excess control, not turns
- On hold — slew limiting already killed bang-bang, lexicase hasn't plateaued

### [ABANDONED] INAV pt3 RC Smoothing Filter in CRRCSim (023 Phase 9a experiment)
- **Attempted 2026-04-13**: replicated INAV's `rc_smoothing.c` pt3 filter (3rd-order
  cascade Butterworth LPF) in CRRCSim `inputdev_autoc.cpp`. Filter ran at 333Hz
  FDM rate, smoothing 10Hz NN command steps before FDM surface application.
- **test5 (10kHz passthrough)**: confirmed filter code path is deterministic and
  doesn't degrade convergence when effectively disabled. Matched test4 baseline.
- **test6 (40Hz cutoff)**: training stunted — best stuck at -2225 through 55 gens
  vs test4's -4410 at the same point. Avg fitness ~40% lower, pctInStreak 3% vs 12%.
  The filter changes dynamics enough that the GA can't find productive policies.
- **20Hz also tried**: even worse stunting (not logged as formal test).
- **Root cause**: the filter mechanically prevents the NN from making the quick
  corrections it needs to avoid crashes and maintain streaks. The NN must learn
  that smooth commands are better through its own fitness signal, not be
  mechanically constrained.
- **Conclusion**: pt3 filter approach abandoned for training. If INAV's
  `rc_filter_lpf_hz` is enabled for real flight, the sim-to-real gap from
  not modeling it is acceptable — the NN learns direct control and the
  physical filter just smooths the edges. A fitness-based smoothness
  incentive (lexicase or per-step penalty) is the better path.
- **Code fully backed out** — no pt3 code remains in CRRCSim or AircraftState.

### [DEFERRED] Total Energy Management + Altitude-Aware Distance
- Current distance metric is flat Euclidean — treats "5m above" same as "5m below"
- In reality above is always safer (altitude = energy reserve), below-and-inside is worst
- Observed in T184: NN flies consistently low and outside at slow rabbit speeds ("race horse"
  effect — trained at 16±4 m/s, throttle oscillates at 12 m/s)
- Proposals:
  - Total energy (altitude + airspeed) as NN input or lexicase objective
  - Altitude-aware distance: asymmetric penalty (below penalized more than above)
  - Wider rabbit speed range in training (include 8–12 m/s slow regime)
- Also enables future tactics layer: arena boundary awareness, altitude floor guard
- Post-flight-test refinement — current flat Euclidean tracking is adequate for first flight

### [DEFERRED] Simulator Sampling Time Variation
- Training uses exact 100ms steps; real hardware has jitter (~100ms ± 10ms)
- Add configurable random dither to sim tick interval during training
- Makes NN robust to real-world MSP bus contention and sensor read latency
- Sim-to-real hardening item — after initial flight test data validates baseline

### [NEXT] GPU-Native Evaluation — required for 017
- Accelerate fitness evaluation on GPU (5000 sims/sec vs ~200)
- BIG-3 training was ~352M sim evaluations (pop=3000 × 294 scenarios × 400 gens)
- 017 (vision NN) at ~3K weights needs at minimum the same scale, likely 2-5×
- Beacon projection adds ~46B projection calls at 400 gens — CPU-only is ~77 min/gen
- Current crrcsim is single-threaded C++ with OpenGL dependency — not GPU-parallelizable
- Options: (a) GPU physics sim (CUDA/Vulkan compute), (b) lightweight FDM on GPU with
  beacon projection fused, (c) hybrid: crrcsim for physics, GPU batch for projection
- DGX Spark (GB10) may be sufficient for Option (c); Options (a/b) may need larger GPU
- **Blocking dependency for 017-phase3 at training scale**
- See: [017 spec](017-visual-target-tracking/spec.md)

### [DONE] Renderer: Path reveal timing with variable rabbit speed
- Fixed: renderer now uses rabbit odometer from AircraftState to reveal path
  segments by distance traveled, not time fraction. Stops at crash point.
- Was T516 from 020, closed 2026-03-31.

---

## Infrastructure

### [037 close-out, 2026-06-21] Housekeeping carried forward from 037
- **svTau cleanup** (P-O8): `svTau` kept only to preserve draw order — doesn't help; remove the dead path.
- **Time-denominate the rate-dependent reports** (P-O11): raw tick-denominated streak metrics read 2× at
  20 Hz; partly addressed by `--tick-sec` in the analytics, but the streak/avgMaxStreak fields should be
  surfaced in seconds (or pctInStreak) consistently. Reporting hygiene.
- **Type-domain grep audit** (T028/T046, Principle VI): grep `src/eval/ src/nn/` for float/double drift on
  the 037-touched paths; confirm `gp_scalar`/`gp_fitness` convention. Cleanup, non-blocking.

### `wind_velocity` not recorded in the dmp (honest-recording gap) · ⚠️ PARTLY RESOLVED (status 2026-09-13)

> ⭐ **Status 2026-09-13**: 038 P0-D-3 now sets it from `eom01->getLastLocalAirmass()`
> (`inputdev_autoc.cpp:~955`), and the dmp's `wN,wE,wD` columns carry real values — the 09-13 ADDENDUM A2
> used them. ⚠️ **But that is steady wind + thermals only.** Turbulence lives in a separate `gustBody`
> channel (`getLastGustBody()`, recorded in `PhysicsTraceEntry`) that the pathgen CSV does not expose, so
> the realized **gusty** wind is still not auditable per tick. The remaining gap is gusts, not the steady wind.

- **Found 2026-06-16** (wind-study): `AircraftState::wind_velocity` is serialized but **never set** in
  the crrcsim→AircraftState record path — it is **zero in every dmp** (M1 + M2). The actual wind lives
  only inside crrcsim (`crrc_builtin_scenery.cpp` `flWindVel`/`effectiveWindDir` + gusts/thermals).
- **Impact**: you can't audit the wind a craft actually flew through from the dmp. This blocked the
  full (gusty) M1↔M2 wind-mismatch comparison — `src/analytics/wind_study.py` could only use the
  steady `windDirectionOffset` from `ScenarioMetadata`, not the realized gusty wind. Violates
  honest-recording ([feedback_honest_dmp_recording](../../.claude/projects/-home-gmcnutt-autoc/memory/feedback_honest_dmp_recording.md))
  for an environment input the controller implicitly experiences.
- **Fix**: copy crrcsim's per-tick wind into `AircraftState::setWindVelocity()` at record time (getter
  + setter already exist; `dmp_dump.cc` already emits `wN,wE,wD` columns — currently zeros). Then
  re-run `wind_study.py` against the *actual* experienced wind to settle the wind-vs-tracking question
  (and the co-sim-vs-playback-parity decision).
- **Trigger**: before any wind-parity / two-sim co-eval decision that needs the true wind, or next time
  the record path is touched.
- **→ 038 pre-work (2026-06-16)**: a recording change → fold into the 038 clean-slate dmp break, with
  simTimeMsec stamping + self-describing dmp. Then re-run `wind_study.py` against the real gusty wind.

### [BACKLOG 038] Standardize training reporting — one `scripts/` wrapper (logfile in → all PNGs out)

> **→ 038 Phase-0 (P0-C) — IN PROGRESS (2026-06-16)**: building `scripts/generate_pngs.sh m1|m2
> <logfile>` + a maintained analytics home `src/analytics/` (dmp-fed plotters + `requirements.txt`)
> this session. See [specs/038-accurate-m2/spec.md](038-accurate-m2/spec.md) Phase 0.

### Per-gen analytics store (SQLite) — retire the CSV run-summary cache (out of 038 P0-C)

- **Surfaced 2026-06-16** building `generate_pngs.sh`: the incremental run-summary cache is a CSV file
  per run-id, appended via `--since-gen`, deduped by gen with `sort -u`, keyed on (run-id + dmp-dump
  build signature) to avoid splicing rows from different runs/builds. That's a relational table
  reimplemented in bash — "we're close to a SQLite use case" (operator).
- **Want**: a single SQLite DB of per-gen analytics. Schema sketch: `gen_summary(run_id, gen,
  best_fitness, mean_energy, mean_stability, mean_streak, crashes, aggr_*, dctrl_*, mag_*,
  path*_rollrate, path*_pitchrate, scenarios, mode, dmp_dump_sig, PRIMARY KEY(run_id, gen))`. Ingest =
  `INSERT OR REPLACE` per gen (dmp-dump writes rows, or the script pipes them in); plotting + cross-run
  comparison become `SELECT`s (the `--compare` overlay is then a `WHERE run_id IN (...)` instead of
  re-scanning old `.log`s). `dmp_dump_sig` column makes a build-math change a row-level concern, not a
  whole-file-invalidate.
- **Why it's clean**: append-once-immutable per (run_id, gen) matches the dmp model; kills the
  dedup-sort + file-key gymnastics; one queryable store for all runs; trivially supports
  compare-N-runs and "latest run" selection.
- **Relation**: extends [BACKLOG 038] reporting above + `project_dmp_driven_analytics_backlog`
  (move analytics off logfile-parsing onto the dmp; /tmp dmp cache). Likely lands as a 038 follow-on
  or its own small infra spec once the shell pipeline proves the report set.
- **Trigger**: when the CSV-cache bookkeeping or cross-run comparison gets painful enough — or when the
  dmp `/tmp` cache item is picked up (do them together).

- **Surfaced**: 037 (2026-06-15/16), during 037-t11-m2 reporting. Generating the standard per-run
  PNGs ([docs/REPORTS.md](../docs/REPORTS.md)) is a hand-run sequence of `python3` calls scattered
  across `specs/034-…`, `specs/035-…`, `specs/037-…`, with the S3 run-id, gen number, mode, and
  config (`autoc.ini` vs `autoc-tracker.ini`) threaded by hand each time. M1 = 4 reports; M2 = 6
  (adds `gen_diag` + `intercept_analysis`). Now that reporting is routine, this wants to be one
  command.
- **Want**: a single shell script in **`scripts/`** (cross-version utility per the scripts-dir scope
  rule) whose main param is just the **logfile name** (e.g. `logs/autoc-037-t11-m2.log`). It derives
  everything else from the log — run-id + `S3Bucket` + `Mode` are printed near the log head, latest
  gen from the last `#NNGen` — and calls the plotters to emit the full PNG set. "viola."
- **Stabilize the plotters**: move the dmp-fed (035+) plot pythons out of the frozen feature dirs into
  a **maintained analytics package** (e.g. `src/analytics/` or `analytics/`) so contract changes can
  edit them in place. This is a deliberate carve-out from the historical-scripts-immutable rule: the
  *pre-035 data.dat* scripts stay frozen; the dmp-fed set becomes the maintained, standardized one.
  Add a **`pyproject.toml` / `requirements.txt`** (numpy, matplotlib) so the reporting env is
  reproducible. Config via CLI flags, not env vars; config-file flag stays `-i`.
- **Already-landed groundwork (2026-06-15, this session)**: `tools/dmp_dump.cc` now emits a per-tick
  `stpPt` column for the **tracker** CSV (recomputed from the recorded target velocity + trail-rabbit,
  exactly as `fitness_decomposition.cc` — derived not recorded, same as pathgen; no dmp/format
  change, no run restart). `specs/037-20hz-control-loop/dynamics_progress.py` was made schema-generic
  (derives chaser→target distance; the regime panel degrades to intercept/patrol when `stpPt` is
  absent), so it now runs on M1 and M2. These are the kind of contract edits the standardized package
  should own.
- **Related**: the dmp-driven-analytics infra item below (default-to-latest-run, gen counts on
  stderr, `/tmp` dmp cache) and the self-describing-dmp item are natural companions — a standardized
  reporting front-end is where they'd surface.
- **Trigger to act**: 038, or the next time a report has to be regenerated for a routine M1/M2 bake.

### Integer-ms `simTimeMsec` truncation — stamp by rounding / step-count (out of 037 M2 source-spacing)

> **→ 038 pre-work (2026-06-16)**: fold the stamp fix into 038 pre-work. 038 re-bakes M1/M2 anyway
> (hull-crash fitness change + camera variations + the source-side spike) — that IS the "dmp break is
> acceptable" moment this was waiting for. Bonus: `simTimeMsec` feeds the time-based NN history-lag
> selection + the `span_rate` gap denominator, so today's ±1 ms jitter adds noise to the rate inputs;
> exact 50 ms stamping cleans it. After the fix + a clean re-baked source, the M2 source-spacing check
> reverts to a strict single-gap test. **NOTE**: CRRCSim **submodule** change (pointer-bump-first),
> **determinism-affecting → retrain-from-scratch** — do it at the 038 clean-slate, NOT mid-bake (would
> perturb the live t11).

- **Surfaced**: 037 (2026-06-15), M2/t11 launch. The tracker source-spacing fail-loud rejected the
  t10 source: its recorded tick gaps are 49/50/51 ms (first gap deterministically 49) even though
  the true cadence is exactly 50 ms.
- **Root cause**: `SimStateHandler::getSimulationTimeSinceReset()` returns
  `(unsigned long)(sim_steps * Global::dt * 1000)` — the 200 Hz / 5 ms step clock **truncated** to
  integer ms ([crrcsim/src/SimStateHandler.cpp:392](../crrcsim/src/SimStateHandler.cpp#L392)).
  Combined with the `multiloop`/`dDeltaT` drift-corrector (lines 75-96), each control tick lands
  just under a 50-multiple and truncates down to `xx9`, re-syncing to exact 50-multiples every few
  ticks. So dmps store ±1 ms-jittered timestamps. (Same family as the crrcsim CLAUDE.md note:
  "sim_steps counter is wall-clock dependent because multiloop varies.")
- **Right fix**: stamp `simTimeMsec` cleanly — either **round** instead of truncate, or derive from
  the integer step-count directly (`sim_steps * 1000 / stepsPerSec`), so a 20 Hz run records exact
  50 ms gaps. Then the tracker source-spacing check could go back to a strict single-gap test.
- **DEFERRED — interim shipped 2026-06-15**: the M2 source-spacing checks
  ([crrcsim_tracker_helper.cpp](../crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.cpp) +
  [tracker_stepper.cc](../src/eval/tracker_stepper.cc)) now test the **average** gap
  `(last-first)/(N-1)` (= 50.0 exactly, immune to the per-tick truncation jitter, still catches a
  real 100 ms-vs-50 ms mismatch). This unblocks t11 without touching the recording format. The
  proper stamp fix is a dmp-format/determinism change affecting every dmp — do it when a dmp break
  is acceptable anyway (e.g. bundled with the self-describing-dmp item below).

### Self-describing dmp — record config block in every gen dmp (out of 037 P-O13)

> **→ 038 P0-B — FULL version now viable (2026-06-16)**: 038 may break the dmp contract for a clean
> re-bake (operator), so the full `EvalResults` config-block serialization can land here — not just
> the renderer-config-hygiene slice. Bundle with the other clean-slate contract changes (simTimeMsec
> stamping, wind_velocity recording) so there's one dmp break, not several.

- **Surfaced**: 037 (2026-06-14), while building the renderer playback HUD (P-O12). Score replay in
  `dmp_dump.cc` and `tools/renderer.cc` reads fitness/cadence params (cone angle, dist scales, streak
  threshold/ramp/mult, `kCadenceTickScale`) from the *current* `autoc.ini` via
  `ConfigManager::getConfig()` — wrong if the ini drifts from the run that produced the dmp.
- **Scope when picked up**: serialize the fitness/cadence config block into `EvalResults` (every
  per-gen dmp — small fixed duplication, makes any dmp standalone-replayable; operator 2026-06-14).
  Flip readers (dmp_dump, renderer, analysis) to **prefer dmp-recorded config, fall back to ini** for
  pre-change dmps. The **only** remaining ini dependence is the S3 profile/bucket (bootstrap needed to
  *fetch* the dmp).
- **DEFERRED — keep dmp binary compat for now (operator 2026-06-14)**: this is a fail-loud
  `EvalResults` schema change that breaks reading current dmps (t6–t10). The format is being held
  stable for a while so t10+ dmps stay readable across builds; revisit when a dmp format break is
  acceptable anyway (e.g. bundled with the next schema-touching feature).
- **In the spirit of** `project_dmp_driven_analytics_backlog` (move analytics off the logfile/ini
  onto the dmp). Touch: `EvalResults` serialize (autoc write), `dmp_dump.cc` + `tools/renderer.cc`
  (read dmp-config-if-present else ConfigManager).

### Portable agent memory — repo-authoritative, ~/.claude as non-authoritative recall index (out of 032)

- **Surfaced**: 032 ("memory location debate", open since phase 1); resolved in principle 2026-06-10
  during the 037 t6 bake when the operator challenged storing project findings in the
  machine-local `~/.claude/.../MEMORY.md` while the project runs on multiple machines/repos with
  speckit as the documentation system.
- **Principle (operator 2026-06-10)**: agent memory is a **summary/reference layer over the in-repo
  specs — loaded automatically, but NEVER authoritative** for instructions, decisions, or project
  facts. The repo (specs/, docs/, CLAUDE.md) is the single source of truth; memory entries should be
  one-line hooks pointing at repo paths, so recall works without content forking.
- **Scope when picked up**:
  1. Migrate the `project_*` memories (bang-bang migration, servo-era metrics, spiral strategy,
     basin lottery, …) into a versioned in-repo home (e.g. `docs/NOTES.md` / `docs/lessons/`),
     leaving only pointer lines in `~/.claude` MEMORY.md.
  2. Move agent-workflow preferences (never-push, build conventions, regression-gate ownership)
     into the committed `CLAUDE.md` / `.claude/` so agents on every machine inherit them.
  3. Keep truly machine-local facts (paths, local build quirks) as the only `~/.claude`-resident
     content.
- **Why it matters**: today's memory is invisible to the Windows-side agent, unversioned,
  unreviewable, and prone to divergence from the specs it summarizes (two copies, one drifts).

### [NEXT — gated on r1/r2/r3 outcome] M1 basin-landscape protocol + improved pathgen baseline (pop=8000 / wind=36)

- **Surfaced 2026-05-24/25**: 033 phase 1–4 stalls were initially read as a code regression in `acf732f` (033 PRNG rework + smoothness penalty). The 2026-05-24/25 bisect proved they're almost certainly **seed-luck, not code**:
  - 029-end + Seed=1777749601 → bit-identical replay of pastonly3.
  - 030-end (8bfad02) + same seed → bit-identical through gen 105.
  - 032-end (a0d9c16) + same seed → bit-identical through gen 41 (past variation step #1).
  - a62257a (first 033 commit, structurally = 032 + crrcsim pointer bump) + same seed → bit-identical through gen 50.
  - a62257a + a *fresh* time-based seed (1779683898) → **stalled at −10k flat for 300+ gens**. Same code, different basin draw, completely different trajectory.
- **Historical pattern**: basin lottery has been there since 028. pastonly1 (cut at gen 218) plateaued near −18k, pastonly2 climbed to −52k, pastonly3 to −56k, more-rnn1 to a mediocre −30k slow-climb. The 033 phases 1–4 were N=4 unlucky fresh-seed draws read as a regression because the comparison point (pastonly3) was rare-good.
- **Experiment RESULT (2026-05-27): 2 of 3 climbers on pop=8000 / wind=36.** Three fresh-seed runs on 032 branch tip (a0d9c16), `PopulationSize = 8000` (was 5000), `WindScenarios = 36` (was 49), `Seed = -1`. Reference telemetry committed alongside this entry as `specs/032-tracker-nn-enhancements/pop8000-wind36-r{1,2,3}-data.stc` + the `_evolution_progress` / `_per_axis_*` PNGs.
  - **r1** (seed 1779727733): strong climber. Fast inflection ~gen 100, peak Best −39,495 at gen 307 (per-scenario −182.8 ≈ pastonly3-gen-500 quality). Stopped gen 333 to free the machine for r2.
  - **r2** (seed 1779802002): slow-then-strong climber. Looked like a slow-climb basin through gen 200 (70 gens behind r1), then inflected hard at gen 280 and converged onto the pastonly3 curve — Best −34,167 at gen 422 (per-scenario −158 ≈ pastonly3-gen-400). Stopped gen 422 for r3.
  - **r3** (seed 1779886360): **STUCK — throttle-peg dead-neuron basin.** Best flat at −10.6k from gen 200–276, avgMaxStreak frozen at ~4.8, bestSigma frozen at 0.141 (no annealing), and the smoking gun: throttle amplitude = exactly 1.000 (σ=0.000) across all 216 scenarios with throttle dCtrl = 0.000. Same attractor as 033 phase-3 (see phase3-stall-report) and the 2026-05-24 freshseed-on-a62257a stall. Stopped gen 276 — conclusive.
- **Interpretation**: pop=8000 / wind=36 **improves the climb rate (2/3 = 67% vs the recent 1/4 = 25%) but does NOT eliminate the basin lottery.** The throttle-peg stuck basin still catches roughly 1 in 3 fresh seeds. The M1 landscape has (at least) two attractors: the climbing family (pastonly2/3, r1, r2 — throttle modulates) and the throttle-pegged dead-neuron family (033 phases, a62257a-freshseed, r3 — throttle locks at +1.0 with zero variance). The config shifts the odds but the multi-basin structure is intrinsic, not config-induced.
- **Critical distinction (climber vs stuck, early-detection)**: r1 and r2 BOTH went through early throttle *saturation* (mean ~0.85, σ>0, modulating) and escaped it; r3 went to throttle *lock* (exactly 1.000, σ=0.000). The dead-neuron σ=0.000 signature — not the saturation level — is the reliable stuck-basin tell. Also: avgMaxStreak frozen + bestSigma not annealing past ~0.14 by gen 200 confirms it. (The gen-150 inflection heuristic from this entry's earlier draft is unreliable — r2 didn't inflect until gen 280 yet finished strong. Use the throttle-σ + sigma-anneal signals instead.)
- **Baseline decision**: by the ≥2-of-3 gate, pop=8000 / wind=36 qualifies as the improved default — committed to `autoc.ini` here. But document the caveat that it's a 67% climber config, not a fix; the stuck basin is still reachable.
- **Scope when this entry unparks**:
  1. **Adopt-or-reject the pop=8000 / wind=36 baseline** per r1/r2/r3 outcome. If ≥ 2 reach ≥ −40k by gen 800, the autoc.ini defaults flip (with `# was: pop=5000 wind=49` comment retained for history). If ≤ 1, the experiment is recorded as a negative result and the existing defaults stay.
  2. **Write a 2-page basin-landscape reference doc** classifying all historical training runs available in the repo (more-rnn1/2/3, pastonly1/2/3, 033 phase 1–4, 034 r1/r2/r3 once complete) into {climbing ≥ −40k, slow-climb −25k to −40k, stuck ≤ −15k, borderline} with one-line rationale each. Threshold values derived from the 029 reference set.
  3. **Codify the seed-vs-code disambiguation rule**: "Stall is *seed luck* until proven *code regression* by N ≥ 3 fresh seeds on the same code state." Future operators (including the operator after weeks away) read this first when an M1 stall happens, so they don't repeat the 033 4-bake bisect.
  4. The gen-150 inflection point is the *early-detection* signal — runs that have crossed −15k by gen 150 climb; runs flat near −10k at gen 150 stay flat. Useful for killing stuck runs early, not for final classification (rare late inflections exist).
- **Why a backlog entry and not a feature**: this is investigative + lightweight config-baseline work. No new training architecture, no schema change, no new code surface. The deliverable is (a) edit `autoc.ini` defaults, (b) write a reference doc, (c) update operator habits — all once the r1/r2/r3 evidence is in.
- **Related**:
  - [project_lexicase_mad_epsilon](../.claude/projects/-home-gmcnutt-autoc/memory/project_lexicase_mad_epsilon.md) — recommended follow-on when craft/camera variations land (5–6 dim regime). Constant absolute epsilon = 0.5 doesn't scale with per-scenario magnitude; MAD-relative is the natural fix. Not part of this entry.
  - The variation-budget table (3 dim → 36–49 scenarios marginal; 5–6 dim → 200–350 for pairwise) sits implicitly in this entry — when craft/camera dims land, `WindScenarios` will need to grow back up regardless of the pop=8000 outcome.
  - `[project_no_future_curve_shape]`, `[project_scalar_multiobjective_collapse]` — supporting memory entries.
- **Trigger to unpark**: DONE 2026-05-27 (2 of 3 climbers — see RESULT above). Remaining open work: write the basin-landscape reference doc + decide whether to actively attack the stuck basin (see the demetic-processing entry below).
- **Files**: `autoc.ini` (PopulationSize, WindScenarios), new `docs/basin-landscape-reference.md` (or wherever the operator routing prefers — possibly `specs/029-no-future-arch/` since the reference runs anchor there).
- **Critical normalization caveat (surfaced 2026-05-25)**: `Best` / `Avg` / `Worst` in `data.stc` and the gen log line are **sums over the scenarios in that run's config** (paths × winds). Comparing absolute Best across runs with different `WindScenarios` or `SimNumPathsPerGeneration` is apples-to-oranges. r1 (pop=8000 / wind=36 / 216 scenarios) at gen 181 has Best −23,174 vs pastonly3 (5000 / 49 / 294 scenarios) at gen 181 ≈ −25,800; the raw numbers suggest r1 is behind, but per-scenario (−107.3/scen vs −87.8/scen) r1 is ~22% MORE negative — i.e., a stronger controller. avgMaxStreak / pctInStreak are already per-scenario and directly comparable (r1 was 2× pastonly3's at gen 100, still ahead at gen 181). For the reference doc + thresholds, normalize either by (a) using per-scenario averages as the universal currency, OR (b) rescaling the historical thresholds to the run's scenario count (e.g., −40k climbing at 294 scenarios → ~−29k at 216). The threshold values quoted above (≥ −40k climbing, ≤ −15k stuck) are 294-scenario-anchored; the doc must spell this out and provide a rescaling formula or per-scenario equivalents.
- **Framing — this is "factory" investment, not control improvement (2026-05-27)**: the entire diversion from 029 through this basin work was *not* about making a better controller. M2 already has its own (different) NN topology and performed well on its own. The goal of all this is a **repeatable training environment** so M2 training can be clean and honest — being able to reproduce a source scenario's exact environment (wind/entry/rabbit at the exact tick) is what makes M2 fidelity analyzable. Mental model: this is the **factory ($$$) model** — the assembly line that produces controllers — which we keep refining as we improve control. The controller quality is the product; the determinism + basin reliability + reproducible-environment work is the tooling that lets the factory run without expensive re-rolls. Frame future "is this worth it?" decisions on this axis: does it make the factory cheaper/more reliable per controller produced, or does it improve the controller itself? Different budgets, different justifications.
- **Forward loop — craft + camera variations into M1 (2026-05-27)** *(camera-variations → 038 US2
  candidate, 2026-06-16: pulled into 038; the source-side-vs-M2-side question is US2's opening spike)*:
  somewhere in this sequence we go back and add **craft variations** and **camera variations (at least for seed)** into M1, to prepare the final generalization of the craft. The intent: M1 source trajectories should eventually span craft-parameter and camera-config diversity so that when M2 trains against them (in their own reproduced environments), the resulting controller generalizes across the real hardware envelope, not just one nominal airframe/camera. This is the "rinse/repeat" outer loop: improve the factory (determinism, basins, variation coverage) → produce a controller → learn → widen variation → repeat. The variation-budget table elsewhere in this entry (3 dim → 36–49 scenarios; 5–6 dim → 200–350 for pairwise) is the sizing guide for when craft+camera land and the dim count climbs to 5–6.
  - **Craft variations DONE 2026-05-31 (034 US4)**: 6 axes (CG / drag / trim / thrust scale / pitch-eff / roll-eff) plumbed through the `ScenarioMetadata.craft*` + `craftSeed` cascade, ramped via shared `applyVariationScale`, with eval-mode replay via `gEvalVariationScaleOverride`. Sensible σ defaults in autoc.ini + macro-disable knob `EnableCraftVariations`. Confirmation experiment ini (`autoc-craft-only.ini`) + per-scenario control × craft bias regression analysis = Phase 7 of 034. Camera variations are still pending (not in 034 scope — the cameraSeed insertion point is documented in `ScenarioMetadata` for a future feature).
- **Broader context**: this investigation was a sidetrack from the M2-reproducibility line of work. The next moves on the main path:
  1. **033 PRNG single-SHA bug hunt** *(→ 038 P0-A candidate, 2026-06-16: pulled into 038 Phase-0 as
     the PRNG-validation prerequisite)*: even with basin-lottery diagnosed, the `acf732f` (033 PRNG architecture rework) is still worth inspecting for a bug — particularly because phases 1–4 all stalled on what may have been *coincidentally* unlucky seeds but the PRNG cascade rework structurally changed the seed → scenario mapping. If there's a bug routing fresh seeds into a worse part of the basin landscape, finding it would matter for the M2 work.
  2. **M2 sim playback parity with M1 — source replayed *in its own original environment*** (clarified 2026-05-27): the load-bearing experiment after the basin work.
     > **UPDATE 2026-06-16 (wind-study, may downgrade this item)**: a per-scenario M1-vs-M2
     > wind-direction comparison (`src/analytics/wind_study.py`) found the steady wind-direction
     > offsets diverge a lot (~38° mean, 35% > 45°) but are **uncorrelated** with M2 per-scenario score
     > (+0.03) or tracking (−0.07) — so steady-wind parity looks low-value. The **two-sim co-evaluation**
     > feature (Future Features) is the more compelling alternative. Caveat: only the steady direction
     > offset was measurable; the gusty `wind_velocity` is unrecorded (Infrastructure gap) — record it
     > and re-test before finally ranking this item. The key design point: an M1 source trajectory was produced under a specific joint-PRNG scenario = (path_index, wind_seed, entry_pose, rabbit-speed profile). The source path is *shaped by* that wind — it crabbed, drifted, and adjusted throttle for those exact gusts at those exact ticks. For realistic M2 (tracker) training, the chase aircraft must fly through the **same air mass at the same time** — i.e., the M2 sim replays the source's *original variation scenario* so the chase feels the identical wind/conditions while pursuing. Otherwise there's a physics mismatch: the source moved as if wind-blown, but the chase tracks it in different (or calm) air, which is not what happens when a real chase pursues a real target through one shared air mass.
     - **Why this depends on the PRNG work**: faithfully reproducing "the source scenario's environment" requires the scenario to be deterministically regenerable from its seeds. That is exactly what the 033 PRNG rework must get right. Validating 033's PRNG ("mostly working" via the pop8k/wind36 run on 033 code) is therefore the *prerequisite* for honest M2 training — if you can't reproduce a source scenario's wind/entry/rabbit faithfully, you can't put the chase in the same world the source flew through.
     - **The validation question**: if M2 results track M1's training-time signal closely (chase in source's own environment), the M2 architecture + perception pipeline are validated; if they diverge, perception or some other M2-side delta is leaking. The basin-landscape work is housekeeping that lets us cleanly attribute any M2 divergence to *code* rather than *seed luck*.
     - **Sequencing**: this M2-parity run happens **before** smoothness is re-added (smoothness is a separate later objective; don't conflate it with the M2-fidelity question).
     - **Run-budget implication (clarified 2026-05-27)**: the basin lottery is intrinsic to the current NN topology + evolution settings (~1:3 to 1:4 fail rate even at pop=8000/wind=36 — see Interpretation bullet above). It is NOT an M1-only property, so the M2-parity training run is subject to the same odds. Plan for **2–3 M2 attempts** (r1/r2/r3-style) to land a non-stuck climber worth analyzing, rather than assuming a single M2 run validates or refutes the architecture. A stuck M2 run tells us nothing about M2 fidelity — only that we drew the throttle-lock basin again. Budget compute accordingly. (This also re-raises the standing question of whether to attack the topology/evolution settings to lower the intrinsic fail rate — see the demetic/island-model research entry below.)

### [RESEARCH — would demetic / island-model GA escape the stuck basin?] 

- **Surfaced 2026-05-27** from the pop=8000 / wind=36 result above: we now have direct evidence the M1 landscape has **at least two attractors** — the climbing family (throttle modulates) and the throttle-pegged dead-neuron family (throttle locks at +1.0, σ=0.000). A single panmictic population commits to ONE basin per run; whichever the early-gen dynamics fall into is where it stays (r1/r2 climbed, r3 locked). The whole pop is one bet on one basin.
- **The question**: would a **demetic (island-model) GA** — split the population into N semi-isolated subpopulations (demes), each evolving independently, with occasional migration of elites between them — let the run explore multiple basins *in parallel within a single bake* and migrate winners out of the stuck deme? Instead of 3 separate runs to find 2 climbers, one demetic run with (say) 4–8 demes would sample 4–8 basins simultaneously; as soon as one deme finds the climbing basin, migration pulls the throttle-pegged demes toward it. This directly targets the basin lottery rather than just re-rolling the dice (which is what r1/r2/r3 amounted to).
- **History / nuance**: demetic mode was tried before and is recorded at the bottom of this file as "~~Demetic Mode Elite~~ — superseded by lexicase selection." But that supersession was about *selection-pressure / diversity within a single population* — lexicase preserves behavioral diversity panmictically. The basin-escape question is **different**: lexicase keeps diverse *specialists* but they're all still descending into the same single basin's neighborhood; demes keep diverse *populations* that can occupy genuinely different basins. The two mechanisms are complementary, not redundant. Worth re-opening demetic specifically through the basin-diversity lens, not the diversity-of-specialists lens that lexicase already covers.
- **Design sketch (if pursued)**: N demes of pop/N each; intra-deme = current lexicase selection unchanged; inter-deme migration every K gens (ring or fully-connected topology, migrate top-M elites, replace worst-M in destination). Determinism contract (per [project_variation_design_principles](../.claude/projects/-home-gmcnutt-autoc/memory/project_variation_design_principles.md)) must hold: migration schedule + deme-assignment seeded from the master PRNG. Watch for the failure mode where a strong deme's elite migrates everywhere and collapses all demes into one basin too early (premature convergence — defeats the purpose); migration rate is the key knob.
- **Cheaper alternatives to weigh first**: (a) **throttle-init perturbation** — the stuck basin is specifically a throttle dead-neuron; biasing initial throttle weights away from saturation, or adding a tiny per-gen throttle-dither, might prevent the lock without architectural change; (b) **lexicase energy axis** — re-enable the commented-out `ScenarioScore::energy_score` pool (the `Σ(out_th−1)/2` term from 027 v3, still in `selection.cc` behind CADENCE7-REDUX) so a throttle-pegged individual fails the energy test cases and can't dominate selection — this may kill the throttle-peg basin directly and is a one-line uncomment vs a deme-architecture build.
- **Trigger to act**: when basin reliability becomes load-bearing — i.e., when we're spending real compute on M1 controllers we intend to fly, and a 1-in-3 stuck rate is too expensive to re-roll. Try the cheap alternatives (energy axis, throttle-init) before the demetic architecture lift. The energy-axis re-enable is the highest-leverage first experiment since it directly attacks the observed failure mode and is nearly free to test.
- **Added motivation (2026-05-27) — M2-experiment throughput**: the basin lottery now has a *second* cost beyond M1 controller production. The M2-parity experiment (see the M2 sim playback bullet above) needs a non-stuck training run to analyze, and it's subject to the same ~1:3 odds, so each M2 question costs 2–3 bakes (~30–40 hr each) just to clear the lottery. Dropping the intrinsic fail rate from ~30% toward single digits would pay for itself immediately in M2-experiment throughput — every M2 (and future M3) iteration re-pays the dice-roll tax until this is fixed. This makes the cheap energy-axis experiment more attractive to run *sooner* rather than deferring to "when we fly M1," because the factory-throughput cost is already being paid on every M2 iteration.

### [BACKLOG] Eval "playback re-eval" mode — read an old run back instead of seed-regenerating

- **Surfaced 2026-05-27** from the M2-environment-parity discussion (see the M1 basin-landscape entry's "M2 sim playback parity" bullet above). The confirmation question "is the M2 chase flying through the same *variations* the source flew through?" reduces to eval-mode semantics: eval already expects **exact replay**. But today's eval (`EvaluateMode=1`) regenerates scenarios **from the seed** — it does NOT read a prior recorded run and replay it. So we can re-derive a scenario's inputs deterministically, but we can't point eval at an old run's dmp and say "reproduce this exactly."
- **Scope clarification (what we actually want — NOT lockstep tick-replay)**: for a *generalization* goal, tick-exact replay of the chase is neither achievable nor needed — the chase trails ~10 ft so it samples the wind field at a different point than the target did. What matters is **variation parity**: source-target and chase fly through the *same generated world* (same wind_seed / entry / rabbit / future craft+camera draws), each sampling it from their own position. The heavyweight per-tick wind-witness machinery is overkill for that.
- **The bounded useful thing — a new eval sub-mode**: `EvaluateMode = playback` (or similar) that takes an **old run's dmp** (source trajectory + its `ScenarioMetadata` variation + recorded control commands from the full `AircraftState` records) and:
  - **(a) determinism witness (the "#1 source-replay" test)**: re-run the recorded control commands through the same FDM with the wind field regenerated from the dmp's variation seeds, from the recorded entry pose; assert the reproduced position/orientation/velocity matches the recorded trajectory within FP tolerance. Proves the harness reconstructs the source's environment + physics faithfully. This is the honest precondition for any M2-parity training.
  - **(b) re-eval witness**: re-run the *NN* against the exact recorded scenario environment and compare fitness to the originally-recorded fitness. This is the natural extension of the existing perf-rebuild bitwise gate ([reference_perf_build_reproducibility] — eval-vs-training exact match) from "within a build, regenerate from seed" to "across time, replay a recorded run."
- **Why it's a clean addition rather than bespoke tooling**: it's the same eval pipeline, just sourcing the scenario from a recorded dmp instead of the seed-regenerator. Reuses `source_dmp_loader` (already reads source dmps for tracker mode). The cross-version determinism question ("does today's build reproduce last month's recorded run?") and the M2-environment-parity question are the *same* mechanism.
- **Schema note (carried from the M2 discussion)**: the trimmed `SourceTickSample` ([source_trajectory.h:37](../include/autoc/eval/source_trajectory.h#L37)) drops `wind_velocity` and the control commands; the full `AircraftState` dmp ([aircraft_state.h:471](../include/autoc/eval/aircraft_state.h#L471)) keeps both. Mode (a) needs the control commands + entry pose, so playback re-eval must read the **full dmp**, not the trimmed transport library.
- **Verdict on priority**: probably **not worth building for the M2-fidelity question alone** (generalization doesn't need it). But it has independent value as a **cross-version / cross-host determinism regression harness** — which is more relevant now that spec-kit work spans multiple hosts. Trigger: when a determinism question costs real debugging time (e.g., suspected non-determinism in a bake, or validating a build on host B reproduces host A's run), OR when M2-parity validation is actually undertaken.

### [BACKLOG 038] Eval at forced variation scale — `EvalVariationScaleOverride` knob (robustness vs repeatability)

- **Surfaced 2026-06-19** (operator) from the t14 curriculum-ramped crash penalty. Today **all** eval
  runs (`EvaluateMode=1`) pin the variation scale to the value **recorded in the saved genome**
  (`gEvalVariationScaleOverride = genome.variation_scale`, [src/autoc.cc](../src/autoc.cc) ~L1043;
  `computeVariationScale()` returns it). That is deliberate — it reproduces the exact training
  conditions for the **bitwise determinism gate** (repeatability). The cost: eval can only ever test a
  controller at the scale it was *saved* at.
- **The gap**: a run that **exits early** (before the ramp reaches 1.0 — ~gen 761 for the 800-gen
  tracker config, `VariationRampStep=40`) saves an elite at **partial** scale, so its eval reproduces
  that partial scale — never full variation. There is no way today to ask *"how does this controller
  hold up at full variation?"*
- **The knob**: an ini option (e.g. `EvalVariationScaleOverride = 1.0`, default = -1 → use the recorded
  scale) that forces the eval scale, decoupling it from the genome's recorded value. Forced-scale eval
  is **NOT bitwise-reproducible vs training** (different scale → different scenarios) — it's a *robustness
  probe*, run **instead of** the repeatability gate, not alongside it. Two distinct eval purposes:
  (1) repeatability (recorded scale, today's behavior, the bitwise gate); (2) robustness at a chosen
  scale (forced, new).
- **The fairness nuance (operator 2026-06-19)**: only meaningful for a **mature** elite. Running a
  **gen-7** elite (trained at scale≈0) at full variation is unfair — wildly OOD for a controller that
  never saw variation. A **gen-450** elite (trained under substantial variation) at full is a reasonable
  robustness test. Hence a *knob* you opt into per-run, not a default — the operator judges whether the
  elite is mature enough to warrant the forced-full eval.
- **Scope**: small — gate the `gEvalVariationScaleOverride` assignment behind the config value (use the
  override if ≥0, else fall back to the recorded `genome.variation_scale`). Fits 038's reporting/eval
  cluster. **Hold code** (t14 is running; clean separate feature).

### [NEXT — post more-rnn3 completion] Genome ablation tool — generic weight/input editor + eval harness
- **Trigger**: when more-rnn3 finishes 800-gen run. Run alongside the usual subjective robustness eval tests (the existing post-run set) to add a quantitative ablation dimension.
- **Immediate use case**: answer the question "is the R in RNN actually helping, or is more-rnn3's outperformance just from +256 W_hh weights of capacity?" Take the more-rnn3 winning genome, **zero W_hh weights**, run eval pipeline, compare fitness.
  - If zeroed-W_hh fitness collapses (e.g., back to cadence7-redux's −33000): recurrence is load-bearing.
  - If zeroed-W_hh fitness ≈ original: recurrence is decorative; FF capacity at matched weight count would have done the same. (Then the 2-day matched-FF retrain becomes the next experiment.)
- **Generalization** (the actual ask — design as a reusable diagnostic): a NNGenome editor that takes a *mask spec* and an input genome `.dmp`, produces a modified genome, runs eval, reports fitness diff. Mask spec covers ablation regions like:
  - `--zero-whh` → zero all W_hh weight blocks (drop recurrence)
  - `--zero-input GYRO_P,GYRO_Q,GYRO_R` → zero specific NN input columns at each tick (drop rate gyros — does the controller still track without body-rate sensing?)
  - `--zero-input DPHI_NOW,...` → drop temporal history features
  - `--zero-layer N` → zero entire hidden layer (drop a feedforward stage)
  - Other "drop X and re-evaluate" patterns as they arise in research questions
- **Implementation sketch**:
  - New tool: `tools/nn_ablate.cc` (or extend `nnextractor`/`minisim`).
  - Accepts an input `.dmp` (or `nn_weights.dat`) + mask spec + autoc-eval.ini (or autoc.ini).
  - Loads NNGenome, applies mask (zeros specified weights/blocks OR rewrites `nn_gather_inputs` output to mask specific input fields).
  - Runs same eval pipeline as `runNNEvaluation()` — uses identical scenario set, deterministic seeds.
  - Outputs: original fitness, ablated fitness, Δ fitness, per-axis dCtrl/`<|out|>` Δ, per-scenario fitness Δ histogram.
- **Why this design** (vs one-off ablation scripts): research questions like "drop gyros," "drop recurrence," "drop temporal history" recur. A generic mask-based editor amortizes the eval-pipeline plumbing across all of them. Names like `GYRO_P` align with the [Type-Safe NN Sensor Interface](#next-type-safe-nn-sensor-interface) work — both share the "name input columns by enum" need.
- **Out of scope for v1**: weight perturbation (Gaussian noise), targeted permutation, partial zeroing (e.g., 50% of W_hh). Add only if specific research questions need them.

### [NEXT] Type-Safe NN Sensor Interface
- Currently NN inputs/outputs are opaque `float[]` arrays indexed by magic numbers
- Topology changes (29→27) caused silent serialization corruption — now crashes, but
  still fragile for future sensor additions (gravity vector, camera, etc.)
- Need: a typed sensor struct or enum-indexed map that
  - Names each input (e.g. `GYRO_P`, `QUAT_W`, `DPHI_NOW`)
  - Carries type, units, valid range metadata
  - Auto-generates topology count from struct definition
  - Serializes with field names or tags so format is self-describing
  - Compile-time error if evaluator.cc and topology.h disagree
- Also unify the scattered constants: NN_INPUT_COUNT in topology.h, autoc.h,
  evaluator.cc, tests, data.dat format comments, sim_response.py parser
- This is load-bearing for 021+ as we iterate on sensor inputs frequently
- Files that must change when NN_INPUT_COUNT changes (021 learnings):
  - `include/autoc/nn/topology.h` — count, weight count, topology string
  - `include/autoc/autoc.h` — duplicate defines (DISTANCE_TARGET etc.)
  - `src/nn/evaluator.cc` — nn_gather_inputs(), index mapping, comments
  - `src/autoc.cc` — data.dat format string, header, field indices
  - `tests/contract_evaluator_tests.cc` — topology assertions
  - `tests/nn_evaluator_tests.cc` — input layout assertions
  - `specs/019-improved-crrcsim/sim_response.py` — data.dat parser
  - `xiao/src/msplink.cpp` — xiao-side input gathering
  - `include/autoc/eval/aircraft_state.h` — nnInputs_ array size, serialization
- Consideration: prev commands (pitchCmd/rollCmd/throttleCmd feedback) as optional
  inputs — may want to toggle these on/off during experimentation. Type-safe
  interface should support optional/conditional inputs without recompiling everything

### [NEXT] Eval Fitness Computation — Bugs
- **Bug 1: Different metric** — ✅ FIXED post-022. Both training and eval now use
  `computeScenarioScores()` + `aggregateRawFitness()` (conical surface). Verified in
  fitness_decomposition.cc and autoc.cc.
- **Bug 2: Stale fitness in S3** — Eval uploads original NN weights (with training-time
  fitness baked into NN01 format) to S3 via `evalResults.gp`. Renderer deserializes
  this and shows the ORIGINAL stored fitness, not the eval result. Even with
  radically different eval scenarios, renderer always shows the training fitness.
  - Flow: `nn_weights.dat` (carries fitness from nnextractor) → `nn_deserialize` →
    `genome.fitness=508K` → raw bytes copied to `evalResults.gp` → S3 → renderer
  - The eval-computed fitness is only printed to console/stc, never stored
  - Fix: update `genome.fitness` with eval result before serializing to evalResults,
    OR store eval fitness in a separate evalResults field the renderer can read
- **Bug 3 (NEW 2026-04-07): Eval mode missing rabbit speed config** — `runNNEvaluation()`
  in `src/autoc.cc` (around L750-787) builds `EvalData` without setting `evalData.rabbitSpeedConfig`.
  Default is `{nominal=16.0, sigma=0.0}` from `RabbitSpeedConfig::defaultConfig()` —
  i.e., **constant 16 m/s rabbit**, NOT the configured 13±2 m/s from autoc-eval.ini.
  - Training path (L939-940 and L1028-1029) correctly sets `evalData.rabbitSpeedConfig = gRabbitSpeedConfig`.
  - Symptom: eval fitness on saved gen-N weights is "slightly different" from the training
    fitness reported at gen N — same NN, same scenarios, but different rabbit trajectories
    because rabbit speed profile is wrong.
  - Fix: add `evalData.rabbitSpeedConfig = gRabbitSpeedConfig;` (and `* computeVariationScale()`
    for consistency, though both return 1.0) at line ~756 in eval path.
  - Discovered while trying to reproduce 022 betterz2 gen 400 fitness in eval mode.

### [DONE 2026-04-07] Refactor Duplicate Fitness Constants
- ✅ Resolved by 022 conical-surface refactor. The old DISTANCE_TARGET / ATTITUDE_NORM
  constants no longer exist. fitness_computer.h is the single source of truth for
  the conical scoring surface (FitDistScaleBehind, FitDistScaleAhead, FitConeAngleDeg).

### [DEFERRED] Streak Threshold Ramp (022 T024)
- Originally proposed in 022: ramp `FitStreakThreshold` from min (e.g., 0.1, ~22m
  forgiving) to max (0.5, ~7m demanding) over training via `computeVariationScale()`.
- Goal: early generations get streak credit for "getting closer," late generations
  demand tight tracking.
- **Verdict 2026-04-07**: betterz2 (V4 conical, 400 gens) converged strongly without
  this. Not needed for current curriculum. Park as a potential tool if a future
  curriculum widens or training plateaus on a harder task.
- Implementation (when needed):
  - Add `FitStreakThresholdMin` / `FitStreakThresholdMax` to autoc.ini, config.h, config.cc
  - In `computeScenarioScores()`, interpolate threshold = min + (max-min) * computeVariationScale()
  - FitnessComputer constructor takes the interpolated threshold

### [030 v1 — UNPARKED 2026-05-08] Worker-side scenario priming + (deferred V2) LRU demand-fetch

- **Status**: UNPARKED. Forced into v1 path by 030 tracker-mode working-set explosion. Two-stage scope: V1 = static priming at worker init (this milestone); V2 = LRU + autoc-callback demand-fetch (deferred until libraries evolve over time).
- **Trigger fired 2026-05-08**: tracker training run (`autoc-tracker.ini`, pop=5000, 294 source scenarios, 20 threads) OOM'd on a 128 GB machine **before gen 1 finished**. Root cause: each per-individual `EvalData` now carries a deep copy of the full source library in `EvalData.sourceList` (`src/autoc.cc:1015-1024`) — ~8.5 MB per `EvalData` (294 SourceScenarioTrajectory × ~600 ticks × 48 B `SourceTickSample`). The unbounded `ThreadPool::enqueue` (`include/autoc/util/threadpool.h:120`) queues all 5000 individuals' EvalData up front, each pinned alive by a `shared_ptr` capture in the lambda — 5000 × 8.5 MB ≈ **42 GB of sourceList copies in flight**, plus push_back deep-copy churn on the autoc side and serialize/deserialize cost on every RPC. M1 pathgen runs (same pop, same threads, e.g. `gen9540.dmp` at gen 460 in the latest pop=5000 minisim run, 42 MB on disk) fit comfortably in 128 GB because pathgen `EvalData` is ~50–100 KB per individual; tracker mode is 80–170× heavier per-eval **even though the output dmp is the same size** — the explosion lives in the per-eval RPC, not the artifact.
- **Why it can't wait**: training stalls on this exact config until either V1 lands or pop is dropped (which would invalidate scale comparison vs M1). V1 is the smallest unblock — the 294-scenario library is deterministic and fits in worker RAM 1×, not 5000×.

#### V1 — Init-time priming (FORCED-NOW, this milestone)
- **Approach**: new `WorkerInit` RPC sent once per worker right after the worker's TCP accept (worker fork is in `threadpool.h:60-79`). Carries everything currently scenario-invariant in `EvalData`: `sourceList`, `cameraConfig`, `beaconLeftConfig`/`Right`, `airframeProxy`, `flightArena`, `rabbitSpeedConfig`, `crashHullRadius`, `trailDistance`. Worker caches in process-local state.
- Per-eval `EvalData` shrinks to: NN bytes (`gp` + `gpHash`), `controllerType`, `mode`, `isEliteReeval`, `pathList` (still per-gen), `scenarioList` (still per-gen), `pCrashThisGen` (gen-varying), `trackerSourcePreRollTicks`, plus scenario index references into the worker-resident library — drops the ~8.5 MB sourceList payload entirely. ~50–100 KB per `EvalData`, matching pathgen's footprint.
- Memory footprint: 5000 × 8.5 MB → 20 × 8.5 MB = **160 MB instead of 42 GB**. Wire bandwidth drops 80×.
- **Scope: BOTH minisim AND crrcsim mod_inputdev need the new RPC.** Minisim path stays alive through 030 v1 (per the [Minisim retire / stub / remove] entry above) and is currently the only working tracker path (M11.preA crrcsim integration not yet smoke-green). Both ends need symmetric `WorkerInit` handling. Files: `include/autoc/rpc/protocol.h` (new RPC type + `EvalData` field migration), `src/autoc.cc` (`buildEvalData` + threadpool dispatch), `tools/minisim.cc` (worker-side cache + dispatch shim), `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp` + `CrrcsimTrackerHelper`.
- **Determinism**: scenarios are deterministic from joint-PRNG seeds (per [project_variation_design_principles.md](../.claude/projects/-home-gmcnutt-autoc/memory/project_variation_design_principles.md)). Static priming is correct as long as the library is stable across the run; library-evolves-over-time is the V2 trigger.
- **Sizing in the limit**: this is "send everything except the NN once at init." Same shape as the [BACKLOG] AutocConfig auto-print — anything that doesn't change per-eval should not be in per-eval RPC.
- **Out of scope for V1**: variable-rate / real-flight source robustness ([031 CANDIDATE] above) — V1 priming assumes a static deterministic library. Library curation / mirror-pairing ([031 CANDIDATE] above) — same.

#### V2 — LRU demand-fetch with autoc callback (DEFERRED)
- **When V1 isn't enough**: when the scenario library itself evolves over time — e.g., [project_library_based_training.md](../.claude/projects/-home-gmcnutt-autoc/memory/project_library_based_training.md) (winners-promote-into-library), or curriculum schedules that swap library subsets per phase, or scenarios > worker RAM (e.g., 10K+ entries in a future-extreme config). In those regimes "ship everything once at init" no longer holds.
- **Approach**: workers maintain an LRU cache keyed by `(scenarioId, libraryEpoch)`. On `EvalData` receive, worker looks up referenced scenarios in cache; on miss, fires a synchronous callback RPC to autoc requesting the missing entries; autoc serves from `gSourceTrajectoryList` (or its evolved equivalent). LRU evicts least-recent on capacity pressure. Sketch in `specs/archive/ZZZ-SCALEUP.md:1045-1055` (LocalScenarioCache prior art) — same pattern, smaller-scope first.
- **Why it stays deferred until needed**: LRU + bidirectional callback adds protocol complexity (a worker can now initiate an RPC to autoc, which means autoc grows a worker-init request handler thread or non-blocking reactor). V1 buys us the working set; V2's complexity is only justified when the library-evolves regime actually shows up.
- **Trigger to unpark V2**: first concrete milestone that requires a library that mutates within a run. Most likely: library-based-training milestone, or a 031 source-evolution feature.

- **Closes existing [NEXT] entry**: prior 3-bullet placeholder ("Send scenario table once at generation start, cache in crrcsim") subsumed and retired by V1 above.

### [NEXT] Trim EvalResults on the return path — score-only for non-elite
- **Sibling to** the [030 v1 — UNPARKED] "Worker-side scenario priming" entry above. Priming reduced **autoc → sim** transport; this entry reduces **sim → autoc** transport. Same family (cut wire size for the 5000-individual-per-gen hot path), different direction.
- **Surfaced 2026-05-08 priming smoke**: with priming wired (queue spike eliminated), autoc-side residual working set still sits at ~23–26 GB at pop=5000 / 294-scenario tracker training. Operator observation: the sim→autoc EvalResults are heavy on the way back too — per-tick `aircraftStateList` + `cameraViewList` + `targetTrajectoryList` for 294 scenarios × ~600 ticks ≈ 76+ MB serialized per individual. The non-elite training path collapses all of that into ~24 bytes per scenario via `computeScenarioScores` and discards the rest.
- **Approach**: add an `EvalResultsLite` (or equivalent) carrying only `crashReasonList`, `arenaEgressCount`, `hullStrikeCount`, scenarioList, and a pre-computed `std::vector<ScenarioScore>` (worker-side `computeScenarioScores`). Send `EvalResultsLite` for training evals; full `EvalResults` only when `isEliteReeval` (the elite is the only one whose per-tick state is dumped to S3). Worker already branches on `isEliteReeval` for `debugSamples` / `physicsTrace` — extend that branch to also gate per-tick state.
- **Memory benefit**: peak transient receiveRPC path drops from ~76 MB × 20 concurrent workers to ~tens of KB. ~3 GB of resident `WorkerContext.evalResults` collapses to ~MB. Combined with the `receiveRPC` triple-copy (vector + string + istringstream + deserialized object) the transient saving could be 8–10 GB on autoc. Won't fix all of the 25 GB — heap fragmentation, AWS SDK buffering, and S3 PutObject upload buffering for elite dmps are separate — but should take a meaningful bite out of it.
- **Scope: BOTH minisim AND crrcsim mod_inputdev** for the same reason as priming (minisim is still the only working tracker path).
- **Out of scope for v1**: changing dmp on-disk format. Elite-reeval still produces the full v=2 EvalResults dump as today; we're trimming the wire payload, not the artifact.
- **Trigger**: after priming validates at production scale and operator wants to push autoc-side memory further down. Naturally pairs with the V2 LRU demand-fetch direction in the priming entry — if we're refactoring the protocol anyway, do both directions in the same wire-format pass.
- **Measured 2026-10-14 (043 t6, gen 182, 1 s CPU samples; full record in [artifacts-t6/MANIFEST.md § 5d](043-acro-dual-loop/artifacts-t6/MANIFEST.md))** — this is now a *time* item as much as a memory one. During the eval phase the parent runs at **161 % of a core** the whole time (deserialising ~1.7 G `EvalTick`s per generation and scoring parent-side) on a 20-core box that is 96 % busy, so the 20 workers get **84 % of a core each**; between generations there is a **25 s single-threaded parent phase** (selection ≈ 1 s, the rest dmp serialise/zstd/S3 + data.dat) with every worker idle. On a 520 s generation that is ~15 % contention and ~5 % serial. Separately, generation time across the 043 bakes went 310 s (t2) → 465 (t3) → 577 (t5) at identical sims/gen: t3→t5 is the randomA course (+28 % ticks per flight — real work), but **t2→t3 is a +47 % per-tick cost at the same flight length**, candidates being the INAV rate loop moving into the 5 ms physics loop (10× the calls) and the per-tick `stepScore`/`envelopeSecs` on every sim's `EvalResults` — a step-test A/B with and without `<controllers>` settles it. Order of attack when the box is free: (1) the A/B, (2) `EvalResultsLite` + worker-side scoring, (3) overlap the dmp write with the next generation's dispatch.

### [DEFERRED] Output Cleanup
- OutputDir config key, auto-created run subdirectory, clean eval prefix naming

### [DEFERRED] Training Run Archive Policy (moved from 024 T204)
- One-page `docs/TRAINING_RUN_ARCHIVE.md` documenting: naming scheme for
  training runs, retention policy (what to keep, what to discard), and a
  record of the current canonical run (`test4-data.dat`, now cadence7).
- Current ad-hoc: training runs live in `/home/gmcnutt/autoc/data.dat` +
  `logs/autoc-<feature>-<name>.log` + S3 bucket artifacts. No formal
  rotation; big `.dat` files accumulate.
- Write when the accumulated `.dat` size becomes a problem or when a
  new run needs canonical-reference status for post-flight analysis.

### [NEXT] Per-axis / per-path analysis from S3 .dmp instead of data.dat
- **Problem**: `data.dat` is overwritten at the start of every training run.
  The per-axis aggressiveness time-series + per-path roll/pitch rate analysis
  in `specs/029-no-future-arch/plot_per_axis_time_series.py` reads `data.dat`
  directly, so as soon as the next training launches, the prior run's
  analysis is no longer reproducible. Specific instance: pastonly2 finished
  2026-05-02, pastonly3 launched same day → pastonly2's data.dat lost. We
  cannot retroactively re-render pastonly2's per-path roll/pitch RATE chart
  with the new normalization (introduced 2026-05-02 in this same session).
- **Long-term solution**: extend the per-axis analysis tooling to read
  per-tick aircraft state from the S3 `.dmp` files (cereal-serialized
  `EvalResults` containing `aircraftStateList[scenario][tick]`). Each gen's
  best individual is dumped to S3 (per `src/autoc.cc:1119-1146`), so
  per-tick quaternion + outputs are recoverable for any prior run as long
  as S3 retention holds.
- **Implementation sketch**:
  - New tool: `tools/aircraft_state_extractor.cc` (or extend `nnextractor`).
  - CLI: `--source-run <S3-prefix> [--gens 0-800] --out per-tick.csv`
  - Iterates all gen .dmp files for the run, deserializes `EvalResults`,
    flattens `aircraftStateList[scenario][tick]` into a CSV with columns
    matching today's `data.dat` (Scn, Pth/Wnd:Step, qw qx qy qz, outPt
    outRl outTh, etc.).
  - Existing `plot_per_axis_time_series.py` reads either source (data.dat
    OR extracted CSV) — minor parser tweak.
- **Why this enables**: retroactive per-path metric refinement (like the rate
  normalization we just added), cross-run direct comparisons (pastonly2 vs
  pastonly3 vs more-rnn3 on the same metric, computed identically), and
  reproducibility of analysis when source data.dat has been overwritten.
- **Trigger**: next time we want to retroactively analyze a prior run with a
  metric we didn't compute at the time. Likely fires when 030 needs to
  cross-compare pastonly2 / pastonly3 / 025 controllers post-hoc, or when
  a flight-test outcome motivates re-checking some prior controller's
  per-path behavior.
- **Out of scope for v1**: extracting non-best individuals (only the gen's
  elite is dumped to S3); extracting per-tick PidInternals (not in
  EvalResults today — would need another schema add); replicating data.dat
  byte-for-byte (just the columns the per-axis analysis needs).

### [NEXT] Snapshot / resume training mid-run + adaptive gen-budget
- **Problem**: Path A config (pop 5000, gens 800, NNSigmaFloor 0.05) reliably
  hits sigma-floor around gen 500-550 across recent runs (more-rnn3, pastonly2,
  pastonly3). Once at floor, fitness drift over the remaining 250-300 gens is
  small (a few percent) — pure-exploitation refinement that could either be
  (a) skipped (terminating earlier saves ~24h compute per run) or (b) extended
  beyond 800 if the late-plateau is still moving (rare, but happens).
- **Today's blocker**: no checkpoint/resume mechanism. Each training run starts
  from gen 0; can't re-launch from gen 600 to extend, and can't kill at gen
  600 with confidence that "this is already the answer." So operator
  uniformly trains to gen 800 to confirm plateau is real even when the
  middle-third would have been definitive — wasted compute.
- **Long-term solution** (two parts):
  1. **Periodic checkpoint dump** — every N gens (say N=50), serialize the
     full population (NNGenome[]) to disk + log gen state. Same `cereal`
     stack as S3 dumps, just population-wide instead of best-only. ~1-2 GB
     per checkpoint at pop=5000 × 1923 weights — manageable rotation policy.
  2. **`--resume <checkpoint.dat>`** flag on autoc — load population, set
     gen counter, continue. Identical PRNG seeding semantics (one of the
     fields in the checkpoint).
- **Adaptive gen budget** (smaller follow-on): given checkpointing exists,
  add a runtime termination heuristic — e.g., "if last-N-gens fitness slope
  < threshold AND sigma at floor for ≥ M gens, stop." Operator-overridable.
  Saves the wasted late-plateau gens automatically.
- **Trigger**: when a 029-class run produces a clearly-converged controller
  before gen 800 AND the operator wants to run a *follow-up experiment*
  (variation in 025, derived features in 029-T061, etc.) and would benefit
  from "warm-start from the converged checkpoint" rather than re-training
  from gen 0. Concrete instance: pastonly3 may hit clean plateau by gen
  600 of 800, but operator continued because no resume mechanism exists.
- **Out of scope for v1**: distributed checkpointing across worker nodes
  (single-machine training only); checkpoint-format versioning (tracker-
  mode-aware); selective restart (e.g., load weights but reset variation
  ramp).

### [NEXT · 🔶 IMMEDIATE FIX ACTIVE → 045 Phase 0c (US9)] Make pathgen.h Portable for Embedded
> 🔶 **2026-11-30**: Immediate `FortyFiveDegreeAngledLoop` `0.5 → 0.05 rad` step sync is **active in 045 Phase 0c (US9, T107)**. Full single-source desktop/embedded refactor stays deferred here.
- Single pathgen.h that works on both desktop and embedded
- Current state: embedded_pathgen_selector.h is a manual clone of desktop pathgen.cc
  with different helpers — changes don't propagate (e.g. FortyFiveDegreeAngledLoop
  still at 0.5 rad step vs desktop 0.05 rad after fix 45df719)
- Immediate fix: update embedded FortyFiveDegreeAngledLoop to 0.05 rad step
- Long-term: refactor so both desktop and embedded use the same path generation code

---

## Embedded / Hardware

### [DONE — 045 US2 T016] USB Log Download from Xiao
> ✅ **Done in 045 Phase 0 (US2 T016)**: USB-serial `DUMP:<file>` console command + `specs/045-m2-tracking/xiao_serial_dump.py` shipped alongside BLE v2 windowed/resumable download.
- BLE log download is slow (BLE bandwidth-limited) AND unreliable in the
  field — drops/stalls observed even when no other 2.4 GHz interference is
  present. Pre-flight log retrieval blocks turnaround between flights.
- Need: USB-CDC (or USB Mass Storage if simpler) path to dump xiao flash
  log files. Xiao SAMD/nRF supports USB-CDC out of the box.
- Implementation sketch: enumerate flight log files on flash, expose a
  serial menu over USB (e.g., `LIST`, `DUMP <name>`, `ERASE`) — same
  protocol surface as BLE so the host-side download tool can share most
  code. Should not regress BLE path; both are useful (USB at the bench,
  BLE for opportunistic extracts).
- Hold the BLE-reliability investigation as a separate orthogonal item;
  USB download is the practical workaround.

### [NEXT] Export RC Commands to Xiao Log
- Log RC commands throughout entire flight for full playback visualization
- Location: xiao/src/msplink.cpp

### [021 · never built · ✅ PROMOTED 2026-11-09 → 045 N4] Xiao Onboard IMU as AHRS Cross-Check
> ✅ **Promoted 2026-11-09 → [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N4**, revived as the **primary** span-local inertial frame (GPS as soft cross-check, INAV as safety fallback), not only a cross-check. 021 never implemented it (no IMU code in `xiao/src`).
- Moved to [specs/021-xiao-ahrs-crosscheck/spec.md](021-xiao-ahrs-crosscheck/spec.md)
- P0 blocker: Mar 27 flight showed uncontrolled rotation — cannot tell if AHRS or gain mismatch
- LSM6DS3 + Madgwick on Xiao, log alongside INAV quat, compare post-flight

### [DEFERRED · ✅ PROMOTED 2026-11-09 → 045 N3] GPS Dropout Handling During NN Control
> ✅ **Promoted 2026-11-09 → [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N3.** It happened on 11-08: frozen position, zero velocity for 2.3 s, then a 105 m reset; nothing flagged it.
- What happens when GPS drops out during NN-active control? Position freezes, NN sees stale data
- Need: xiao detects stale position (no update for N ms) and either disables autoc or flags it
- Also consider MSP communication loss detection and safe fallback

### [DEFERRED] Xiao Safety Checks Pre-Arm
- Ensure mode flip is safe: RC failsafe, RC disarm, hold/RTH should disarm co-processor

### [PRE-FLIGHT / 023] Failsafe Refinement and Bench Verification
- **Blocker for next flight test after 023 NN training lands.** Not a 023 spec
  deliverable, but must be addressed before flying the new NN policy. Source:
  `docs/failsafe-behavior-audit.md` (2026-04-08 audit, see also
  `docs/inav-signal-path-audit.md`).
- **Current state**: `xiao/inav-hb1.cfg:1419-1432` has `failsafe_procedure = DROP`.
  Acceptable for the current foamboard platform (~100g, minimal ground-impact
  risk) and has been running this way for a while. User's earlier aircraft used
  "launch, fly out, reset home, orbit home at 50m" — that is the aspirational
  target procedure for larger/future platforms.
- **Four specific items from the audit:**
  1. **Failsafe has NEVER been exercised in real flight** on this platform
     (audit confirmed no failsafe events in any 2026-04-07 flight log).
     DROP path has never actually fired during an autoc span. **Action:**
     bench test with physical SBUS disconnect during an active autoc span,
     verify the full chain works: INAV trips → DROP disarms → xiao detects
     FAILSAFE bit via `MSP2_INAV_LOCAL_STATE` → xiao calls `stopAutoc()` →
     recovery path (disarm/rearm OR stick-wiggle above `failsafe_stick_threshold = 50`).
  2. **SBUS receiver failsafe value behavior is unverified**. If the receiver
     is configured to "hold last values" on signal loss AND AUX1 was HIGH
     (armed) at the moment of loss, AUX1 stays HIGH after loss, keeping
     `BOXARM` active. The only thing that actually disarms is the main
     failsafe state machine calling `disarm(DISARM_FAILSAFE)` at
     `flight/failsafe.c:587`. **Action:** verify the receiver's failsafe
     channel config on the bench. Document the observed AUX1 behavior
     during signal loss.
  3. **Brittle recovery mechanics**. Depending on INAV settings, recovery
     from failsafe requires either (a) disarm + rearm (possibly in-flight
     if `nav_disarm_on_landing` etc. is off), or (b) sticks above
     `failsafe_stick_threshold = 50` clearing failsafe without disarm.
     Exact current behavior is undocumented for the hb1 platform. **Action:**
     document the recovery behavior, test both paths on the bench.
  4. **Aspirational upgrade path** — for larger/future aircraft or more
     aggressive flight envelopes, switch `failsafe_procedure` from DROP to
     LAND or RTH. Would require: `failsafe_fw_roll_angle` / `pitch_angle` /
     `yaw_rate` tuning for glide, `failsafe_min_distance` semantics, and
     re-auditing the MSP override + failsafe state machine interaction per
     C4 in the audit doc. Not for 023.
- **Why not in 023**: failsafe mechanism is orthogonal to NN representation +
  training work. But the NN policy being harder to pilot-debug raises the
  stakes on reliable control handoff, so failsafe refinement is pre-flight
  prerequisite work, not "nice to have."

### [CLOSED / WONTFIX 2026-11-30 — 045 Phase 0c audit] INAV Fork Patch: mspOverrideInit First-Frame Bug (C1)
> ✅ **Audited & deliberately preserved in 045 Phase 0c (2026-11-30, US9 / T106)**: Git history (`52374cb37` / revert `c412bfd76`) and `specs/043-acro-dual-loop/bench-notes.md:43-58` proved `rxDataRecoveryPeriod` in `src/main/rx/msp_override.c` is load-bearing (~700 ms handoff window primes the NN's 0.8 s history buffer, matching CRRCSim `EngageDelayMsec = 750`). Preserved intentionally with an explanatory comment in `msp_override.c`.
- **Source**: `docs/failsafe-behavior-audit.md` §Latent Bug Assessment → C1.
- **Bug**: Even with `failsafe_recovery_delay = 0`, MSPRCOVERRIDE engage still
  pays a 200 ms floor because `mspOverrideCalculateChannels()` runs at 50 Hz
  from boot and pre-connection ticks update `validRxDataFailedAt = millis()`
  every tick. The first valid MSP frame sees a tiny
  `(validRxDataReceivedAt - validRxDataFailedAt)` difference and must wait
  the full `rxDataRecoveryPeriod` before `rxFailsafe` clears.
- **Fix**: in `src/main/rx/msp_override.c:mspOverrideInit()`, initialize
  `validRxDataReceivedAt = millis() + rxDataRecoveryPeriod`. OR: in
  `mspOverrideCalculateChannels()`, on the first
  `rxSignalReceived = true` transition, unconditionally set
  `rxFailsafe = false`. Either approach makes MSPRCOVERRIDE engage instant
  once xiao starts streaming frames.
- **Why not in 023**: INAV source change is out of scope for a feature
  focused on autoc NN representation + training. The sim already models
  the 750 ms delay via `EngageDelayMs` in Change 1b, and real flights
  work around it (pilot aligns, releases, throws the switch, aircraft
  coasts briefly on momentum). This is a correctness cleanup for a
  future release, not a 023 blocker.
- **Risk assessment**: low. The fix is local to `msp_override.c`, only
  affects the initial boot state, does not touch the main failsafe state
  machine, and does not change behavior for any scenario other than
  "first MSPRCOVERRIDE engage after boot". Bench verification is
  straightforward (measure engage delay before/after).

### [DEFERRED] Xiao-Side Independent RC Dropout Detection
- **Source**: `docs/failsafe-behavior-audit.md`.
- Currently xiao only detects failsafe via the `MSP_MODE_FAILSAFE` bit in
  `MSP2_INAV_LOCAL_STATE`. This means xiao's `stopAutoc("failsafe")` only
  fires AFTER INAV's main failsafe has already tripped. xiao has no
  independent way to detect RC dropout before INAV acknowledges it.
- Defense in depth: xiao could track MSP round-trip latency and pause
  autoc if a threshold is exceeded, OR directly monitor SBUS health via
  a separate serial channel.
- Not urgent for 023 — the current coupling works well enough for DROP.

### [DEFERRED] Speed Up Logfile Download
- BLE download may be over-bucketed from prior troubleshooting

---

## Visualization

### [NEXT] Renderer Playback Enhancements — per-tick scrub + streak/multiplier overlay
- **Per-tick scrub controls — ✅ CLOSED 2026-07-30 by 040 T065a.** Unparked into 040
  rather than left deferred, because the US4 checkpoint ("does dropout and
  reacquisition look physical?") is NOT ANSWERABLE at realtime: warm relock is
  154 ms (3 ticks) and cold acquire 308 ms (6 ticks), so the behaviour-defining
  distinction plays out in under a third of a second. Shipped in
  `tools/renderer.{cc,h}`: `Space` play/pause (rapid-finish moved to `F`),
  `.`/`,` ±1 tick, `>`/`<` ±10, `Home`/`End`, `[`/`]` jump to previous/next
  perception event (lock-state transition or hull strike), plus a tick-index +
  pause readout on the stopwatch. Tick length is DERIVED from consecutive
  recorded timestamps, not assumed.
- The streak/multiplier overlay below is still open.
- **In-streak counter overlay**: per-tick `streakCount` displayed alongside
  the rendered aircraft, so you can see "is this a streak tick? for how long?"
- **Points multiplier overlay**: per-tick `multiplier` (= 1 + (streakMultMax-1) ·
  streakCount/streakStepsToMax), the same value `FitnessComputer::applyStreak`
  uses to amplify stepPoints during fitness aggregation.
- **Data path**: per-tick streak/multiplier are NOT in `EvalResults` today
  (only scenario-aggregates `maxStreak` / `totalStreakSteps` / `maxMultiplier`
  on `ScenarioScore`). Two implementation options:
  - **Re-synthesize in renderer/script**: replay `FitnessComputer::applyStreak`
    against captured `aircraftStateList` + `pathList` + autoc.ini config knobs
    (`fitStreakThreshold`, `fitStreakRampSec`, `fitStreakMultiplierMax`).
    No schema change. Drift risk: renderer math must match training math.
  - **Capture per-tick on AircraftState**: add 2 fields (streakCount int +
    multiplier float) per tick. Ground truth, no drift, ~negligible dump size
    increase. Cereal schema bump (per project policy: no versioning shim, old
    dumps unloadable post-bump).
- Recommend the schema-bump path for permanent renderer feature; recompute
  is fine for one-off Python diagnostics in the meantime.
- **Files likely involved**: `tools/renderer.cc` (UI controls + overlay),
  `include/autoc/eval/aircraft_state.h` + cereal serialization (if capturing),
  `src/eval/fitness_computer.cc` (export the per-step multiplier alongside the
  streak update — it's already computed, just discarded).

### [DEFERRED 2026-05-08] Renderer 1st-person camera-POV view (was 030 T054)

- **Trigger**: when operator wants to *deeply inspect* one scenario from the chase craft's POV — full main-viewport render through the camera's pose+FOV. Beacons appear as colored points at projected `(screen_x, screen_y)` at full screen scale (vs the small mini-panel).
- **Why deferred from 030 v1**: the M9b mini-panel HUD (T055/commit 58cf328) covers the load-bearing "what does the NN see?" question for smoke-test signal-or-not. Full 1st-person view is research-grade analytics — useful when diagnosing a specific failure (e.g., "did the chase fly into a sentinel-rich scenario?") but not required to declare v1 done.
- **Scope**: second VTK renderer (or split-screen overlay) using chase camera pose from `cameraViewList[i][k].camera_pose_world_pos` + orientation as VTK camera; FOV deg → projection matrix; render full scene (target craft + arena + plane). Beacon dots already projected by M5 — render at fullscreen coords matching mini-panel.
- **Files likely**: `tools/renderer.cc` only. Roughly 150-300 LOC.

### [CLOSED 2026-07-30 by 040 T065a] Renderer scrub controls (was 030 T057, rolled-in from earlier 028 entry)

- **Closed**: shipped as the 040 playback transport. The "not load-bearing"
  judgement was right for 030's smoke test and wrong once US4 put 3-tick and
  6-tick events on screen — see the entry above for the shipped bindings.
- The old note that backstep is risky does not apply: playback is RECORDED data,
  so a step back is an index decrement. The hidden-state problem in the entry
  below only bites a renderer that re-runs the NN, which this one does not.

### [DEFERRED 2026-05-08] Renderer streak/multiplier overlay (was 030 T058, rolled-in from earlier 028 entry)

- **Trigger**: when operator wants per-tick `streakCount` + `multiplier` shown alongside the rendered aircraft. Today `EvalResults` carries scenario-aggregates only.
- **Why deferred from 030 v1**: optional; smoke-test fitness signal reads from the gen-level fitness curve directly via `data.stc` + `plot_evolution_progress.py`.
- See "[NEXT] Renderer Playback Enhancements" entry below for the schema-bump-vs-resynthesize tradeoff.

### [DEFERRED] Blackbox Rendering Improvements
- Select path + blackbox log for comparisons, FPV mode

### [DEFERRED] CRRCSim Display Dependency
- CRRCSim requires valid DISPLAY even in headless mode

### [DEFERRED] Clean CRRCSim Shutdown
- Polling loop for keepalive; clean exit when autoc exits

---

## Code Cleanup

### [NEXT] crrcsim mod_inputdev — link autoc_common instead of cherry-picking sources
- **Current**: [crrcsim/src/mod_inputdev/CMakeLists.txt:21-23](../crrcsim/src/mod_inputdev/CMakeLists.txt#L21-L23) compiles three autoc-side files directly into `mod_inputdev.a`:
  ```
  ${CMAKE_SOURCE_DIR}/src/nn/evaluator.cc
  ${CMAKE_SOURCE_DIR}/src/nn/serialization.cc
  ${CMAKE_SOURCE_DIR}/src/eval/sensor_math.cc
  ```
- **Problem**: any new file in `src/nn/` or `src/eval/` that an above .cc references at link time silently breaks the crrcsim build at link, with `undefined reference` errors. The 028 telemetry.cc landing tripped this — `evaluator.cc` called `RecurrentTelemetry::activation_ratio()` which lived in `telemetry.cc`, and crrcsim's mod_inputdev didn't pick up telemetry.cc. Worked around by inlining the method in `evaluator.h`, but the architectural fragility remains.
- **Fix**: have `mod_inputdev` link against `autoc_common` (which is built by the parent autoc CMakeLists). crrcsim already builds via `add_subdirectory(crrcsim)` per Constitution Principle IV (Unified Build), so `autoc_common` is in scope. Remove the cherry-pick lines, add `target_link_libraries(mod_inputdev autoc_common)` (or thread it through the crrcsim link chain to wherever the final crrcsim binary links).
- **Risk**: low. autoc_common pulls in cereal/inih/Eigen/etc., all of which crrcsim already depends on transitively (mod_inputdev's evaluator.cc compile already needs them). Possible duplicate-symbol issues if any crrcsim file also defines something autoc_common does — none observed but worth checking on first build.
- **Alternate workaround**: keep the cherry-pick pattern but add a `mod_inputdev` build-time test that asserts no undefined references in the link target. Less clean but lower-risk.
- Triggered by: 028 telemetry signals (Apr 2026). Will re-trigger on the next autoc-side .cc addition that evaluator.cc transitively references at link.

### [DEFERRED] Memory Leak Investigation
- Small memory leak exists in autoc

### [DEFERRED] Cross-Platform Verification
- Train on aarch64, pull repo on x86
- Build and run renderer/nnextractor/eval against aarch64 S3 objects
- Validates cereal binary portability end-to-end

---

## 042 spin-offs — sensing beyond the cooperative beacon (filed 2026-08-17, from the 042 strategy discussion)

### [M3/M4] ST VL53L9CX multizone ToF (~9 m / 30 ft) — terminal ranging AND non-broadcasting targets (operator 2026-08-17)

**Operator note**: *"we've noted this before as perhaps the mode to use when close in — and for the cases
where the target does NOT broadcast their position — this is m3 or m4 stuff … st vl53l9cx — 9m (30ft) —
an impressive piece of hardware to use for target locked-in mode."*

- **Why it is interesting beyond ranging**: the whole 031/042 chain discriminates by Gold code, so it only
  ever sees a *cooperative* target. A 2-D ToF array sees geometry, not cooperation — it is the natural
  sensor for an opponent that does not carry a beacon. That is an M3/M4 capability question, not a 042 one.
- **Second use**: ToF is the only thing that resolves **multipath** directly — metres of path difference is
  exactly its resolution and is ~10⁻⁹ of a chip in code phase (see 042 spec §9). But the cheaper answer to
  multipath is the birded stereo pair already on the roadmap, so ToF is not needed *for that*.
- **The fit is better than it first looks**: 9 m at 13–25 m/s closure is ~0.4–0.7 s — a *terminal* sensor,
  not a tracking one. But that window is exactly where the beacon correlator is weakest: near field means
  maximum apparent angular rate (248°/s at 3 m) and therefore minimum usable integration time (042 spec
  §2.5). ToF is per-frame geometry with no code lock to lose — **the two sensors fail in opposite
  directions.**
- ⚠ **Datasheet check before anything leans on it**: FOV (this family is typically ~60–65° diagonal —
  narrow vs the 95° camera field), zone count, frame rate vs the 20 Hz tick, sunlight and water
  performance, mass and power.
- **Tradeoff the operator flagged**: *"tradeoffs on too many sensors of course."* Each added sensor costs
  mass, power, wiring, a coordinate convention, a calibration and a failure mode. Ranking for the airframe:
  stereo pair (already committed, solves multipath + ranging + photons) > AHRS (already aboard) >
  polarizer (grams, passive, 3 dB) > ToF (heaviest, narrowest, but the only non-cooperative sensor).

### [042-D data, research later] Multipath over water — the pond at the park

A specular pond reflection **carries the same Gold code** and is **near-equal brightness at grazing
incidence**, so the code — the entire discrimination scheme — is blind to it. Full analysis, the ranked
discriminators (`q_fine/q_coarse` extent, scintillation, mirror-pair geometry, stereo disparity), the
Brewster-polarizer experiment, and the height-above-water inversion are written up in
[042 spec §9](042-camera-receiver/spec.md). **042 buys option value only**: record the three fields, apply
the same-code pair rule, and capture raw over the pond (plus a bench water-tray proxy on the pan rig).
Research proper is 043-or-later.

---

### [Build tree] Retrofit xiao / beacon-pod / stepfpga into one meta-target (operator 2026-08-19)

*"Today xiao build is separate from the main autoc/crrcsim build — maybe it shouldn't be so we detect
latent faults earlier … a super clean CMake build seems right, across this box or WSL — prob same for
FPGA."*

042 establishes the pattern on greenfield code (plan.md §Build-tree principle): **tier 0** native host,
**tier 1** `--with-embedded` cross targets needing no hardware, **tier 2** opt-in (Diamond/Windows,
hardware-attached). The retrofit is the remaining work:

- Wrap `xiao` (PlatformIO) and `firmware/beacon-pod` (avr-gcc Makefile) as CMake custom targets under
  `all-targets`, propagating exit codes. **No migration required** — CMake invokes, it does not need to
  understand them.
- **Contracts at arm's length, not shared headers** (operator 2026-08-19: *"shared headers wind up being
  sprinkled with `#ifdef xiao` … maybe arm's-length contracts like we have with INAV"*). Each interface
  (record stream, NN01 format, Gold tables) gets a contract document that emits **golden byte vectors**;
  every implementation verifies against the same vectors with its **own** codec, in its **own** test suite.
  Zero shared source, zero `#ifdef`, zero build coupling — MSP's separation with MSP's runtime-only drift
  detection fixed. A shared header is permitted only if it is pure data description (fixed-width, explicit
  endianness and padding, no bitfields, no enums-as-storage, no platform includes); **one `#ifdef` means it
  should have been a contract**. The ATtiny412 (8-bit `int`, different alignment) never shares a header.
- `stepfpga` stays tier 2 (Diamond is GUI-oriented, licensed, Windows-hosted; the FPGA route is parked).
- Constraint: avr-gcc on the ATtiny412 is 8-bit — anything shared down to the pod needs strict `stdint`
  discipline.

**Governance follow-on**: Constitution IV mandates the top-level CMakeLists as single source of truth while
Constitution II lists `rebuild.sh` *and* `pio run` as separate commands. Once the meta-target is real,
Principle II can collapse to one command — an amendment to make **when the mechanism exists**, not before.

---

## 043/044 flight article — single-board integration (filed 2026-08-21, from the platform discussion)

### [043/044 — the headline hardware item] Single-board flight article: CM5 carrier + sensor + XIAO on one PCB

**Operator note (2026-08-21)**: *"was thinking a single board solution for the camera, xiao — and arguably
the inav but we can keep that separate as a safety consideration — is in the back of my mind given low
volume FPGA is pricey."* Preceded by the platform challenge: *"the Pi might be the wrong choice here —
rather at these prices several jetson embedded systems are lighter and more powerful."*

**Three things this discussion settled, so they are not re-litigated:**

1. **INAV stays on its own board.** Different failure domains and different update cadence. Vision is
   best-effort and gets reflashed at the field; flight control must not. The MSP link stays the only
   coupling, which preserves the property that a hung correlator is a degraded mission rather than a
   lawn dart. The operator's own framing, and it is correct.

2. **The FPGA is already out of the flight receiver — do not re-add one.** [042 spec §10](042-camera-receiver/spec.md)
   already carries the verdict (*"the correlator bank does not need an FPGA on this host"*); the
   CrossLink-NX-EVN in the [040 plan](040-camera-redo/camera-hardware-phase/plan.md) existed to receive
   MIPI and record, which any Pi-class SoC does natively, and the StepFPGA is a **bench decoder**, not
   flight hardware. The low-volume FPGA economics the operator is reacting to are real, but the fight is
   already won. **The trap to watch for is an FPGA sneaking back in as a MIPI ingest bridge.**

3. **The XIAO cannot be the vision processor.** The nRF52840 is a 64 MHz Cortex-M4F with no MIPI CSI-2
   receiver and no parallel DCMI. Against §10's 640 Mops/s front-end budget it is ~10× short, and more
   fundamentally it cannot ingest pixels at all. So "single board camera + xiao" resolves to *one board
   carrying a vision SoC **and** the nRF52840* — a carrier design, not an MCU design.

**The design that fits the constraint (volume 1–5, no NDA, no MOQ, no gateware NRE):**

| block | part | why |
|---|---|---|
| vision SoC | **CM5** (BCM2712, 2×4-lane MIPI CSI) | keeps libcamera, keeps `core/`, keeps the patched `ov9282` as the de-risk path, keeps all three build paths in [042 spec §16.1](042-camera-receiver/spec.md) intact |
| sensor | OG0VA when R4 lands; **OV9281 on a flex until then** | board is not gated on procurement — see the sensor entry below |
| MCU | **XIAO soldered down** (castellated), not a bare nRF52840 | keeps the PlatformIO build and the 039 flight-log format, and keeps a **pre-certified radio** — skips RF layout, antenna tuning and cert entirely |
| storage | NVMe | [042 spec §8](042-camera-receiver/spec.md) continuous full raw |
| power | 5 V POL + damped bulk leg | per §16.3; see the power entry filed alongside this one |

Estimated ~60–70 g against the present 100–130 g **plus** XIAO plus harness. Cost is a CM5 plus a 4–6
layer carrier at qty 5.

**Why not Jetson (checked 2026-08-21, so it is not re-opened on vibes):**

- **The compute is already free.** §10 budgets the steady-state front end at *20 % of one A53*. The
  [bench journal](031-beacon-camera/bench-journal.md) measured the Pi 5's A76 at 6.2× the A53
  (`mac_i16` 7.6 GMAC/s, `reduce4` NEON 27 G/s) → **~3 % of one Pi 5 core**. Cold acquire (123 MMAC) is
  ~16 ms on one core and is threaded off capture by design. A Jetson's 67 TOPS of Ampere + tensor cores
  addresses a workload this project does not have — there is **no DNN on the camera path**, and NN01 runs
  on an nRF52840 at 20 Hz with 54 inputs.
- **Not actually lighter at system level.** The Orin module is light (~30–35 g); the dev kit with carrier
  and heatsink is heavier than the Pi 5 stack, and 7–25 W against the Pi 5's measured 7–12 W means a
  bigger thermal solution *and* more pack (§16.3 budgets the Pi 5 at ~1 A, ~8 % of the 4 Ah pack).
- **CPU is a wash** on the part this workload uses: 6× A78AE @ 1.7 GHz vs 4× A76 @ 2.4 GHz.
- **The switching cost is a sensor driver port, and it is the work just completed.** NVIDIA's ISP does
  not support OV9281 (mono, the ISP wants Bayer) → pure V4L2/VI bypass, so Argus gives nothing. A custom
  sensor needs a `tegra_cam_platform_sensor_ops` driver, a DTS mode table with hand-computed MIPI
  timings, registration in `nvidia-kernel-oot`, and correct NVCSI **and** VI DMA config. Every custom
  high-fps mode is another DTS entry. [plan.md](042-camera-receiver/plan.md) also names libcamera
  per-frame metadata + request-level control as a dependency, with no clean V4L2-bypass equivalent.
  *(The core/shell split does protect `core/` — Jetson is aarch64, so it cross-compiles and the
  DGX-native NEON oracle still holds. The loss is confined to `io/` + `app/` + the kernel driver.)*

**Why not the full MCU collapse yet — but keep the trigger.** The genuinely interesting single-chip
option is **STM32N6**: Cortex-M55 @ 800 MHz with **Helium (MVE)** int8/int16 vector SIMD, a **MIPI CSI-2
host + DCMIPP** pixel pipeline doing crop/decimate/format in hardware, and a 600 GOPS Neural-ART NPU idle
until a learned detector appears. More credible than it sounds because **`core/` already gates on scalar
reference paths and scalar-vs-NEON equivalence tests** — a Helium backend is structurally the case that
architecture anticipates, and the existing tests prove it. Bare-metal would also turn §11.1's delivery
deadline from a `SCHED_FIFO` argument into a provable property. **What it costs, plainly**: it kills the
continuous-full-raw recorder (no MCU writes 116 MB/s, and §8 made that the flight design point), and it
is a custom board *plus* MIPI bring-up on a non-Linux stack *plus* a new SIMD backend — three new things
at once. **M4, conditional**, triggered only if flight mass or the recorder's necessity forces it.

**Couplings to record now:**

- **This is coupled to 042-E2 (xiao transport, → 043).** If the XIAO ends up on the carrier, the transport
  becomes a board trace and the design space changes completely. **Do not over-invest in a cable-based
  UART/I2C transport in 043** — or pick one that survives becoming a trace.
- **Thermal**: the enclosure/airflow question in the 042-deferral thermal entry is the same question this
  board answers; build the board with the thermal instrumentation already in hand.
- **Power**: §16.3's separate BEC + damped bulk leg becomes an on-board POL. Injection lands on the CM5's
  5 V rail with `PSU_MAX_CURRENT=5000` in the bootloader EEPROM (the same setting the 52Pi EP-0241 PoE HAT
  documents, since it feeds the 5 V rail via the header and bypasses PD negotiation).

**Sequencing — the part that matters most:**

1. **Now** — fire the OG0VA R4 inquiry (below). Zero engineering, long lead, unblocks everything.
2. **042** — finish on Pi 5 + OV9281 as planned; publish the °/s knee that [§12](042-camera-receiver/spec.md)
   says buys the platform decision.
3. **043/044** — the CM5 carrier. Matches [plan.md](042-camera-receiver/plan.md)'s verification-ladder
   rung 3 (*"043 — new host, new frame rate, new capture regime"*).
4. **M4, conditional** — STM32N6 collapse.

⚠ **Do not build a board during 042.** A custom board mid-algorithm-bringup means every tracker anomaly
has a hardware suspect, which is exactly what makes 042 tractable today.

### [043+ — decide with R4] Sensor for the flight article: OG0VA vs the incumbent OV9281

**Operator note (2026-08-21)**: *"we aren't stuck on this camera — we had gone down a path of OG0VA sensor
which probably does work at our speeds."* Checked against the repo's own numbers, and it holds up:

| | OV9281 (incumbent) | OG0VA (040-era paper-primary) |
|---|---|---|
| QE @ 850 nm | **0.38** ([camera-era-knobs](031-beacon-camera/camera-era-knobs.md)) | **0.60** (product brief) |
| Fast mode | 1280×800; fighting the PLL for a small window | **480 fps @ 320×240** native |
| Measured reality | 288 fps @ 640×400, ~326 fps ceiling; [continue.md](042-camera-receiver/continue.md): *"cannot reach [480] at stock PLL"* | 480 fps is the datasheet mode |
| Frame sync | `ov9281_trigger` GPIO hack, parked in [research.md](042-camera-receiver/research.md) | **FSIN + built-in STROBE** |
| Lanes | MIPI + DVP | 1-lane MIPI |

Three reasons this is more than a swap:

1. **1.6× the photons at the beacon line**, straight into the link budget of a system whose entire job is
   pulling a modulated point source out of noise — 1.26–1.6× SNR depending on whether the regime is
   shot- or read-noise limited. Run it through the ¼-power code-rate law in camera-era-knobs for the range
   number.
2. **We are currently using a 1 MP sensor and discarding ~90 % of it to buy frame rate.** The OG0VA is
   natively the sensor being emulated — 320×240 @ 480 fps against the M2 grid's 320×200 @ 0.304°/px. No
   custom mode tables, no PLL fight, no pisp frame-duration-floor hack.
3. **FSIN/STROBE is architectural, not a nicety**, for a temporal-code correlator. It is the clean version
   of the frame-exact phase-locking question research.md parks behind the GPIO path.

**The catch, stated honestly: R4 is the same low-volume problem as the FPGA in a different costume.** No
public register spec, OEM/design-house channel, unknown MOQ and lead time — plus a sensor driver written
from scratch. *(That last part is the work already done once on `ov9282`, on a stack that documents its
driver model — unlike the Jetson case above.)*

**Decision rule**: the flight-article board is laid out for **OV9281 on a flex** unless R4 returns a
stocked eval module and a tolerable MOQ before layout freeze. The sensor must not gate the board.

---

## Completed / Superseded

- ~~Sigma Floor~~ — done (015 Phase 1)
- ~~Curriculum Ramp~~ — done (015 Phase 2, wind scenario ramp)
- ~~Fitness Decomposition~~ — done (015 Phase 2, per-scenario scores)
- ~~Pareto Multi-Objective~~ — superseded by epsilon-lexicase (015 Phase 3)
- ~~Demetic Mode Elite~~ — superseded by lexicase selection
- ~~Wind Speed Variation~~ — done (WindScenarios with varied seeds)
- ~~Immelman Path Fix~~ — done (T121a, progressiveDistance split-S fixed)
- ~~Float Precision Non-Determinism~~ — done (integer timestamps in Path)
- ~~GP Eval Node Test Coverage~~ — superseded (GP removed, NN evaluator has tests)
- ~~Fitness Output Formatting~~ — superseded (aggregateRawFitness is canonical)
- ~~Training Record Consistency~~ — done (S3 upload in eval mode, consistent keys)
- ~~Consolidate PRNG~~ — done (rng.h covers all sites)
- ~~Upper-Level Intercept Director~~ — superseded by entry variation training
- ~~Future State Predictor NN~~ — superseded by temporal history + forecast inputs
- ~~Behavioral Cloning Bootstrap~~ — not needed, direct NN training working

### [043 framing, filed 2026-08-25] A dedicated fast inner loop — xiao-hosted or other AHRS, replacing INAV in the control path
> 🔗 **2026-11-09**: [045 PRE-TASK](045-m2-tracking/README.md#-pre-task--navigation--attitude-integrity-filed-2026-11-09) N4 builds the xiao IMU frame this would run on (navigation only; the inner loop stays a separate, later step).

Operator 2026-08-25, while scoping 043: *"isn't clear we really want the added complexity of INAV in here —
it's there for safety and, sure, a FF system… sure, xiao or some other AHRS can replace INAV to be
dedicated inside our fast loop — but for now, this experiment is to see if offloading basic stability over
to a high speed loop helps and how much."*

- **What 043 actually tests** is architectural: does a high-speed inner rate loop fix the 2–5 Hz
  oscillation, and by how much. INAV is the fast loop that already exists and already carries the safety
  case — not a finding that it is the right host.
- **Why a dedicated loop might win**: removes the MSP round trip (13 ms mean) from the picture entirely,
  removes a whole firmware's worth of complexity from the control path, and lets the rate loop and the
  policy share one clock and one IMU frame. The xiao already has an LSM6DS3 (see
  [project_xiao_imu_crosscheck]) and already runs the 20 Hz loop.
- **Why not now**: INAV's fixed-wing loop is *tuned and flying*, and 043's whole premise is to change one
  thing. Replacing the host and the architecture in one step would make the result unattributable.
- **What 043 must produce to make this decidable**: ⭐ **the magnitude** (043 SC-001a) — how much the
  offload helped. A large win argues for investing in a dedicated loop; a small one argues the bottleneck
  is elsewhere.
- **Keep the seam clean meanwhile**: 043's action space and policy contract are vendor-neutral by
  construction (rate setpoint out; rates and accels back). Do not entangle INAV specifics into them.
- **Trigger**: a decisive 043 magnitude, plus the safety story for whatever would host the loop —
  INAV currently owns arming, failsafe and the pilot's override.
