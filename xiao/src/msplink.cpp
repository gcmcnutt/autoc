#include <main.h>
#include <autoc/eval/aircraft_state.h>
#include <autoc/eval/airspeed_estimator.h>
#include <embedded_pathgen_selector.h>
#include <autoc/eval/sensor_math.h>
#include <autoc/nn/nn_input_computation.h>
// 047 T005: retired FitnessComputer / EnvelopeState removed from Xiao;
// craft_observations.h writes boundary closure, ConeConstants stays header-only
// for M1 FileHeader provenance (FR-017, FR-021).
#include <autoc/eval/craft_observations.h>
#include <autoc/imu/inav_quat_convention.h>
#include <nn_program.h>
#include <flight_log.h>
#include <safety_guards.h>
#include <mbed.h>
#include <chrono>
#include <vector>
#include <cmath>
#include <algorithm>

MSP msp;

State state;

// NN Rabbit / Virtual-Target Control System
#ifdef AUTOC_MODE_TRACKER
static autoc::eval::PerceptionCarryState m2_carry;
static TrackerObservationRing m2_obs_ring;
static SituationalAwarenessState m2_sa_state;
static uint16_t m2_virtual_tick_idx = 0;
static int m2_active_slot = 0;
#else
static EmbeddedPathSelector path_generator;
static std::vector<Path> flight_path;
static Path gp_path_segment; // Current path segment for NN evaluator
#endif
static AircraftState aircraft_state;

// 047 T005: retired onboard FitnessComputer (step_score logged as 0.0f in v9).

// Test origin anchoring (captured at autoc enable; aircraft_state is expressed relative to this origin)
static gp_vec3 test_origin_offset(0.0f, 0.0f, 0.0f);
static bool test_origin_set = false;
// 046 Phase 5B: horizontal wind snapshot latch — snapshots INAV's running
// horizontal wind estimate ONLY on a LOITER (NAV_POSHOLD) -> AUTOC=Y edge,
// persists across subsequent spans, and resets to (0, 0, 0) only on disarm.
static autoc::eval::WindSnapshotLatch wind_snapshot_latch;

// 039 FR-001 / D5 — engage-scoped arena. Resolved in the span-activation
// path (below) from the codegen template + the engage point, BEFORE
// rabbit_active goes true; every NN eval reads it via nnActiveArena().
// Zero-initialized static until the first engage — never read before then
// (rabbit_active gates all consumers).
static autoc::eval::EngageArena engage_arena = {};

// Link-time contract with the generated NN code (039 D5): the consumer owns
// the active arena. Returns the current span's resolved virtual-frame arena.
const autoc::eval::FlightArena& nnActiveArena() { return engage_arena.virtual_arena; }

// Nav Control Timing and State
static unsigned long rabbit_start_time = 0;
static volatile bool rabbit_active = false;
static int current_path_index = 0;

// 039 US3 — binary flight-log span bookkeeping (flight_log_format.h).
static uint16_t span_id_counter = 0;     // flight-unique, reset at arm
static bool nn_warmup_tick = false;      // true for the first tick after engage (recurrent_reset marker)
// 047 T005: EnvelopeState / score_tangent_prev removed with FitnessComputer.

// 039 T019 — DWT cycle count of one unrolled NN eval; measured once per boot
// at the first eval (one number per firmware image), carried in every
// SpanSummary + reported on the console.
static uint32_t dwt_eval_cycles = 0;
constexpr gp_scalar XIAO_RABBIT_SPEED_MPS = kDefaultRabbitSpeedMps;  // 047 FR-009: shared nominal M1 speed (matches autoc.ini RabbitSpeedNominal)
static gp_scalar rabbit_odometer = 0.0f;             // Distance along path (meters)
static int selected_path_index = 0;  // Path selected from RC channel (0-5)
static bool servo_reset_required = false;

// 045 Safety Ladder guards (L2 reboot latch, L3 stale-MSP, L4 neutral/motor-off
// stop frames, L6 1 s control-loop stall watchdog).
static safety::EngageLatch reboot_engage_latch;
static safety::MspStalenessGuard msp_staleness_guard;
static safety::StopFrameSender stop_frame_sender;
static safety::ControlLoopStallWatchdog stall_watchdog;
static mbed::Ticker stall_watchdog_ticker;

static void stallWatchdogCheckISR()
{
  const uint32_t now_ms = millis();
  if (stall_watchdog.isStalled(now_ms))
  {
    faultGuardTriggerStallReset(stall_watchdog.last_tick_ms, now_ms);
  }
}

// MSP Control Output Caching and scheduling
static volatile int cached_roll_cmd = MSP_DEFAULT_CHANNEL_VALUE;
static volatile int cached_pitch_cmd = MSP_DEFAULT_CHANNEL_VALUE;
static volatile int cached_throttle_cmd = MSP_DEFAULT_CHANNEL_VALUE;
static volatile uint32_t cached_cmd_sequence = 0;
static volatile uint32_t cached_eval_start_us = 0;
static volatile uint32_t cached_eval_complete_us = 0;
// Re-entry guard — prevents overlapping MSP transactions if NN eval exceeds one loop tick.
// No ISR contention (ticker removed), but MSP fetch + NN eval could exceed 50ms.
static volatile bool mspBusLocked = false;

static constexpr gp_scalar GP_RAD_TO_DEG = static_cast<gp_scalar>(57.2957795f);
static constexpr gp_scalar GP_HALF_PI = static_cast<gp_scalar>(1.57079633f);
static constexpr gp_scalar GP_INV_1000 = static_cast<gp_scalar>(0.001f);

// Pipeline timing stats — measures fetch→eval→send per NN tick
struct PipelineStats {
  uint32_t samples;
  uint32_t fetchSumUs, fetchMinUs, fetchMaxUs;   // MSP fetch duration
  uint32_t evalSumUs, evalMinUs, evalMaxUs;       // NN eval duration
  uint32_t sendSumUs, sendMinUs, sendMaxUs;       // MSP send duration
  uint32_t totalSumUs, totalMinUs, totalMaxUs;    // fetch + eval + send
  uint32_t intervalSumUs, intervalMinUs, intervalMaxUs;  // tick-to-tick interval
  uint32_t intervalCount;
  uint32_t lastTickUs;  // for interval measurement

  void reset() {
    samples = intervalCount = 0;
    fetchSumUs = evalSumUs = sendSumUs = totalSumUs = intervalSumUs = 0;
    fetchMinUs = evalMinUs = sendMinUs = totalMinUs = intervalMinUs = UINT32_MAX;
    fetchMaxUs = evalMaxUs = sendMaxUs = totalMaxUs = intervalMaxUs = 0;
    lastTickUs = 0;
  }

  void recordTick(uint32_t fetchUs, uint32_t evalUs, uint32_t sendUs, uint32_t tickStartUs) {
    uint32_t total = fetchUs + evalUs + sendUs;
    samples++;
    fetchSumUs += fetchUs; fetchMinUs = std::min(fetchMinUs, fetchUs); fetchMaxUs = std::max(fetchMaxUs, fetchUs);
    evalSumUs += evalUs; evalMinUs = std::min(evalMinUs, evalUs); evalMaxUs = std::max(evalMaxUs, evalUs);
    sendSumUs += sendUs; sendMinUs = std::min(sendMinUs, sendUs); sendMaxUs = std::max(sendMaxUs, sendUs);
    totalSumUs += total; totalMinUs = std::min(totalMinUs, total); totalMaxUs = std::max(totalMaxUs, total);

    if (lastTickUs > 0 && tickStartUs > lastTickUs) {
      uint32_t interval = tickStartUs - lastTickUs;
      intervalSumUs += interval;
      intervalMinUs = std::min(intervalMinUs, interval);
      intervalMaxUs = std::max(intervalMaxUs, interval);
      intervalCount++;
    }
    lastTickUs = tickStartUs;
  }
};
static PipelineStats pipelineStats;

// Controller-loop cadence stats (struct declared in main.h).
// Populated by controllerUpdate() per tick; reset alongside pipelineStats
// at engage-span start; summarized in stopAutoc when the span ends.
LoopStats loopStats;

// Aircraft state tracking for position/velocity calculation
static gp_vec3 last_valid_position(0.0f, 0.0f, 0.0f);
static bool have_valid_position = false;
static bool was_system_armed = false;
// v3 flag-transition events: last states WRITTEN to the flight log (seeded
// right after kEventArm so transitions decode without prior context).
static bool logged_failsafe_state = false;
static bool logged_servo_state = false;

// Safety timeout for single test run (60 seconds max per run)
#define GP_MAX_SINGLE_RUN_MSEC (60 * 1000)
#define MSP_BUS_LOCK_TIMEOUT_USEC (MSP_REPLY_TIMEOUT_MSEC * 2000UL)

// Forward declarations for MSP scheduling helpers
static void printCandidateBanner();
static void updateCachedCommands(int roll, int pitch, int throttle, uint32_t evalStartUs);
static bool tryLockMspBusFromTask();
static bool lockMspBusBlockingFromTask();
static void releaseMspBusFromTask();
static bool performMspRequest(uint16_t command, void *buffer, size_t size);
static void performMspSendLocked();

static void resetPositionHistory()
{
  last_valid_position = gp_vec3(0.0f, 0.0f, 0.0f);
  have_valid_position = false;
}

// Console string for a DisengageReason (the enum is what goes into the
// v3 kEventDisengageReason record; the string is display-only).
static const char* disengageReasonStr(flightlog::DisengageReason reason)
{
  switch (reason)
  {
    case flightlog::kReasonServoSwitch: return "servo switch";
    case flightlog::kReasonFailsafe: return "failsafe";
    case flightlog::kReasonDisarmed: return "disarmed";
    case flightlog::kReasonTimeout: return "timeout";
    case flightlog::kReasonPathComplete: return "path complete";
    case flightlog::kReasonMspStateFailure: return "MSP autoc state failure";
    case flightlog::kReasonMissingLocalState: return "missing local state";
    case flightlog::kReasonAutocCancelled: return "autoc cancelled";
    case flightlog::kReasonNnOutputInvalid: return "NN output invalid";
    case flightlog::kReasonMspStale: return "MSP stale";
    default: return "unknown";
  }
}

static void stopAutoc(flightlog::DisengageReason reason, bool requireServoReset)
{
  bool wasAutoc = state.autoc_enabled;
  bool wasRabbit = rabbit_active;
  bool latchBefore = servo_reset_required;
  state.autoc_enabled = false;
  rabbit_active = false;
  stall_watchdog.onDisengage();
  msp_staleness_guard.reset();
  test_origin_set = false;
  test_origin_offset = gp_vec3(0.0f, 0.0f, 0.0f);
  // Note: wind_snapshot_latch is intentionally NOT cleared on span disengage
  // so a LOITER->AUTOC snapshot persists across Span 2/3 until disarm.
  state.autoc_countdown = 0;
  resetPositionHistory();
  analogWrite(GREEN_PIN, 255);

  if (wasAutoc || wasRabbit)
  {
    // 045 L4: send explicit neutral zero-rate + motor-off frames for >= 3 ticks
    // (4 ticks = 200 ms @ 20 Hz) before going quiet, so INAV holds zero-rate /
    // motorstop_on_low instead of the last rate & throttle command.
    cached_roll_cmd = safety::StopFrameSender::kNeutralPwm;
    cached_pitch_cmd = safety::StopFrameSender::kNeutralPwm;
    cached_throttle_cmd = safety::StopFrameSender::kMotorOffPwm;
    stop_frame_sender.trigger();
  }

  if (requireServoReset)
  {
    servo_reset_required = true;
  }

  if (wasAutoc || wasRabbit || (requireServoReset && !latchBefore))
  {
    logPrint(INFO, "Nav Control: Autoc disabled (%s) - pilot has control",
             disengageReasonStr(reason));
  }

  if (wasRabbit)
  {
    // 039 US3 — span-summary record: loopStats + MSP pipeline stats into the
    // binary log (the latency memo's flight-side numbers, FR-011/FR-014 —
    // the console lines below are event-class, once per span).
    {
      flightlog::SpanSummary ss;
      memset(&ss, 0, sizeof(ss));
      ss.timestamp_ms = millis();
      ss.span_id = span_id_counter;
      ss.ticks = loopStats.ticks;
      ss.overruns = loopStats.overruns;
      ss.resyncs = loopStats.resyncs;
      ss.max_late_ms = loopStats.maxLateMs;
      ss.total_late_ms = loopStats.totalLateMs;
      ss.samples = pipelineStats.samples;
      if (pipelineStats.samples > 0) {
        ss.fetch_min_us = pipelineStats.fetchMinUs;
        ss.fetch_avg_us = pipelineStats.fetchSumUs / pipelineStats.samples;
        ss.fetch_max_us = pipelineStats.fetchMaxUs;
        ss.eval_min_us = pipelineStats.evalMinUs;
        ss.eval_avg_us = pipelineStats.evalSumUs / pipelineStats.samples;
        ss.eval_max_us = pipelineStats.evalMaxUs;
        ss.send_min_us = pipelineStats.sendMinUs;
        ss.send_avg_us = pipelineStats.sendSumUs / pipelineStats.samples;
        ss.send_max_us = pipelineStats.sendMaxUs;
        ss.total_min_us = pipelineStats.totalMinUs;
        ss.total_avg_us = pipelineStats.totalSumUs / pipelineStats.samples;
        ss.total_max_us = pipelineStats.totalMaxUs;
      }
      if (pipelineStats.intervalCount > 0) {
        ss.interval_min_us = pipelineStats.intervalMinUs;
        ss.interval_avg_us = pipelineStats.intervalSumUs / pipelineStats.intervalCount;
        ss.interval_max_us = pipelineStats.intervalMaxUs;
      }
      ss.dwt_eval_cycles = dwt_eval_cycles;
      flightLogSpanSummary(ss);
      flightLogEvent(flightlog::kEventDisengage, span_id_counter);
      // v3: why the span ended + an INAV clock anchor at the boundary
      flightLogEvent(flightlog::kEventDisengageReason, reason);
      flightLogEvent(flightlog::kEventInavClock, (uint32_t)state.inavSampleTimeMsec);
    }

    // Log pipeline timing stats
    if (pipelineStats.samples > 0) {
      gp_scalar n = static_cast<gp_scalar>(pipelineStats.samples);
      logPrint(INFO, "MSP pipeline: samples=%u fetch=%.1f/%.1f/%.1fms eval=%.1f/%.1f/%.1fms send=%.1f/%.1f/%.1fms total=%.1f/%.1f/%.1fms",
        pipelineStats.samples,
        pipelineStats.fetchMinUs*GP_INV_1000, (pipelineStats.fetchSumUs/n)*GP_INV_1000, pipelineStats.fetchMaxUs*GP_INV_1000,
        pipelineStats.evalMinUs*GP_INV_1000, (pipelineStats.evalSumUs/n)*GP_INV_1000, pipelineStats.evalMaxUs*GP_INV_1000,
        pipelineStats.sendMinUs*GP_INV_1000, (pipelineStats.sendSumUs/n)*GP_INV_1000, pipelineStats.sendMaxUs*GP_INV_1000,
        pipelineStats.totalMinUs*GP_INV_1000, (pipelineStats.totalSumUs/n)*GP_INV_1000, pipelineStats.totalMaxUs*GP_INV_1000);
      if (pipelineStats.intervalCount > 0) {
        gp_scalar ni = static_cast<gp_scalar>(pipelineStats.intervalCount);
        logPrint(INFO, "MSP interval: avg=%.1fms min=%.1fms max=%.1fms",
          (pipelineStats.intervalSumUs/ni)*GP_INV_1000,
          pipelineStats.intervalMinUs*GP_INV_1000,
          pipelineStats.intervalMaxUs*GP_INV_1000);
      }
    }
    // Controller loop cadence — ERROR level if any tick overran the
    // MSP_LOOP_INTERVAL_MSEC budget during this engage span, INFO otherwise.
    if (loopStats.ticks > 0) {
      LogLevel ctlLevel = (loopStats.overruns > 0) ? ERROR : INFO;
      float avgLate = (float)loopStats.totalLateMs / (float)loopStats.ticks;
      logPrint(ctlLevel,
        "ctl loop: ticks=%u overruns=%u resyncs=%u maxLate=%ums avgLate=%.2fms",
        loopStats.ticks, loopStats.overruns, loopStats.resyncs,
        loopStats.maxLateMs, avgLate);
    }
    // Logging health for the bench review (FR-008): drops must be visible.
    if (flightLogTicksDropped() > 0) {
      logPrint(WARNING, "flight log: %lu ticks logged, %lu DROPPED under buffer pressure",
               (unsigned long)flightLogTicksLogged(), (unsigned long)flightLogTicksDropped());
    }
  }
}

static gp_vec3 neuVectorToNedMeters(const int32_t vec_cm[3])
{
  const gp_scalar inv100 = static_cast<gp_scalar>(0.01f);
  gp_scalar north = static_cast<gp_scalar>(vec_cm[0]) * inv100;
  gp_scalar east = static_cast<gp_scalar>(vec_cm[1]) * inv100;
  gp_scalar down = -static_cast<gp_scalar>(vec_cm[2]) * inv100;
  return gp_vec3(north, east, down);
}

// INAV quaternion (q_{NWU<-FLU}) → aerospace body→world quaternion (q_{NED<-FRD}).
// Delegates to autoc::imu::inavQuatToAerospaceEB().
//
// Conjugation by i = (0, 1, 0, 0) (proper 180° X-axis rotation in SO(3)) maps
// both NWU→NED and FLU→FRD, giving (w, x, -y, -z). Preserves Hamilton
// composition and satisfies dq'/dt = 0.5·q'⊗ω_FRD with (p, -q, -r).
// See include/autoc/imu/inav_quat_convention.h and docs/COORDINATE_CONVENTIONS.md.
//
// Kept as a thin wrapper (not inlined at call sites) so grep still finds
// "neuQuaternionToNed" as the boundary.
static gp_quat neuQuaternionToNed(const float q[4])
{
  return autoc::imu::inavQuatToAerospaceEB(q);
}

// Pipeline timing points (set during mspUpdateState, read during mspSetControls)
static uint32_t pipeTickStartUs = 0;
static uint32_t pipeFetchEndUs = 0;
static uint32_t pipeEvalEndUs = 0;

// 039 FR-014 (operator 2026-07-11): 1 Hz console heartbeat carrying the old
// per-tick "Nav State:" content — the base diagnostic to watch on the bench.
// Called from BOTH the healthy path and the MSP-fetch-failure path (mspOK=N,
// last-known state) so the console is never silent while the loop runs.
// pathIdx = -1 when the selector could not be sampled this cycle.
static void consoleHeartbeat(bool hasServoActivation, int pathIdx)
{
  static unsigned long last_heartbeat_ms = 0;
  unsigned long now_ms = millis();
  if (now_ms - last_heartbeat_ms < 1000)
  {
    return;
  }
  last_heartbeat_ms = now_ms;

  gp_vec3 pos_raw = have_valid_position ? last_valid_position : gp_vec3::Zero();
  gp_vec3 pos_rel = aircraft_state.getPosition();
  gp_vec3 vel = aircraft_state.getVelocity();
  gp_quat q = aircraft_state.getOrientation();
  if (q.norm() > 0.0f)
  {
    q.normalize();
  }
  gp_vec3 gyro = aircraft_state.getGyroRates();  // aerospace convention (rad/s)
  // 041 P5-3 — specific force in body FRD g, exactly as the NN carrier holds it
  // (UNSCALED; kAccelScale_g is applied at the slot write). |a| is the bench
  // sanity check: ~1.00 at rest on a table, whatever the attitude.
  gp_vec3 accel = aircraft_state.getSpecificForceG();
  // 046 Layout v5 — craft diagnostics (SCORE_GRAD_* retired).
  gp_scalar es = aircraft_state.getSpecificEnergy();
  gp_scalar bclr = aircraft_state.getBoundaryClosureRate();
  char chan[48];
  if (state.autoc_enabled) {
    snprintf(chan, sizeof(chan), "Es=%.1f bClR=%.2f",
             (double)es, (double)bclr);
  } else {
    snprintf(chan, sizeof(chan), "Es=-- bClR=--");
  }
  logPrint(INFO,
           "hb: mspOK=%s pos_raw=[%.2f,%.2f,%.2f] pos=[%.2f,%.2f,%.2f] vel=[%.2f,%.2f,%.2f] quat=[%.3f,%.3f,%.3f,%.3f] gyro=[%.2f,%.2f,%.2f] accel=[%.2f,%.2f,%.2f] |a|=%.2f %s armed=%s fs=%s rxOK=%s ovr=%s nav=%s%s fsPh=%u servo=%s autoc=%s rabbit=%s path=%d span=%u ticks=%lu drops=%lu",
           state.autoc_state_valid ? "Y" : "N",
           pos_raw.x(), pos_raw.y(), pos_raw.z(),
           pos_rel.x(), pos_rel.y(), pos_rel.z(),
           vel.x(), vel.y(), vel.z(),
           q.w(), q.x(), q.y(), q.z(),
           gyro.x(), gyro.y(), gyro.z(),
           accel.x(), accel.y(), accel.z(), accel.norm(),
           chan,
           state.isArmed() ? "Y" : "N",
           state.isFailsafe() ? "Y" : "N",
           state.isRxLinkOk() ? "Y" : "N",
           state.isMspOverride() ? "Y" : "N",
           state.isNavPosXyValid() ? "X" : "-",
           state.isNavPosZValid() ? "Z" : "-",
           (unsigned)state.failsafePhase(),
           hasServoActivation ? "Y" : "N",
           state.autoc_enabled ? "Y" : "N",
           rabbit_active ? "Y" : "N",
           pathIdx,
           (unsigned)span_id_counter,
           (unsigned long)flightLogTicksLogged(),
           (unsigned long)flightLogTicksDropped());
}

static void mspUpdateNavControl()
{
  // Check for disarm or failsafe conditions before NN control
  // Only check if we're currently enabled to avoid repeat logging
  if (state.autoc_enabled && rabbit_active)
  {
    bool isArmed = state.isArmed();
    bool isFailsafe = state.isFailsafe();

    if (!isArmed || isFailsafe)
    {
      unsigned long test_run_duration = millis() - rabbit_start_time;
      if (isFailsafe)
      {
        logPrint(INFO, "Nav Control: INAV failsafe activated (%.1fs) - disabling autoc", test_run_duration * GP_INV_1000);
      }
      else
      {
        logPrint(INFO, "Nav Control: Aircraft disarmed (%.1fs) - disabling autoc", test_run_duration * GP_INV_1000);
      }
      stopAutoc(isFailsafe ? flightlog::kReasonFailsafe : flightlog::kReasonDisarmed, true);
      return;
    }
  }

  // NN rabbit path following control - only if autoc is still enabled
  if (!state.autoc_enabled || !rabbit_active)
  {
    return; // Exit early if NN control has been disabled
  }

  // Proceed with NN control
  unsigned long current_time = millis();
  unsigned long elapsed_msec = current_time - rabbit_start_time;

  // Check termination conditions BEFORE mode-specific lookup (045 L3).
  if (elapsed_msec > GP_MAX_SINGLE_RUN_MSEC)
  {
    logPrint(INFO, "Nav Control: Test run timeout (%.1fs) - stopping autoc", elapsed_msec * GP_INV_1000);
    stopAutoc(flightlog::kReasonTimeout, true);
    return;
  }

  // 045 L3: stale-MSP guard — INAV's microsecond clock must advance between ticks
  if (msp_staleness_guard.update(state.autoc_state.timestamp_us))
  {
    logPrint(ERROR, "Nav Control: INAV timestamp_us stalled at %lu us - disabling autoc",
             (unsigned long)state.autoc_state.timestamp_us);
    stopAutoc(flightlog::kReasonMspStale, true);
    return;
  }

#ifdef AUTOC_MODE_TRACKER
  const autoc::eval::EmbeddedVirtualTarget& vtarget = generatedM2VirtualTargets[m2_active_slot];
  if (vtarget.samples == nullptr || m2_virtual_tick_idx >= vtarget.sample_count)
  {
    logPrint(INFO, "Nav Control: Virtual target trajectory complete (slot=%d scenario=%d ticks=%u %.1fs) - stopping autoc",
             m2_active_slot, (int)vtarget.source_scenario_index,
             (unsigned)m2_virtual_tick_idx, elapsed_msec * GP_INV_1000);
    stopAutoc(flightlog::kReasonPathComplete, true);
    return;
  }

  aircraft_state.setSimTimeMsec(elapsed_msec);
  uint32_t eval_start_us = micros();

  // Unpack recorded M1 virtual target pose (exact virtual NED frame)
  const SourceTickSample target = autoc::eval::unpackTargetSample(
      vtarget.samples[m2_virtual_tick_idx], static_cast<double>(elapsed_msec));
  const autoc::eval::TickRuleConfig& rule_cfg = generatedNNProgramTickRuleConfig();

  // Project beacons via shared PERFECT synthetic camera + advance perception state
  const autoc::eval::PerceptionTickResult tick_res = autoc::eval::projectPerceptionTick(
      aircraft_state, aircraft_state.getOrientation(), target, rule_cfg, m2_carry);
  m2_obs_ring.push(tick_res.record);
  TrackerHistoryWindow history = {};
  m2_obs_ring.materialize(history);
  autoc::eval::advanceSituationalAwareness(history, m2_sa_state);

  // Shared craft observations + craft history ring (matching crrcsim_tracker_helper.cpp)
  autoc::eval::writeCraftObservations(aircraft_state, nnActiveArena());
  aircraft_state.setRabbitPosition(target.position);
  aircraft_state.recordCraftHistory(aircraft_state.craftSampleNow());

  TrackerInputs tracker_inputs = {};
  gather_tracker_inputs(aircraft_state, history, nnActiveArena(),
                        static_cast<float>(rule_cfg.cep_gate_threshold),
                        m2_sa_state, tracker_inputs);

  if (dwt_eval_cycles == 0) {
    uint32_t c0 = DWT->CYCCNT;
    generatedNNProgramM2(aircraft_state, tracker_inputs);
    dwt_eval_cycles = DWT->CYCCNT - c0;
    logPrint(INFO, "NN M2 eval cost: %lu cycles (%.1f us @64MHz, forward, unrolled)",
             (unsigned long)dwt_eval_cycles, dwt_eval_cycles / 64.0f);
  } else {
    generatedNNProgramM2(aircraft_state, tracker_inputs);
  }

  // 045 L3: validate M2 NN inputs (70) and outputs (3)
  const float* in = reinterpret_cast<const float*>(&aircraft_state.getTrackerInputs());
  const float* out = aircraft_state.getNNOutputs();
  const float pitch_out = static_cast<float>(aircraft_state.getPitchCommand());
  const float roll_out = static_cast<float>(aircraft_state.getRollCommand());
  const float throttle_out = static_cast<float>(aircraft_state.getThrottleCommand());
  if (!safety::nnInputsValid(in, flightlog::kNumInputs) ||
      !safety::nnOutputsValid(pitch_out, roll_out, throttle_out))
  {
    logPrint(ERROR,
             "*** L3 SAFETY: Non-finite or out-of-range M2 NN I/O (out=[%.3f,%.3f,%.3f]) - disabling autoc",
             (double)pitch_out, (double)roll_out, (double)throttle_out);
    stopAutoc(flightlog::kReasonNnOutputInvalid, true);
    return;
  }

  // 047 FR-024: non-terminating virtual hull contact diagnostic flag (bit 25)
  uint32_t tick_status_flags = state.statusFlags();
  const gp_scalar target_range = (target.position - aircraft_state.getPosition()).norm();
  if (target_range < generatedNNProgramCrashHullRadiusM())
  {
    tick_status_flags |= flightlog::kStatusVirtualHullContact;
  }

  int roll_cmd = convertRollToMSPChannel(aircraft_state.getRollCommand());
  int pitch_cmd = convertPitchToMSPChannel(aircraft_state.getPitchCommand());
  int throttle_cmd = convertThrottleToMSPChannel(aircraft_state.getThrottleCommand());
  updateCachedCommands(roll_cmd, pitch_cmd, throttle_cmd, eval_start_us);
  pipeEvalEndUs = micros();

  const uint16_t rc_sent[3] = {(uint16_t)roll_cmd, (uint16_t)pitch_cmd,
                               (uint16_t)throttle_cmd};
  const gp_vec3 craft_pos = aircraft_state.getPosition();
  const gp_vec3 craft_vel = aircraft_state.getVelocity();
  const float pos_t[3] = {(float)craft_pos.x(), (float)craft_pos.y(), (float)craft_pos.z()};
  const float vel_t[3] = {(float)craft_vel.x(), (float)craft_vel.y(), (float)craft_vel.z()};
  const float rabbit_t[3] = {(float)target.position.x(), (float)target.position.y(), (float)target.position.z()};
  const float target_q[4] = {(float)target.orientation.w(), (float)target.orientation.x(),
                             (float)target.orientation.y(), (float)target.orientation.z()};
  flightLogTick(current_time, in, out, pos_t, vel_t, rabbit_t, nn_warmup_tick,
                (int8_t)selected_path_index, rc_sent,
                state.autoc_state_valid, /*step_score=*/0.0f,
                state.autoc_state.timestamp_us, tick_status_flags, target_q);
  m2_virtual_tick_idx++;
  nn_warmup_tick = false;
  stall_watchdog.markTick(millis());
#else
  if (flight_path.empty())
  {
    logPrint(WARNING, "Nav Control: Empty flight path while engaged - stopping rabbit");
    stopAutoc(flightlog::kReasonPathComplete, true);
    return;
  }

  // Advance rabbit odometer each tick
  gp_scalar dt_sec = static_cast<gp_scalar>(SIM_TIME_STEP_MSEC) / 1000.0f;
  rabbit_odometer += XIAO_RABBIT_SPEED_MPS * dt_sec;

  // Find current path segment based on rabbit odometer
  current_path_index = getRabbitPathIndex(elapsed_msec);

  // End of path check
  if (current_path_index >= (int)flight_path.size() - 1)
  {
    logPrint(INFO, "Nav Control: End of path reached (%.1fs) - stopping rabbit", elapsed_msec * GP_INV_1000);
    stopAutoc(flightlog::kReasonPathComplete, true);
    return;
  }

  // NN evaluation - calculate new commands
  if (current_path_index < (int)flight_path.size())
  {
    gp_path_segment = flight_path[current_path_index];

    // Set current path index and elapsed time for NN evaluation
    aircraft_state.setThisPathIndex(current_path_index);
    aircraft_state.setSimTimeMsec(elapsed_msec);
    aircraft_state.setRabbitOdometer(rabbit_odometer);
    aircraft_state.setRabbitSpeed(XIAO_RABBIT_SPEED_MPS);

    // Full path provider for interpolation and forecast lookahead
    VectorPathProvider pathProvider(flight_path, aircraft_state.getThisPathIndex());
    uint32_t eval_start_us = micros();

    // Direction cosines: compute target unit vector in body frame (023)
    // Same pattern as minisim.cc and crrcsim inputdev_autoc.cpp
    gp_vec3 targetPos = getInterpolatedTargetPosition(
        pathProvider, rabbit_odometer, 0.0f);
    gp_vec3 craftToTarget = targetPos - aircraft_state.getPosition();
    gp_vec3 target_local = aircraft_state.getOrientation().inverse() * craftToTarget;
    float dist_now = static_cast<float>(target_local.norm());

    // Shared craft observations (boundary closure, dist-to-boundary).
    autoc::eval::writeCraftObservations(aircraft_state, nnActiveArena());

    // Path tangent for singularity fallback (dist < 1e-4m)
    gp_vec3 posAhead = getInterpolatedTargetPosition(pathProvider, rabbit_odometer, 0.5f);
    gp_vec3 tangent = posAhead - targetPos;
    double tn = tangent.norm();
    gp_vec3 tangent_body = (tn > 1e-6)
        ? aircraft_state.getOrientation().inverse() * (tangent / tn)
        : gp_vec3::UnitX();

    gp_vec3 dir = computeTargetDir(target_local, dist_now, tangent_body);

    // Record direction cosines to temporal history before NN evaluation
    aircraft_state.setRabbitPosition(targetPos);
    aircraft_state.recordErrorHistory(dir, dist_now, millis(),
                                      aircraft_state.craftSampleNow());  // 044 FR-002

    // Run NN: gathers inputs, forward pass, sets pitch/roll/throttle commands.
    if (dwt_eval_cycles == 0) {
      uint32_t c0 = DWT->CYCCNT;
      generatedNNProgram(pathProvider, aircraft_state, 0.0f);
      dwt_eval_cycles = DWT->CYCCNT - c0;
      logPrint(INFO, "NN eval cost: %lu cycles (%.1f us @64MHz, gather+forward, unrolled)",
               (unsigned long)dwt_eval_cycles, dwt_eval_cycles / 64.0f);
    } else {
      generatedNNProgram(pathProvider, aircraft_state, 0.0f);
    }

    // 045 L3: validate NN inputs and outputs
    const float* in = reinterpret_cast<const float*>(&aircraft_state.getNNInputs());
    const float* out = aircraft_state.getNNOutputs();
    const float pitch_out = static_cast<float>(aircraft_state.getPitchCommand());
    const float roll_out = static_cast<float>(aircraft_state.getRollCommand());
    const float throttle_out = static_cast<float>(aircraft_state.getThrottleCommand());
    if (!safety::nnInputsValid(in, flightlog::kNumInputs) ||
        !safety::nnOutputsValid(pitch_out, roll_out, throttle_out))
    {
      logPrint(ERROR,
               "*** L3 SAFETY: Non-finite or out-of-range NN I/O (out=[%.3f,%.3f,%.3f]) - disabling autoc",
               (double)pitch_out, (double)roll_out, (double)throttle_out);
      stopAutoc(flightlog::kReasonNnOutputInvalid, true);
      return;
    }

    // Convert NN-controlled aircraft commands to MSP RC values and cache them
    int roll_cmd = convertRollToMSPChannel(aircraft_state.getRollCommand());
    int pitch_cmd = convertPitchToMSPChannel(aircraft_state.getPitchCommand());
    int throttle_cmd = convertThrottleToMSPChannel(aircraft_state.getThrottleCommand());
    updateCachedCommands(roll_cmd, pitch_cmd, throttle_cmd, eval_start_us);
    pipeEvalEndUs = micros();

    const uint16_t rc_sent[3] = {(uint16_t)roll_cmd, (uint16_t)pitch_cmd,
                                 (uint16_t)throttle_cmd};
    const gp_vec3 craft_pos = aircraft_state.getPosition();
    const gp_vec3 craft_vel = aircraft_state.getVelocity();
    const float pos_t[3] = {(float)craft_pos.x(), (float)craft_pos.y(), (float)craft_pos.z()};
    const float vel_t[3] = {(float)craft_vel.x(), (float)craft_vel.y(), (float)craft_vel.z()};
    const float rabbit_t[3] = {(float)targetPos.x(), (float)targetPos.y(), (float)targetPos.z()};
    flightLogTick(current_time, in, out, pos_t, vel_t, rabbit_t, nn_warmup_tick,
                  (int8_t)selected_path_index, rc_sent,
                  state.autoc_state_valid, /*step_score=*/0.0f,
                  state.autoc_state.timestamp_us, state.statusFlags());
    nn_warmup_tick = false;
    stall_watchdog.markTick(millis());
  }
#endif
}

// 039 candidate identity banner (FR-002 item 1)
static void printCandidateBanner()
{
  const autoc::eval::FlightArena& tpl = generatedNNProgramArenaTemplate();
  logPrint(INFO,
           "NN candidate: mode=%s topology=%s inputs=%d weights=%d weight_id=%02x%02x%02x%02x%02x%02x%02x%02x firmware_id=%02x%02x%02x%02x%02x%02x%02x%02x arenaTemplate=[R=%.0f F=%.0f C=%.0f]",
#ifdef AUTOC_MODE_TRACKER
           "M2_SIM",
#else
           "M1_PATHGEN",
#endif
           generatedNNTopologyString, generatedNNInputCount, generatedNNWeightCount,
           generatedNNWeightId[0], generatedNNWeightId[1], generatedNNWeightId[2],
           generatedNNWeightId[3], generatedNNWeightId[4], generatedNNWeightId[5],
           generatedNNWeightId[6], generatedNNWeightId[7],
           generatedNNFirmwareId[0], generatedNNFirmwareId[1], generatedNNFirmwareId[2],
           generatedNNFirmwareId[3], generatedNNFirmwareId[4], generatedNNFirmwareId[5],
           generatedNNFirmwareId[6], generatedNNFirmwareId[7],
           tpl.radius_m, tpl.floor_agl_m, tpl.ceiling_agl_m);
#ifdef AUTOC_MODE_TRACKER
  logPrint(INFO,
           "M2 library: id=%02x%02x%02x%02x%02x%02x%02x%02x slots=[%d,%d,%d,%d,%d,%d] hullR=%.2fm src=%s",
           generatedM2SourceLibraryId[0], generatedM2SourceLibraryId[1],
           generatedM2SourceLibraryId[2], generatedM2SourceLibraryId[3],
           generatedM2SourceLibraryId[4], generatedM2SourceLibraryId[5],
           generatedM2SourceLibraryId[6], generatedM2SourceLibraryId[7],
           (int)generatedM2VirtualTargets[0].source_scenario_index,
           (int)generatedM2VirtualTargets[1].source_scenario_index,
           (int)generatedM2VirtualTargets[2].source_scenario_index,
           (int)generatedM2VirtualTargets[3].source_scenario_index,
           (int)generatedM2VirtualTargets[4].source_scenario_index,
           (int)generatedM2VirtualTargets[5].source_scenario_index,
           (double)generatedNNProgramCrashHullRadiusM(),
           generatedM2SourceRunKey);
#endif
}

// 047 FR-019 — shared engage-origin anchoring helper invoked identically by
// both M1 (pathgen) and M2 (virtual-target tracker) on every AUTOC engage edge.
static uint8_t anchorEngageOrigin()
{
  test_origin_offset = neuVectorToNedMeters(state.autoc_state.pos);
  test_origin_set = true;

  const bool isPosholdNow = (state.autoc_state.status_flags & AUTOC_STATUS_NAV_POSHOLD) != 0;
  const bool windValid = (state.autoc_state.status_flags & AUTOC_STATUS_WIND_VALID) != 0;
  const bool windUpdatedThisSpan = wind_snapshot_latch.onAutocEngage(
      isPosholdNow, windValid,
      static_cast<gp_scalar>(state.autoc_state.est_wind_x_cms) * static_cast<gp_scalar>(0.01f),
      static_cast<gp_scalar>(state.autoc_state.est_wind_y_cms) * static_cast<gp_scalar>(0.01f));
  const uint8_t windSnapFlags =
      (wind_snapshot_latch.hasLatchedSnapshot ? flightlog::kWindSnapLatched : 0u) |
      (windUpdatedThisSpan                    ? flightlog::kWindSnapFreshThisSpan : 0u) |
      (windValid                              ? flightlog::kWindSnapInavValid : 0u);
  logPrint(INFO, "Wind snapshot (%s): N=%.2f E=%.2f m/s (poshold=%d valid=%d flags=0x%02x)",
           windUpdatedThisSpan ? "latched on LOITER->AUTOC" : "kept",
           (double)wind_snapshot_latch.snapshotNedMps.x(),
           (double)wind_snapshot_latch.snapshotNedMps.y(),
           isPosholdNow ? 1 : 0, windValid ? 1 : 0, (unsigned)windSnapFlags);

  engage_arena = autoc::eval::resolveEngageArena(
      generatedNNProgramArenaTemplate(), test_origin_offset);
  logPrint(INFO,
           "Engage: arena origin NED=[%.2f,%.2f,%.2f] floorZ=%.1f ceilZ=%.1f up=%.1f down=%.1f - NN state reset",
           engage_arena.origin_ned.x(), engage_arena.origin_ned.y(),
           engage_arena.origin_ned.z(), engage_arena.floor_z_ned,
           engage_arena.ceiling_z_ned, engage_arena.up_m, engage_arena.down_m);
  return windSnapFlags;
}

void msplinkSetup()
{
  // Initialize MSPLink input serial1 port
  Serial1.begin(115200);
  msp.begin(Serial1, MSP_REPLY_TIMEOUT_MSEC);
  logPrint(INFO, "MSPLink Reader Started");

  printCandidateBanner();

  // set 'valid' values for now
  for (int i = 0; i < MSP_MAX_SUPPORTED_CHANNELS; i++)
  {
    state.command_buffer.channel[i] = MSP_DEFAULT_CHANNEL_VALUE;
  }
  // Safe non-neutral defaults: throttle off (CH3=1000) and NAV POSHOLD/RTH OFF
  // (CH8=1000; 1500 sits inside POSHOLD 1300-1700 under msp_override_channels=175).
  state.command_buffer.channel[2] = safety::StopFrameSender::kMotorOffPwm;
  state.command_buffer.channel[7] = 1000;

  // No ticker — single 20Hz loop in controllerUpdate() handles sends
  pipelineStats.reset();
  loopStats.reset();

  // 039 T019 — enable the DWT cycle counter for the one-shot NN eval cost
  // measurement (037 eval-cycle-harness design: DWT->CYCCNT, Cortex-M4).
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  // 045 L6 — 1 s control-loop stall watchdog checked every 100 ms by mbed Ticker.
  // Only trips while engaged (stall_watchdog.engaged == true); writes a .noinit
  // breadcrumb and calls NVIC_SystemReset() so L2 blocks re-engagement.
  stall_watchdog_ticker.attach(stallWatchdogCheckISR, std::chrono::milliseconds(100));
}

void mspUpdateState()
{
  pipeTickStartUs = micros();
  state.resetState();
  state.setAsOfMsec(millis());

  // Single consolidated MSP call: nav + status + rc
  state.autoc_state_valid = performMspRequest(MSP2_AUTOC_STATE, &state.autoc_state, sizeof(state.autoc_state));
  if (state.autoc_state_valid && state.autoc_state.layout_version != MSP_AUTOC_STATE_VERSION)
  {
    static unsigned long last_ver_err_ms = 0;
    unsigned long now_ver_ms = millis();
    if (now_ver_ms - last_ver_err_ms >= 1000)
    {
      logPrint(ERROR,
               "*** MSP2_AUTOC_STATE layout_version=%u, expected %u — INAV/Xiao firmware mismatch! Refusing state.",
               (unsigned)state.autoc_state.layout_version, (unsigned)MSP_AUTOC_STATE_VERSION);
      last_ver_err_ms = now_ver_ms;
    }
    state.autoc_state_valid = false;
  }
  if (state.autoc_state_valid)
  {
    state.inavSampleTimeMsec = state.autoc_state.timestamp_us / 1000;
  }
  if (!state.autoc_state_valid)
  {
    if (state.autoc_enabled || rabbit_active)
    {
      stopAutoc(flightlog::kReasonMspStateFailure, true);
    }
    flightLogEvent(flightlog::kEventFetchTimeout, 1);
    // Rate-limit the console error to 1 Hz (at divisor=1 this path fires at
    // 20 Hz when INAV is absent — e.g. bench without the FC powered).
    {
      static unsigned long last_fetch_err_ms = 0;
      static uint32_t fetch_errs_suppressed = 0;
      unsigned long now_err_ms = millis();
      if (now_err_ms - last_fetch_err_ms >= 1000)
      {
        logPrint(ERROR, "*** CRITICAL: Failed to get MSP2_AUTOC_STATE (%lu more suppressed) - aborting MSP update cycle",
                 (unsigned long)fetch_errs_suppressed);
        last_fetch_err_ms = now_err_ms;
        fetch_errs_suppressed = 0;
      }
      else
      {
        fetch_errs_suppressed++;
      }
    }
    consoleHeartbeat(false, -1);
    return;
  }

  // Sample path selector channel every cycle (for pre-flight validation and GP State logging)
  int pathSelectorRcValue = state.rcChannel(MSP_PATH_SELECT_CHANNEL);
  // Map 1000-2000 → 0-5 (6-position switch)
  int clamped = constrain(pathSelectorRcValue, 1000, 2000);
  int pathSelectorIndex = min(5, (clamped - 1000) * 6 / 1001);

  bool isArmed = state.isArmed();
  // 045 L2: if the very first valid state after Xiao boot reports ARMED, this
  // was an in-flight reboot — block engagement unconditionally until a disarm
  // is seen, regardless of RC9.
  const bool wasRebootBlocked = reboot_engage_latch.isBlocked();
  reboot_engage_latch.observe(isArmed);
  if (reboot_engage_latch.just_tripped)
  {
    logPrint(ERROR,
             "*** L2 SAFETY: Xiao booted while FC ARMED (resetreas=%08lx) — autoc engage BLOCKED until disarm -> arm cycle ***",
             (unsigned long)faultGuardResetReason());
  }
  else if (wasRebootBlocked && !reboot_engage_latch.isBlocked())
  {
    logPrint(INFO, "L2 SAFETY: Disarm observed after reboot — autoc engage allowed on next arm");
  }
  if (isArmed)
  {
    analogWrite(BLUE_PIN, 0);
  }
  else
  {
    analogWrite(BLUE_PIN, 255);
  }

  // Manage flash logging and BLE state based on arm transitions
  if (isArmed != was_system_armed)
  {
    if (isArmed)
    {
      blueToothSetEnabled(false);
      if (!flashLoggerBeginFlight())
      {
        logPrint(ERROR, "Flash logger failed to start new flight on arm");
      }
      else
      {
        // 039 US3: FileHeader opens the flight file (identity + scale table);
        // span ids restart per flight.
        span_id_counter = 0;
        // 043 v5 — the log carries the cone it was scored against, from the
        // constants nn2cpp BAKED IN, so a replay never depends on the live ini.
        const autoc::eval::ConeConstants& hdrCone = generatedNNProgramConeConstants();
        const flightlog::ConeConstantsLog coneLog{
            (float)hdrCone.distScaleBehind, (float)hdrCone.distScaleAhead,
            (float)hdrCone.coneAngleDeg, (float)hdrCone.streakThreshold,
            (float)hdrCone.streakRampSec, (float)hdrCone.streakMultiplierMax};
        flightLogBeginFile(generatedNNFirmwareId, generatedNNWeightId,
                           generatedNNProgramSource, MSP_LOOP_INTERVAL_MSEC,
                           coneLog);
        flightLogEvent(flightlog::kEventArm, flashLoggerGetCurrentFlightNumber());
        if (reboot_engage_latch.isBlocked())
        {
          flightLogEvent(flightlog::kEventRebootBlocked, faultGuardResetReason());
        }
        // v3 arm→disarm self-containment: INAV clock anchor pair + initial
        // failsafe/servo states (transitions are logged as they happen).
        flightLogEvent(flightlog::kEventInavClock, (uint32_t)state.inavSampleTimeMsec);
        logged_failsafe_state = state.isFailsafe();
        logged_servo_state = state.autoc_state_valid &&
                             state.rcChannel(MSP_ARM_CHANNEL) > MSP_ARMED_THRESHOLD;
        flightLogEvent(flightlog::kEventFailsafe, logged_failsafe_state ? 1 : 0);
        flightLogEvent(flightlog::kEventServoSwitch, logged_servo_state ? 1 : 0);
      }
    }
    else
    {
      // 045 L4 / BACKLOG B6 fix: stop autoc BEFORE closing the flight log file
      // on the disarm edge, so SpanSummary + kEventDisengage + kEventDisengageReason
      // are written while the file is still open (no "SpanSummary write failed").
      if (state.autoc_enabled || rabbit_active)
      {
        stopAutoc(flightlog::kReasonDisarmed, true);
      }
      // v3: closing INAV clock anchor, then disarm — before logging suspends
      flightLogEvent(flightlog::kEventInavClock, (uint32_t)state.inavSampleTimeMsec);
      flightLogEvent(flightlog::kEventDisarm, 0);
      flashLoggerEndFlight();
      blueToothSetEnabled(true);
    }
    was_system_armed = isArmed;
  }

  // then, check the servo channel to see if can auto-enable
  bool hasServoActivation = state.autoc_state_valid && state.rcChannel(MSP_ARM_CHANNEL) > MSP_ARMED_THRESHOLD;

  // v3: failsafe / servo-switch transition events while the flight file is open
  if (isArmed)
  {
    const bool fs_now = state.isFailsafe();
    if (fs_now != logged_failsafe_state)
    {
      logged_failsafe_state = fs_now;
      flightLogEvent(flightlog::kEventFailsafe, fs_now ? 1 : 0);
    }
    if (hasServoActivation != logged_servo_state)
    {
      logged_servo_state = hasServoActivation;
      flightLogEvent(flightlog::kEventServoSwitch, hasServoActivation ? 1 : 0);
    }
  }

  if (!isArmed && (state.autoc_enabled || rabbit_active))
  {
    stopAutoc(flightlog::kReasonDisarmed, true);
  }
  if (!state.autoc_enabled && state.autoc_state_valid)
  {
    const bool isPoshold = (state.autoc_state.status_flags & AUTOC_STATUS_NAV_POSHOLD) != 0;
    wind_snapshot_latch.observeIdle(isArmed, isPoshold);
  }
  const bool isNavRth = state.autoc_state_valid &&
                        ((state.autoc_state.status_flags & AUTOC_STATUS_NAV_RTH) != 0);

  bool hadServoLatch = servo_reset_required;
  if (!hasServoActivation)
  {
    if (hadServoLatch)
    {
      logPrint(INFO, "Nav Control: Servo reset detected - autoc re-arm allowed");
    }
    servo_reset_required = false;
    state.autoc_countdown = 0;
  }
  else if (!servo_reset_required && !reboot_engage_latch.isBlocked() && isArmed && !isNavRth)
  {
    state.autoc_countdown++;
  }
  else
  {
    state.autoc_countdown = 0;
  }

  // Countdown timer logic to determine autoc_enabled state
  bool new_autoc_enabled = state.autoc_countdown > MSP_ARM_CYCLE_COUNT;

  // Handle state transitions
  if (new_autoc_enabled && !state.autoc_enabled)
  {
    resetPositionHistory();

    if (state.autoc_state_valid)
    {
      // 047 FR-019 — shared engage-origin anchoring + arena + wind snapshot
      const uint8_t windSnapFlags = anchorEngageOrigin();

      int pathIndex = pathSelectorIndex;
      selected_path_index = pathIndex;

      generatedNNProgramReset();

      // Express craft in ENGAGE frame BEFORE history pre-fill (043 / 045 F-13b)
      aircraft_state.setPosition(neuVectorToNedMeters(state.autoc_state.pos) -
                                 test_origin_offset);
      aircraft_state.setOrientation(neuQuaternionToNed(state.autoc_state.q));

      int32_t engage_source_scenario_index = -1;
      const uint8_t* engage_source_lib_id = nullptr;

#ifdef AUTOC_MODE_TRACKER
      m2_active_slot = pathIndex % autoc::eval::kEmbeddedVirtualTargetCount;
      const autoc::eval::EmbeddedVirtualTarget& vtarget = generatedM2VirtualTargets[m2_active_slot];
      engage_source_scenario_index = vtarget.source_scenario_index;
      engage_source_lib_id = generatedM2SourceLibraryId;
      m2_virtual_tick_idx = 0;
      m2_carry.reset();
      m2_obs_ring.reset();
      m2_sa_state.reset();
      logPrint(INFO, "M2 virtual target armed: slot=%d scenario=%d windVar=%d wind=%.2fm/s samples=%u",
               m2_active_slot, (int)vtarget.source_scenario_index,
               (int)vtarget.wind_variant_index, (double)vtarget.wind_speed_mps,
               (unsigned)vtarget.sample_count);

      // Pre-fill observation ring & craft history with sample[0] (matching CrrcsimTrackerHelper::initScenario)
      if (vtarget.samples != nullptr && vtarget.sample_count > 0) {
        const SourceTickSample first = autoc::eval::unpackTargetSample(vtarget.samples[0], 0.0);
        aircraft_state.resetHistory(first.position, gp_vec3::UnitX());
        const autoc::eval::TickRuleConfig& rule_cfg = generatedNNProgramTickRuleConfig();
        for (int i = 0; i < TrackerObservationRing::kDepth; ++i) {
          const autoc::eval::PerceptionTickResult pre = autoc::eval::projectPerceptionTick(
              aircraft_state, aircraft_state.getOrientation(), first, rule_cfg, m2_carry);
          m2_obs_ring.push(pre.record);
        }
      }
#else
      const char* pathNames[] = {
        "StraightAndLevel",
        "SpiralClimb",
        "HorizontalFigureEight",
        "FortyFiveDegreeAngledLoop",
        "HighPerchSplitS",
        "SeededRandomB"
      };

      uint32_t generation_start_us = micros();
      path_generator.generatePath(pathIndex, 0.0f, EMBEDDED_PATH_SEED);
      uint32_t generation_duration_us = micros() - generation_start_us;
      path_generator.copyToVector(flight_path);

      logPrint(INFO, "Path armed: %d=%s, %d/%d segments, origin=(0,0,0), seed=%u, time=%.1fms",
               pathIndex, pathNames[pathIndex], (int)flight_path.size(), MAX_EMBEDDED_PATH_SEGMENTS,
               EMBEDDED_PATH_SEED, generation_duration_us / 1000.0f);

      if (path_generator.wasTruncated()) {
        logPrint(WARNING, "*** Path was TRUNCATED at MAX_EMBEDDED_PATH_SEGMENTS=%d ***",
                 MAX_EMBEDDED_PATH_SEGMENTS);
      }

      if (!flight_path.empty()) {
        gp_vec3 pathStart = flight_path[0].start;
        gp_vec3 tangent;
        if (flight_path.size() > 1)
          tangent = flight_path[1].start - flight_path[0].start;
        else
          tangent = gp_vec3::UnitX();
        double tn = tangent.norm();
        if (tn > 1e-6) tangent = tangent / tn;
        else tangent = gp_vec3::UnitX();
        aircraft_state.resetHistory(pathStart, tangent);
      }
#endif

      span_id_counter++;
      {
        const float origin[3] = {
            (float)engage_arena.origin_ned.x(),
            (float)engage_arena.origin_ned.y(),
            (float)engage_arena.origin_ned.z()};
        const float windSnap[2] = {
            (float)wind_snapshot_latch.snapshotNedMps.x(),
            (float)wind_snapshot_latch.snapshotNedMps.y()};
        flightLogEngage(span_id_counter, millis(), origin,
                        (float)engage_arena.floor_z_ned,
                        (float)engage_arena.ceiling_z_ned,
                        (int16_t)pathIndex, windSnap, windSnapFlags,
                        engage_source_scenario_index, engage_source_lib_id);
        flightLogEvent(flightlog::kEventEngage, span_id_counter);
        flightLogEvent(flightlog::kEventInavClock, (uint32_t)state.inavSampleTimeMsec);
      }
      nn_warmup_tick = true;

      rabbit_start_time = millis();
      rabbit_active = true;
      rabbit_odometer = 0.0f;
      pipelineStats.reset();
      loopStats.reset();
      current_path_index = 0;

      stop_frame_sender.cancel();
      msp_staleness_guard.reset();
      stall_watchdog.onEngage(millis());
      state.autoc_enabled = true;
      servo_reset_required = false;
      analogWrite(GREEN_PIN, 0);
      printCandidateBanner();
      logPrint(INFO, "NN Control: Switch enabled - origin NED=[%.2f, %.2f, %.2f] - program=%s",
               test_origin_offset.x(), test_origin_offset.y(), test_origin_offset.z(),
               generatedNNProgramSource);
    }
    else
    {
      stopAutoc(flightlog::kReasonMissingLocalState, true);
      logPrint(ERROR, "*** FATAL: No valid local state available for NN control - cannot enable autoc");
    }
  }
  else if (!new_autoc_enabled && state.autoc_enabled)
  {
    if (rabbit_active)
    {
      unsigned long test_run_duration = millis() - rabbit_start_time;
      logPrint(INFO, "Nav Control: Switch disabled (%.1fs) - stopping test run", test_run_duration * GP_INV_1000);
    }
    if (!isArmed)
    {
      stopAutoc(flightlog::kReasonDisarmed, true);
    }
    else if (!hasServoActivation)
    {
      stopAutoc(flightlog::kReasonServoSwitch, false);
    }
    else
    {
      stopAutoc(flightlog::kReasonAutocCancelled, true);
    }
  }

  // Mark end of MSP fetch phase
  pipeFetchEndUs = micros();

  // Update aircraft state on every MSP cycle for continuous position/velocity tracking
  convertMSPStateToAircraftState(aircraft_state);

  // 039 FR-014 console split: the per-tick "Nav State:" text line is DELETED
  // (all control-loop data lives in the binary flight log). The console gets
  // the 1 Hz nav-state heartbeat instead (consoleHeartbeat above).
  consoleHeartbeat(hasServoActivation, pathSelectorIndex);

  // Armed-but-not-engaged flight breadcrumb (raw INAV frame, 25 B/tick):
  // keeps the arm→disarm trace continuous for the renderer's all-flight
  // view; during spans the TickRecord carries the (virtual-frame) telemetry.
  if (isArmed && !rabbit_active && state.autoc_state_valid)
  {
    gp_vec3 p_raw = neuVectorToNedMeters(state.autoc_state.pos);
    gp_vec3 v_raw = neuVectorToNedMeters(state.autoc_state.vel);
    gp_quat q_raw = neuQuaternionToNed(state.autoc_state.q);
    const float fs_pos[3] = {(float)p_raw.x(), (float)p_raw.y(), (float)p_raw.z()};
    const float fs_vel[3] = {(float)v_raw.x(), (float)v_raw.y(), (float)v_raw.z()};
    const float fs_quat[4] = {(float)q_raw.w(), (float)q_raw.x(), (float)q_raw.y(), (float)q_raw.z()};
    flightLogFlightState(millis(), fs_pos, fs_vel, fs_quat);
  }

  // Update NN control and cache commands when enabled
  mspUpdateNavControl();
}

void mspSetControls()
{
  if (!rabbit_active)
  {
    // 045 L4: transmit neutral zero-rate + motor-off frames for >= 3 ticks
    // after disengage so INAV latches neutral/motor-off before Xiao goes quiet.
    if (stop_frame_sender.consumeTick())
    {
      state.command_buffer.channel[0] = safety::StopFrameSender::kNeutralPwm;
      state.command_buffer.channel[1] = safety::StopFrameSender::kNeutralPwm;
      state.command_buffer.channel[2] = safety::StopFrameSender::kMotorOffPwm;
      state.command_buffer.channel[3] = safety::StopFrameSender::kNeutralPwm;
      state.command_buffer.channel[5] = safety::StopFrameSender::kNeutralPwm;
      state.command_buffer.channel[7] = 1000;  // CH8/AUX4: POSHOLD/RTH OFF during stop frames
      msp.send(MSP_SET_RAW_RC, &state.command_buffer, sizeof(state.command_buffer));
    }
    return;
  }
  performMspSendLocked();

  // Record pipeline timing on NN eval ticks (when pipeTickStartUs was set this cycle)
  if (pipeEvalEndUs > pipeTickStartUs && pipeTickStartUs > 0)
  {
    uint32_t sendEndUs = micros();
    uint32_t fetchUs = pipeFetchEndUs - pipeTickStartUs;
    uint32_t evalUs = pipeEvalEndUs - pipeFetchEndUs;
    uint32_t sendUs = sendEndUs - pipeEvalEndUs;
    pipelineStats.recordTick(fetchUs, evalUs, sendUs, pipeTickStartUs);
    pipeTickStartUs = 0;  // prevent double-counting on send-only ticks
  }
}

static void updateCachedCommands(int roll, int pitch, int throttle, uint32_t evalStartUs)
{
  uint32_t evalEndUs = micros();
  // No ISR contention — single-threaded 20Hz loop
  cached_roll_cmd = roll;
  cached_pitch_cmd = pitch;
  cached_throttle_cmd = throttle;
  cached_eval_start_us = evalStartUs;
  cached_eval_complete_us = evalEndUs;
  cached_cmd_sequence++;
}

static bool tryLockMspBusFromTask()
{
  bool locked = false;
  noInterrupts();
  if (!mspBusLocked)
  {
    mspBusLocked = true;
    locked = true;
  }
  interrupts();
  return locked;
}

static bool lockMspBusBlockingFromTask()
{
  unsigned long start = micros();
  while (!tryLockMspBusFromTask())
  {
    if (micros() - start >= MSP_BUS_LOCK_TIMEOUT_USEC)
    {
      logPrint(ERROR, "MSP bus lock timeout - MSP command %s", state.autoc_enabled ? "during autoc" : "idle");
      return false;
    }
    delayMicroseconds(50);
  }
  return true;
}

static void releaseMspBusFromTask()
{
  mspBusLocked = false;
}

static bool performMspRequest(uint16_t command, void *buffer, size_t size)
{
  if (!lockMspBusBlockingFromTask())
  {
    return false;
  }
  uint16_t recvSize = 0;
  bool success = msp.request(command, buffer, size, &recvSize);
  releaseMspBusFromTask();

  // 041 P5-1 — REJECT a short reply. MSP::recv zero-fills the tail of an
  // undersized payload and still returns true, so a xiao flashed against
  // un-upgraded INAV would read accel = [0,0,0] and say nothing: the policy
  // would fly on four silent zeros it never trained with. That failure mode is
  // exactly what this feature exists to end, so it must be loud.
  //
  // The test is >=, not ==, on purpose: trailing fields appended by a LATER
  // INAV keep every existing offset valid and MSP::recv discards the surplus,
  // which is the property that makes flashing INAV ahead of the xiao safe.
  if (success && recvSize < size)
  {
    static unsigned long last_short_ms = 0;
    unsigned long now_ms = millis();
    if (now_ms - last_short_ms >= 1000)
    {
      logPrint(ERROR,
               "*** MSP cmd 0x%04x SHORT REPLY: %u bytes, expected >= %u — FC firmware is older than this xiao build. Flash INAV.",
               (unsigned)command, (unsigned)recvSize, (unsigned)size);
      last_short_ms = now_ms;
    }
    success = false;
  }
  return success;
}

static void performMspSendLocked()
{
  state.command_buffer.channel[0] = cached_roll_cmd;
  state.command_buffer.channel[1] = cached_pitch_cmd;
  state.command_buffer.channel[2] = cached_throttle_cmd;
  // 043 T053 — CH6 (index 5) = 1500 selects **ACRO**: the mid-band.
  //
  // Was 1000, which put RC6 in the low band and gave MANUAL (no INAV
  // stabilization) — the NN drove the surfaces directly. 043 hands the inner
  // loop to INAV's fixed-wing ACRO rate controller instead, so the NN commands
  // ROTATION RATES and INAV closes the loop at 2 kHz.
  //
  // Bands on the config of record, confirmed on the bench with the INAV
  // Configurator (2026-08-31): RC6 > 1200 and < 1600 => ACRO. Low band
  // (900–1200) => MANUAL; high band (1800–2100) => ANGLE. 1500 sits safely
  // mid-band, clear of both edges.
  //
  // ⛔ ACRO is RATE control: zero command means "stop rotating", NOT
  // "self-level". There is no attitude reference and no recovery beyond the
  // envelope — upset recovery stays the policy's (and the pilot's) job.
  //
  // msp_override_channels bitmask must include bits 0..3, 5, and 7 (CLI: set
  // msp_override_channels = 175 = 47 + 128). ⚠️ Corrected 2026-11-12 (045 research
  // R8) & extended 2026-12-09 (046 Phase 5B): MANUAL is on RC6 (`aux 2 12 1 900
  // 1200`) and NAV POSHOLD/RTH is on RC8 (`aux 4/5`), BOTH held by this override
  // during autoc so the companion forces pure ACRO even when engaged directly from
  // LOITER. The sole pilot escape is RC9 override off (`aux 6 50 4`): INAV stops
  // merging these channels within ~1 RX frame (rx/rx.c, rx/msp_override.c), and
  // the pilot's own RC6/RC8 switches (MANUAL / ANGLE / ACRO / POSHOLD / RTH) apply
  // immediately.
  state.command_buffer.channel[5] = 1500;
  state.command_buffer.channel[7] = 1000;
  msp.send(MSP_SET_RAW_RC, &state.command_buffer, sizeof(state.command_buffer));
}

// Old per-send log infrastructure removed — replaced by PipelineStats

// Convert MSP state data to AircraftState for GP evaluator
void convertMSPStateToAircraftState(AircraftState &aircraftState)
{
  if (!state.autoc_state_valid)
  {
    if (!have_valid_position)
    {
      return;
    }
  }

  gp_vec3 position_raw = have_valid_position ? last_valid_position : gp_vec3(0.0f, 0.0f, 0.0f);
  gp_vec3 position_rel = position_raw;
  gp_vec3 velocity = gp_vec3::Zero();
  gp_quat orientation = aircraftState.getOrientation();

  if (state.autoc_state_valid)
  {
    position_raw = neuVectorToNedMeters(state.autoc_state.pos);
    velocity = neuVectorToNedMeters(state.autoc_state.vel);
    orientation = neuQuaternionToNed(state.autoc_state.q);

    last_valid_position = position_raw;
    have_valid_position = true;
  }
  if (test_origin_set)
  {
    position_rel = position_raw - test_origin_offset; // express aircraft_state in virtual-origin frame
  }
  else
  {
    position_rel = position_raw;
  }

  // Paths now generate at canonical (0,0,0); craft already at virtual (0,0,0) when armed
  // If no new quaternion data, retain previous orientation from aircraft state

  // 046 Phase 5B: always compute estimated airspeed in Xiao from the latched
  // horizontal wind snapshot (0 if never engaged from LOITER). Pitot (if ever
  // fitted) is diagnostic cross-check only, never an NN input.
  gp_scalar airspeed_est = autoc::eval::estimateAirspeedFromWindSnapshot(
      velocity, wind_snapshot_latch.snapshotNedMps);

  aircraftState.setPosition(position_rel);
  aircraftState.setOrientation(orientation);
  aircraftState.setVelocity(velocity);
  aircraftState.setRelVel(airspeed_est);
  aircraftState.setSimTimeMsec(state.asOfMsec);

  // Gyro rates from INAV (deci-deg/s → rad/s, with sign correction)
  // INAV convention: pitch+ = nose DOWN, yaw+ = nose LEFT (inverted from aerospace RHR)
  // Standard aerospace RHR: pitch+ = nose UP, yaw+ = nose RIGHT
  // See COORDINATE_CONVENTIONS.md for full transform table.
  if (state.autoc_state_valid)
  {
    const gp_scalar deciDegToRadS = static_cast<gp_scalar>(M_PI / 1800.0f); // deci-deg/s → rad/s
    gp_scalar p =  static_cast<gp_scalar>(state.autoc_state.gyro[0]) * deciDegToRadS;  // roll: no sign change
    gp_scalar q = -static_cast<gp_scalar>(state.autoc_state.gyro[1]) * deciDegToRadS;  // pitch: NEGATE
    gp_scalar r = -static_cast<gp_scalar>(state.autoc_state.gyro[2]) * deciDegToRadS;  // yaw: NEGATE
    aircraftState.setGyroRates(gp_vec3(p, q, r));

    // 041 P5-3 — body specific force, milli-g FLU on the wire → g FRD here.
    // The SAME y/z flip as the quat's (w, x, -y, -z) and the gyro's pitch/yaw
    // negation above: this is the third quantity through the one boundary, and
    // it is deliberately the ONLY place the flip happens.
    // Steady level flight therefore reads [0, 0, -1] here, matching what the
    // sim stores via autoc/eval/specific_force.h. ⚠️ Do NOT "correct" that
    // against INAV's bench table (+1 g on its normal axis) — that table is FLU.
    // Bench-proven on the wire 2026-08-22; see COORDINATE_CONVENTIONS.md.
    // Stored UNSCALED in g; kAccelScale_g is applied at the NN slot write.
    const gp_scalar milliGToG = static_cast<gp_scalar>(0.001);
    gp_scalar ax =  static_cast<gp_scalar>(state.autoc_state.accel[0]) * milliGToG;  // x fwd: no sign change
    gp_scalar ay = -static_cast<gp_scalar>(state.autoc_state.accel[1]) * milliGToG;  // y: NEGATE (FLU left → FRD right)
    gp_scalar az = -static_cast<gp_scalar>(state.autoc_state.accel[2]) * milliGToG;  // z: NEGATE (FLU up → FRD down)
    aircraftState.setSpecificForceG(gp_vec3(ax, ay, az));
  }
}

#ifndef AUTOC_MODE_TRACKER
// Find path index based on rabbit odometer (distance along path)
int getRabbitPathIndex(unsigned long /* elapsed_msec */)
{
  if (flight_path.empty())
    return 0;

  // Linear scan from current point to find the path segment just beyond the odometer
  for (size_t i = current_path_index; i < flight_path.size(); i++)
  {
    if (flight_path[i].distanceFromStart >= rabbit_odometer)
    {
      return (int)i;
    }
  }

  // If odometer has gone beyond the path, return last segment
  return (int)(flight_path.size() - 1);
}
#endif

// MSP channel conversion functions with correct polarity
int convertRollToMSPChannel(gp_scalar gp_command)
{
  // Roll: GP +1.0 = roll right = MSP 2000 (DIRECT mapping)
  gp_scalar clamped = CLAMP_DEF(gp_command, -1.0f, 1.0f);
  return (int)(1500.0f + clamped * 500.0f);
}

int convertPitchToMSPChannel(gp_scalar gp_command)
{
  // Pitch: GP +1.0 = pitch up = MSP 1000 (INVERTED mapping to match CRRCSim)
  gp_scalar clamped = CLAMP_DEF(gp_command, -1.0f, 1.0f);
  return (int)(1500.0f - clamped * 500.0f);
}

int convertThrottleToMSPChannel(gp_scalar gp_command)
{
  // Throttle: GP +1.0 = full throttle = MSP 2000 (DIRECT mapping)
  gp_scalar clamped = CLAMP_DEF(gp_command, -1.0f, 1.0f);
  return (int)(1500.0f + clamped * 500.0f);
}
// Ticker infrastructure removed — single 20Hz loop in controllerUpdate() handles all sends.
