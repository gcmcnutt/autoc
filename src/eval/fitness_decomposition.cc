#include "autoc/eval/fitness_decomposition.h"
#include "autoc/control/inav_fw_rate.h"  // 045 Phase 0d — applyInavRcExpo (post-expo physical rate)
#include "autoc/eval/excess_rotation.h"  // 043 T102
#include "autoc/eval/energy_state.h"   // 041 P2-5 — Ps, one definition shared with the input and the reader
#include "autoc/rpc/protocol.h"
#include "autoc/autoc.h"
#include "autoc/util/config.h"
#include "autoc/eval/aircraft_state.h"
#include "autoc/eval/camera_projection.h"
#include "autoc/eval/derived_features.h"   // 038 US3 — compute_pair_span
#include <algorithm>
#include <cmath>

namespace {

// targetInChaseCameraFOV removed 2026-05-11 — its only caller was the
// vis-fov/vis-cone classifier branch in computeScenarioScores, which was
// unreachable dead code (see TrackerDiag header comment).

double percentileSorted(const std::vector<double>& sorted, double pct) {
    if (sorted.empty()) return 0.0;
    if (sorted.size() == 1) return sorted.front();
    double idx = pct * (sorted.size() - 1);
    size_t lo = static_cast<size_t>(std::floor(idx));
    size_t hi = static_cast<size_t>(std::ceil(idx));
    if (hi >= sorted.size()) hi = sorted.size() - 1;
    double frac = idx - lo;
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

// 038 US3 — mean aux span/closure-prediction error over CEP-visible
// (t, t+horizon) pairs. Predicted spans are the tracker aux outputs
// (nnOutputs[3..5] at the kSpanPredictHorizonsMsec lookaheads); nnOutputs[6] is
// the predicted closure rate (span-rate, NDC/s). Realized span is the CEP-gated
// beacon-pair span from the camera views (same gating rule as the spn0 input).
// Returns 0 when there are no valid pairs (all-blind or pathgen). Cadence-
// invariant: tick offsets derive from the fixed ms horizons.
static_assert(kNumSpanPredictHorizons == 3, "update the horizon integral-check below if this changes");
static_assert(kSpanPredictHorizonsMsec[0] % SIM_TIME_STEP_MSEC == 0 &&
              kSpanPredictHorizonsMsec[1] % SIM_TIME_STEP_MSEC == 0 &&
              kSpanPredictHorizonsMsec[2] % SIM_TIME_STEP_MSEC == 0,
              "kSpanPredictHorizonsMsec must be integral multiples of SIM_TIME_STEP_MSEC (cadence-invariant)");

}  // namespace

// NOT in the anonymous namespace: declared in the header so the tick-pairing
// invariant can be asserted directly (see the header comment). It stays a plain
// free function otherwise.
gp_fitness computeSpanPredictionError(const std::vector<EvalTick>& ticks) {
    // 041 T022 — THE OFFSET IS GONE. This function used to take two parallel
    // vectors and reconcile them with `const int c = t - 1;  // <-- the offset`,
    // because the state list carried a pre-loop initial state and the camera
    // list did not. Pairing them 1:1 (038 US3 .. 2026-08-02) scored every
    // prediction ONE TICK LATE on a live lexicase axis, and nothing asserted the
    // pairing, which is why it survived two features.
    //
    // Now there is one series. `ticks[t]` carries the state, its NN outputs, and
    // the camera view FROM THE SAME TICK, so `span[t]` means "the span at tick
    // t" by construction and the horizon arithmetic reads directly. The pre-loop
    // initial state lives in ScenarioTicks::initialState and is not addressable
    // here at all.
    const int N = static_cast<int>(ticks.size());
    if (N < 2) return 0.0;
    // realized span + CEP visibility per TICK — one index, no reconciliation.
    std::vector<float> span(N, 0.0f);
    std::vector<char> vis(N, 0);
    for (int t = 0; t < N; ++t) {
        if (!ticks[t].cameraView.has_value()) continue;   // pathgen, or no view
        const auto& bl = ticks[t].cameraView->beacon_left;
        const auto& br = ticks[t].cameraView->beacon_right;
        const bool gated = (bl.cep >= autoc::eval::kCepSentinelThreshold) ||
                           (br.cep >= autoc::eval::kCepSentinelThreshold);
        if (!gated) {
            span[t] = static_cast<float>(autoc::eval::compute_pair_span(
                bl.bearing_x_rad, bl.bearing_y_rad,
                br.bearing_x_rad, br.bearing_y_rad));
            vis[t] = 1;
        }
    }
    const double dt = SIM_TIME_STEP_MSEC / 1000.0;
    double err = 0.0;
    long pairs = 0;
    for (int t = 0; t < N; ++t) {
        if (!vis[t] || !ticks[t].state.hasNNData()) continue;
        const float* out = ticks[t].state.getNNOutputs();
        for (int h = 0; h < kNumSpanPredictHorizons; ++h) {
            const int ta = t + (kSpanPredictHorizonsMsec[h] / SIM_TIME_STEP_MSEC);
            if (ta >= N || !vis[ta]) continue;
            const float predicted = out[TRACKER_NN_CONTROL_OUTPUT_COUNT + h];
            err += std::abs(static_cast<double>(predicted) - static_cast<double>(span[ta]));
            ++pairs;
        }
        // closure-rate aux output vs realized (span[t+1] - span[t]) / dt.
        if (t + 1 < N && vis[t + 1]) {
            const float predRate = out[TRACKER_NN_CONTROL_OUTPUT_COUNT + kNumSpanPredictHorizons];
            const double realRate = (static_cast<double>(span[t + 1]) - static_cast<double>(span[t])) / dt;
            err += std::abs(static_cast<double>(predRate) - realRate);
            ++pairs;
        }
    }
    return pairs > 0 ? static_cast<gp_fitness>(err / static_cast<double>(pairs)) : gp_fitness(0.0);
}

namespace {
}  // namespace

ScenarioScore computeSingleScenarioScore(const std::vector<Path>& path,
                                         const std::vector<EvalTick>& ticks,
                                         CrashReason crashReason,
                                         const ScoringParams& params) {
    ScenarioScore result;

    if (path.empty()) {
        return result;
    }

    const int steps_total = std::max(0, static_cast<int>(path.size()) - 1);
    // 045 Phase 0d Bug #2 fix: path.size()-1 is waypoint count (e.g. 610 on p3/p5),
    // NOT actual 20 Hz tick horizon (~832-1100 ticks on p3/p5). Compute a deterministic
    // upper-bound tick horizon from path arc length and rabbitSpeedMin, capped at the
    // simulation's hard time limit (SIM_TOTAL_TIME_MSEC / SIM_TIME_STEP_MSEC).
    // Falls back to steps_total when distanceFromStart <= 0 (synthetic / tracker fixtures).
    constexpr int maxSimTicks = SIM_TOTAL_TIME_MSEC / SIM_TIME_STEP_MSEC;
    int tick_horizon = steps_total;
    if (path.back().distanceFromStart > static_cast<gp_scalar>(0.0)) {
        const double speed = (params.rabbitSpeedMin > 0.0) ? params.rabbitSpeedMin : 9.0;
        const double dt = SIM_TIME_STEP_MSEC / 1000.0;
        const double arc_ticks_d = std::ceil(
            static_cast<double>(path.back().distanceFromStart) / (speed * dt));
        const int arc_ticks = (arc_ticks_d >= static_cast<double>(maxSimTicks))
            ? maxSimTicks
            : static_cast<int>(arc_ticks_d);
        tick_horizon = std::max(steps_total, arc_ticks);
    }

    if (ticks.empty()) {
        result.crashed = isCrash(crashReason);
        result.crashReason = crashReason;
        result.steps_total = steps_total;
        if (result.crashed && tick_horizon > 0) {
            result.control_effort = static_cast<gp_fitness>(tick_horizon)
                                    * controlEffortWorstPerTick(params.controlEffortSlewTau)
                                    * kCadenceTickScale;
            result.energy_score = static_cast<gp_fitness>(tick_horizon)
                                  * throttleEnergyStep(static_cast<gp_fitness>(1.0))
                                  * kCadenceTickScale;
        }
        return result;
    }

    int streakStepsToMax = static_cast<int>(params.fitStreakRampSec / (SIM_TIME_STEP_MSEC / 1000.0));
    if (streakStepsToMax < 1) streakStepsToMax = 1;

    FitnessComputer fc(params.fitDistScaleBehind, params.fitDistScaleAhead, params.fitConeAngleDeg,
                       params.fitStreakThreshold, streakStepsToMax, params.fitStreakMultiplierMax,
                       params.fitCoreRadius, params.fitApexOffset, params.fitGoalAlong,
                       params.fitCoreAngleDeg, params.fitStreakDecayRatio);
    fc.resetStreak();

    gp_fitness accumulatedScore = 0.0;
    int simulation_steps = 0;

    gp_fitness stabilityAccum = 0.0;
    gp_fitness energyAccum = 0.0;
    gp_fitness controlEffortAccum = 0.0;
    double prev_y_pt = 0.0, prev_y_rl = 0.0, prev_u_th = 0.0;
    autoc::eval::ExcessRotationAccum rotAccum;   // 043 T102

    // Previous tangent for last-waypoint fallback
    gp_vec3 prevTangent = gp_vec3::UnitX();

    // 041 T022 — mode is a property of the tick record itself: a tracker tick
    // carries a target sample, a pathgen tick does not.
    const bool is_tracker = ticks.front().targetSample.has_value();

    // 030 M11.wrap T088 + 327-330 — tracker-mode diagnostics state.
    int prevStreakCount = 0;
    std::vector<double> rangeSamples;
    if (is_tracker) {
        rangeSamples.reserve(ticks.size());
    }
    double prevRange = 0.0;
    double prevDRange = 0.0;
    bool haveDRange = false;
    int closure_flips = 0;
    double max_closure_rate = 0.0;
    int vis_count = 0;
    int in_ramp_count = 0;
    int lost_sight_run = 0;
    int max_lost_sight_run = 0;
    double spiral_ratio_accum = 0.0;
    int spiral_ratio_count = 0;
    float prev_out_pt = 0.0f, prev_out_rl = 0.0f;
    bool have_prev_out = false;
    int thrash_pt_count = 0, thrash_rl_count = 0;
    const double THRASH_THRESHOLD = 0.5;

    for (int tickIndex = 0; tickIndex < static_cast<int>(ticks.size()); ++tickIndex) {
        const EvalTick& tickRecord = ticks.at(tickIndex);
        const auto& stepState = tickRecord.state;

        gp_vec3 aircraftPosition = stepState.getPosition();
        gp_vec3 rabbitPosition;
        gp_vec3 tangent;
        gp_vec3 targetPosition = gp_vec3::Zero();  // tracker-only, for diag

        if (is_tracker) {
            const CopiedTargetSample& target = *tickRecord.targetSample;
            rabbitPosition = target.trail_rabbit_position;
            targetPosition = target.position;
            gp_vec3 vel = target.velocity;
            double vn = vel.norm();
            if (vn > 0.01) {
                tangent = vel / vn;
                prevTangent = tangent;
            } else {
                tangent = prevTangent;  // degenerate target velocity
            }
        } else {
            int pathIndex = std::clamp(stepState.getThisPathIndex(), 0,
                                       static_cast<int>(path.size()) - 1);
            rabbitPosition = path.at(pathIndex).start;

            // Path tangent: direction rabbit is traveling
            if (pathIndex + 1 < static_cast<int>(path.size())) {
                tangent = (path.at(pathIndex + 1).start - path.at(pathIndex).start);
                double tn = tangent.norm();
                if (tn > 0.01) {
                    tangent = tangent / tn;
                    prevTangent = tangent;
                } else {
                    tangent = prevTangent;
                }
            } else {
                tangent = prevTangent;  // Last waypoint: reuse previous
            }
        }

        // 043 T102 — excess rotation over the path's demand.
        rotAccum.step(tangent, stepState.getGyroRates(), SIM_TIME_STEP_MSEC / 1000.0);

        // 041 T035 (FR-018a) — THE SCORE IS READ, NOT RE-DERIVED.
        // Only decompose along/lateral when tracker diagnostics need them (pathgen
        // doesn't read `terms`, avoiding redundant sqrt/atan2 per tick in M1).
        double stepPoints = static_cast<double>(tickRecord.stepScore);
        double multipliedScore = fc.applyStreak(stepPoints);
        accumulatedScore += multipliedScore * kCadenceTickScale;

        simulation_steps++;

        if (stepState.hasNNData()) {
            const float* out = stepState.getNNOutputs();
            const gp_fitness abs_pt = std::abs(static_cast<gp_fitness>(out[0]));
            const gp_fitness abs_rl = std::abs(static_cast<gp_fitness>(out[1]));
            stabilityAccum += ((abs_pt - 1.0) + (abs_rl - 1.0)) * kCadenceTickScale;
            energyAccum += throttleEnergyStep(static_cast<gp_fitness>(out[2]))
                           * kCadenceTickScale;  // 035 FR-001b/R1 convex
        }

        // 045 Phase 0d — post-expo composite control effort in physical rate fraction
        // y(u) = applyInavRcExpo(u, inavRcExpo):
        //   e_t = (y_pt² + y_rl²) + τ_s²·(Δy_pt² + Δy_rl² + Δu_th²).
        // Throttle stays linear u_th (INAV rc_expo applies to roll & pitch only).
        // Uses NN outputs when populated (identical to commands in sim), falling back to
        // AircraftState commands for command-only test fixtures; Δ = 0 on tick 0.
        {
            const double u_pt = stepState.hasNNData()
                ? static_cast<double>(stepState.getNNOutputs()[0])
                : static_cast<double>(stepState.getPitchCommand());
            const double u_rl = stepState.hasNNData()
                ? static_cast<double>(stepState.getNNOutputs()[1])
                : static_cast<double>(stepState.getRollCommand());
            const double u_th = stepState.hasNNData()
                ? static_cast<double>(stepState.getNNOutputs()[2])
                : static_cast<double>(stepState.getThrottleCommand());
            const double y_pt = autoc::control::applyInavRcExpo(u_pt, params.inavRcExpo);
            const double y_rl = autoc::control::applyInavRcExpo(u_rl, params.inavRcExpo);
            const double dy_pt = (tickIndex > 0) ? (y_pt - prev_y_pt) : 0.0;
            const double dy_rl = (tickIndex > 0) ? (y_rl - prev_y_rl) : 0.0;
            const double du_th = (tickIndex > 0) ? (u_th - prev_u_th) : 0.0;
            controlEffortAccum += controlEffortStep(y_pt, y_rl, dy_pt, dy_rl, du_th,
                                                    params.controlEffortSlewTau)
                                  * kCadenceTickScale;
            prev_y_pt = y_pt;
            prev_y_rl = y_rl;
            prev_u_th = u_th;
        }

        if (is_tracker) {
            gp_vec3 offset = aircraftPosition - rabbitPosition;
            double along = offset.dot(tangent);
            gp_vec3 lateral = offset - along * tangent;
            double lateralDist = lateral.norm();
            auto terms = fc.decomposeStepScore(along, lateralDist);

            bool left_vis = false, right_vis = false;
            if (tickRecord.cameraView.has_value()) {
                const CameraViewSample& cv = *tickRecord.cameraView;
                left_vis  = (cv.beacon_left.cep  < autoc::eval::kCepSentinelThreshold);
                right_vis = (cv.beacon_right.cep < autoc::eval::kCepSentinelThreshold);
            }
            const bool any_visible = left_vis || right_vis;
            if (any_visible) vis_count++;
            if (stepPoints >= fc.getStreakThreshold()) in_ramp_count++;

            if (!any_visible) {
                lost_sight_run++;
                if (lost_sight_run > max_lost_sight_run) max_lost_sight_run = lost_sight_run;
            } else {
                lost_sight_run = 0;
            }

            const double range = (aircraftPosition - targetPosition).norm();
            rangeSamples.push_back(range);
            if (tickIndex > 0) {
                double dRange = range - prevRange;
                const double dt = SIM_TIME_STEP_MSEC / 1000.0;
                double closureRate = -dRange / dt;
                if (std::abs(closureRate) > std::abs(max_closure_rate)) max_closure_rate = closureRate;
                if (haveDRange) {
                    if ((dRange > 0 && prevDRange < 0) || (dRange < 0 && prevDRange > 0)) {
                        closure_flips++;
                    }
                }
                prevDRange = dRange;
                haveDRange = true;
            }
            prevRange = range;

            const gp_vec3 gyro = stepState.getGyroRates();
            const gp_vec3 vel = stepState.getVelocity();
            const double gnorm = static_cast<double>(gyro.norm());
            const double vnorm = std::max(static_cast<double>(vel.norm()), 1.0);
            spiral_ratio_accum += gnorm / vnorm;
            spiral_ratio_count++;

            if (stepState.hasNNData()) {
                const float* out = stepState.getNNOutputs();
                if (have_prev_out) {
                    if (std::abs(out[0] - prev_out_pt) > THRASH_THRESHOLD) thrash_pt_count++;
                    if (std::abs(out[1] - prev_out_rl) > THRASH_THRESHOLD) thrash_rl_count++;
                }
                prev_out_pt = out[0];
                prev_out_rl = out[1];
                have_prev_out = true;
            }

            const int curStreakCount = fc.getStreakCount();
            if (prevStreakCount > 0 && curStreakCount == 0) {
                if (terms.ahead) {
                    result.tracker_diag.loss_geom_overshoot++;
                } else if (terms.distTermSq >= terms.angleTermSq) {
                    result.tracker_diag.loss_geom_too_far++;
                } else {
                    result.tracker_diag.loss_geom_angle++;
                }
            }
            prevStreakCount = curStreakCount;
        }
    }

    // 045 Phase 0d — crash-safe padding for crashed scenarios so early/late crashers
    // cannot outrank full-horizon flyers on control_effort or standalone energy_score (E1a).
    // Uses arc-length tick_horizon (not waypoint count steps_total) and stays gated on
    // isCrash(crashReason) so non-crashed RabbitComplete/TimeLimit runs are never padded.
    const bool didCrash = isCrash(crashReason);
    if (didCrash && simulation_steps < tick_horizon) {
        const gp_fitness missed = static_cast<gp_fitness>(tick_horizon - simulation_steps);
        controlEffortAccum += missed
                              * controlEffortWorstPerTick(params.controlEffortSlewTau)
                              * kCadenceTickScale;
        energyAccum += missed
                       * throttleEnergyStep(static_cast<gp_fitness>(1.0))
                       * kCadenceTickScale;
    }

    // Store result
    result.score = -accumulatedScore;       // Negate: lower = better
    result.stability_score = stabilityAccum; // Diagnostic only; lower = better
    result.energy_score = energyAccum;       // 041 P2-7 + 045 E1a: crash-safe convex throttle integral; >= 0, lower = better
    result.control_effort = controlEffortAccum; // 045 Phase 0d: crash-safe composite control effort; >= 0, lower = better
    result.excess_rotation = rotAccum.excess();        // 043 T102 diagnostic: rad over the path's demand
    result.craft_rotation = rotAccum.craft_rotation;
    result.path_rotation = rotAccum.path_rotation;
    result.crashed = didCrash;
    result.crashReason = crashReason;

    if (crashReason == CrashReason::Eval && !ticks.empty()) {
        const auto& fa = params.flightArena;
        const gp_vec3 pos = ticks.back().state.getPosition();
        const gp_scalar alt_agl = -(pos.z() + SIM_INITIAL_ALTITUDE);
        const gp_scalar d_floor = alt_agl - fa.floor_agl_m;
        const gp_scalar d_ceil = fa.ceiling_agl_m - alt_agl;
        const gp_scalar d_radius =
            fa.radius_m - std::sqrt(pos.x() * pos.x() + pos.y() * pos.y());
        if (d_floor <= d_ceil && d_floor <= d_radius) {
            result.egress_kind = autoc::eval::ArenaEgressKind::FLOOR;
        } else if (d_ceil <= d_radius) {
            result.egress_kind = autoc::eval::ArenaEgressKind::CEILING;
        } else {
            result.egress_kind = autoc::eval::ArenaEgressKind::RADIUS;
        }
    }
    result.steps_completed = simulation_steps;
    result.steps_total = steps_total;
    result.maxStreak = fc.getMaxStreak();
    result.totalStreakSteps = fc.getStreakSteps();
    result.maxMultiplier = fc.getMaxMultiplier();

    if (is_tracker) {
        const int N = simulation_steps;
        if (crashReason == CrashReason::HullStrike) {
            result.tracker_diag.loss_hull = 1;
        }

        result.prediction_score = computeSpanPredictionError(ticks);
        if (N > 0) {
            result.tracker_diag.vis_frac = static_cast<float>(vis_count) / N;
            result.tracker_diag.in_fit_ramp_frac = static_cast<float>(in_ramp_count) / N;
            if (spiral_ratio_count > 0) {
                result.tracker_diag.spiral_ratio =
                    static_cast<float>(spiral_ratio_accum / spiral_ratio_count);
            }
            const double duration_sec = N * (SIM_TIME_STEP_MSEC / 1000.0);
            if (duration_sec > 0.0) {
                result.tracker_diag.thrash_rate_pt = static_cast<float>(thrash_pt_count / duration_sec);
                result.tracker_diag.thrash_rate_rl = static_cast<float>(thrash_rl_count / duration_sec);
            }
        }
        if (!rangeSamples.empty()) {
            auto sorted_ranges = rangeSamples;
            std::sort(sorted_ranges.begin(), sorted_ranges.end());
            result.tracker_diag.range_min = static_cast<float>(sorted_ranges.front());
            result.tracker_diag.range_med = static_cast<float>(percentileSorted(sorted_ranges, 0.5));
            result.tracker_diag.range_p95 = static_cast<float>(percentileSorted(sorted_ranges, 0.95));
        }
        result.tracker_diag.closure_flips = closure_flips;
        result.tracker_diag.max_closure_rate = static_cast<float>(max_closure_rate);
        result.tracker_diag.max_lost_sight_run = max_lost_sight_run;
    }

    return result;
}

std::vector<ScenarioScore> computeScenarioScores(EvalResults& evalResults) {
    std::vector<ScenarioScore> scores;
    scores.reserve(evalResults.pathList.size());

    const AutocConfig& cfg = ConfigManager::getConfig();
    ScoringParams params;
    params.fitDistScaleBehind = cfg.fitDistScaleBehind;
    params.fitDistScaleAhead = cfg.fitDistScaleAhead;
    params.fitConeAngleDeg = cfg.fitConeAngleDeg;
    params.fitCoreRadius = cfg.fitCoreRadius;
    params.fitApexOffset = cfg.fitApexOffset;
    params.fitGoalAlong = cfg.fitGoalAlong;
    params.fitCoreAngleDeg = cfg.fitCoreAngleDeg;
    params.fitStreakThreshold = cfg.fitStreakThreshold;
    params.fitStreakRampSec = cfg.fitStreakRampSec;
    params.fitStreakMultiplierMax = cfg.fitStreakMultiplierMax;
    params.fitStreakDecayRatio = cfg.fitStreakDecayRatio;
    params.controlEffortSlewTau = cfg.controlEffortSlewTau;
    params.inavRcExpo = cfg.inavRcExpo;
    params.rabbitSpeedMin = cfg.rabbitSpeedMin;
    params.flightArena = evalResults.runConfig.flightArena;

    for (size_t i = 0; i < evalResults.pathList.size(); i++) {
        scores.push_back(computeSingleScenarioScore(
            evalResults.pathList.at(i),
            evalResults.tickList.at(i).ticks,
            evalResults.crashReasonList.at(i),
            params));
    }

    return scores;
}

double aggregateRawFitness(const std::vector<ScenarioScore>& scores) {
    double total = 0.0;
    for (const auto& s : scores) {
        total += s.score;  // Already negated (lower = better)
    }
    return total;
}

double aggregateControlEffort(const std::vector<ScenarioScore>& scores) {
    double total = 0.0;
    for (const auto& s : scores) {
        total += s.control_effort;  // >= 0 (lower = better)
    }
    return total;
}
