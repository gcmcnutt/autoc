#pragma once

#include <vector>
#include <cmath>          // 037: std::sqrt for the thr^2.5 energy curve
#include "autoc/types.h"
#include "autoc/eval/fitness_computer.h"
#include "autoc/rpc/crash_reason.h"
#include "autoc/eval/aircraft_state.h"   // AircraftState (computeSpanPredictionError)
#include "autoc/eval/arena.h"            // 041 P2-4 — ArenaEgressKind attribution
#include "autoc/rpc/protocol.h"          // CameraViewSample

// Forward declaration — full definition in rpc/protocol.h
struct EvalResults;

// Per-scenario fitness score (TrackerDiag + ScenarioScore) now live in
// autoc/rpc/protocol.h (re-exported via #include above) so EvalResultsLite can
// serialize ScenarioScore over RPC without circular includes.

// 045 perf #1 — ConfigManager-free scoring parameters so both the autoc parent
// (which reads ConfigManager) and the crrcsim worker (which only has WorkerInit)
// run the EXACT same computeSingleScenarioScore() implementation.
struct ScoringParams {
    double fitDistScaleBehind = 5.0;
    double fitDistScaleAhead = 2.0;
    double fitConeAngleDeg = 45.0;
    double fitCoreRadius = 0.0;
    double fitApexOffset = 0.5;
    double fitGoalAlong = -3.0;
    double fitCoreAngleDeg = 0.0;
    double fitStreakThreshold = 0.5;
    double fitStreakRampSec = 5.0;
    double fitStreakMultiplierMax = 5.0;
    double fitStreakDecayRatio = 4.0;
    double controlEffortSlewTau = 2.0;
    double inavRcExpo = 65.0;
    double rabbitSpeedMin = 8.0;
    autoc::eval::FlightArena flightArena;

    static ScoringParams fromWorkerInit(const WorkerInit& init) {
        ScoringParams p;
        p.fitDistScaleBehind = init.fitDistScaleBehind;
        p.fitDistScaleAhead = init.fitDistScaleAhead;
        p.fitConeAngleDeg = init.fitConeAngleDeg;
        p.fitCoreRadius = init.fitCoreRadius;
        p.fitApexOffset = init.fitApexOffset;
        p.fitGoalAlong = init.fitGoalAlong;
        p.fitCoreAngleDeg = init.fitCoreAngleDeg;
        p.fitStreakThreshold = init.fitStreakThreshold;
        p.fitStreakRampSec = init.fitStreakRampSec;
        p.fitStreakMultiplierMax = init.fitStreakMultiplierMax;
        p.fitStreakDecayRatio = init.fitStreakDecayRatio;
        p.controlEffortSlewTau = init.controlEffortSlewTau;
        p.inavRcExpo = init.inavRcExpo;
        p.rabbitSpeedMin = init.rabbitSpeedMin;
        p.flightArena = init.flightArena;
        return p;
    }
};

// 045 Phase 0d — per-tick composite control effort in post-expo physical rate
// y(u) = applyInavRcExpo(u, rcExpo) (Option A + throttle chatter):
//   e_t = (y_pt^2 + y_rl^2) + tau_s^2 * (dy_pt^2 + dy_rl^2 + du_th^2).
// Pure + inline so unit tests and computeSingleScenarioScore share one source of truth.
inline gp_fitness controlEffortStep(double y_pt, double y_rl,
                                    double dy_pt, double dy_rl, double du_th,
                                    double tau_s) {
    const double tau_s_sq = tau_s * tau_s;
    return static_cast<gp_fitness>(
        (y_pt * y_pt + y_rl * y_rl)
        + tau_s_sq * (dy_pt * dy_pt + dy_rl * dy_rl + du_th * du_th));
}

// Worst-case per-tick effort for crash padding: since applyInavRcExpo(±1, e) == ±1,
// |y_pt|=|y_rl|=1 and |dy_pt|=|dy_rl|=|du_th|=2 ->
// (1^2 + 1^2) + tau_s^2 * (2^2 + 2^2 + 2^2) = 2 + 12 * tau_s^2 (= 50.0 at tau_s=2.0).
inline gp_fitness controlEffortWorstPerTick(double tau_s) {
    return static_cast<gp_fitness>(2.0 + 12.0 * tau_s * tau_s);
}

// 035 FR-001b/R1 -- per-tick convex throttle energy. out_th in [-1,1] (tanh NN
// output) maps to a [0,1] throttle fraction. 037 (2026-06-09): curve is thr^2.5
// (was thr^2) -- real prop input power ~ throttle^2.5..3; 2.5 chosen as the
// closer-to-real "slightly different" curve. Still convex, >=0, lower=better.
// Pure + inline so the formula is unit-testable in isolation (energy_metric_tests).
inline gp_fitness throttleEnergyStep(gp_fitness out_th) {
    const gp_fitness thr = (out_th + static_cast<gp_fitness>(1.0)) * static_cast<gp_fitness>(0.5);
    return thr * thr * std::sqrt(thr);  // thr^2.5
}

// 045 perf #1 — Score ONE scenario with explicit ScoringParams (no ConfigManager).
// Shared single source of truth used by both worker-side EvalResultsLite scoring
// and parent-side computeScenarioScores(EvalResults&) for bitwise parity.
ScenarioScore computeSingleScenarioScore(const std::vector<Path>& path,
                                         const std::vector<EvalTick>& ticks,
                                         CrashReason crashReason,
                                         const ScoringParams& params);

// Compute per-scenario scores from EvalResults using point-accumulation fitness.
// Returns one ScenarioScore per scenario (path×wind combination).
std::vector<ScenarioScore> computeScenarioScores(EvalResults& evalResults);

// 038 US3 — aux span/closure-prediction error, i.e. the `prediction_score`
// lexicase axis. Exposed for test (2026-08-02) because the TICK PAIRING between
// the two arrays is a SILENT invariant: `cams[j]` is the view from tick `j+1`,
// since the initial pre-tick state is pushed to `states` with no matching
// camera view. Getting it wrong scores every forecast one tick late and nothing
// else notices — which is exactly what happened from 038 US3 until 2026-08-02.
// See SpanPrediction.PerfectPredictorScoresExactlyZero.
// 041 T022 — takes ONE series. Previously two parallel vectors reconciled with
// a `- 1` offset inside; see the definition for what that cost.
gp_fitness computeSpanPredictionError(const std::vector<EvalTick>& ticks);

// Aggregate: sum of per-scenario scores (already negated, lower is better).
double aggregateRawFitness(const std::vector<ScenarioScore>& scores);

// Aggregate: sum of per-scenario composite control effort (>= 0, lower is better).
double aggregateControlEffort(const std::vector<ScenarioScore>& scores);
