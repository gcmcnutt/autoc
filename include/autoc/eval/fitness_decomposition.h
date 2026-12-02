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
    double fitDistScaleBehind = 7.0;
    double fitDistScaleAhead = 0.5;
    double fitConeAngleDeg = 45.0;
    double fitStreakThreshold = 0.5;
    double fitStreakRampSec = 5.0;
    double fitStreakMultiplierMax = 5.0;
    autoc::eval::FlightArena flightArena;

    static ScoringParams fromWorkerInit(const WorkerInit& init) {
        ScoringParams p;
        p.fitDistScaleBehind = init.fitDistScaleBehind;
        p.fitDistScaleAhead = init.fitDistScaleAhead;
        p.fitConeAngleDeg = init.fitConeAngleDeg;
        p.fitStreakThreshold = init.fitStreakThreshold;
        p.fitStreakRampSec = init.fitStreakRampSec;
        p.fitStreakMultiplierMax = init.fitStreakMultiplierMax;
        p.flightArena = init.flightArena;
        return p;
    }
};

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
