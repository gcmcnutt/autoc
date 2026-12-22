#ifndef AUTOC_EVAL_CONE_CONSTANTS_H
#define AUTOC_EVAL_CONE_CONSTANTS_H

// 041 P5-3 / 045 Phase 0d (2026-12-03) — the tracking-tube + leaky-streak
// constants, as a value the firmware can carry.
//
// WHY THIS EXISTS. SCORE_GRAD_* is an exact closed form over the virtual
// target's geometry, so the xiao can compute it in flight — but only if it
// knows the scoring surface the objective was shaped with. On the desktop these
// numbers come from the .ini through ConfigManager; the firmware has no
// ConfigManager, so nn2cpp bakes them beside the arena template (the same
// mechanism, for the same reason, as 039 D5).
//
// Locked Phase 0d defaults match specs/045-m2-tracking/plan.md § Revision
// 2026-12-03 so any legacy 6-field aggregate initializer in an un-regenerated
// nn_program_generated.cpp still compiles cleanly with safe non-zero defaults
// (especially apexOffset > 0). tools/nn2cpp always emits all 11 fields
// explicitly from the run's .ini.
//
// ⚠️ These must match the run that produced the genome. A policy evolved
// against one surface and flown against another sees a gradient pointing
// somewhere its training never rewarded — silent, and only visible as bad
// tracking.

namespace autoc {
namespace eval {

struct ConeConstants {
    double distScaleBehind     = 5.0;   // m, outer radial distance scale (S_behind)
    double distScaleAhead      = 2.0;   // m, ahead-of-goal distance scale (S_ahead)
    double coneAngleDeg        = 45.0;  // deg, angular excess scale (C)
    double streakThreshold     = 0.5;   // min stepPoints to build the streak
    double streakRampSec       = 5.0;   // seconds to reach the max multiplier
    double streakMultiplierMax = 5.0;   // max streak multiplier
    // Phase 0d (Unified Surface 2 — S2B default; S2A via coreRadius/coreAngleDeg)
    double coreRadius          = 0.0;   // m (d_core; 0 = S2B smooth dome, 1 = S2A flat ball)
    double apexOffset          = 0.5;   // m (a_apex), apex offset ahead of rabbit/target (> 0)
    double goalAlong           = -3.0;  // m (a_goal), along-track goal peak offset (<= 0)
    double coreAngleDeg        = 0.0;   // deg (theta_core; 0 = S2B, 15 = S2A)
    double streakDecayRatio    = 4.0;   // FitStreakDecayRatio, outside decay / inside build
};

}  // namespace eval
}  // namespace autoc

#endif  // AUTOC_EVAL_CONE_CONSTANTS_H
