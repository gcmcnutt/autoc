#ifndef FITNESS_COMPUTER_H
#define FITNESS_COMPUTER_H

#include <algorithm>
#include <cmath>

#include "autoc/types.h"

// Point-accumulation fitness (022 → 045 Phase 0d, Unified Surface 2):
// Shifted smooth dome (S2B default, peak 3 m behind target/rabbit; configurable
// to flat-top ball S2A via FitCoreRadius/FitCoreAngleDeg) + offset apex +
// gentle outer funnel + asymmetric leaky streak.
//
// Given rabbit/target position r, unit path tangent t, and aircraft offset p = x - r:
//   a        = p · t                       // along-track (+ ahead, - behind)
//   l_vec    = p - a·t,   l = ‖l_vec‖ >= 0 // perpendicular (lateral) distance
//   a_rel    = a - a_goal                  // offset from goal peak (a_goal <= 0, default -3.0 m)
//   d_g      = hypot(a_rel, l)             // Euclidean distance to goal point r + a_goal·t
//
// Three continuous, bounded excess terms with cone apex offset +a_apex ahead of r:
//   r_eff     = max(0, d_g - d_core)
//   a_ahead   = max(0, a_rel - d_core)
//   z_a       = a_apex + max(0, -a)        // always >= a_apex > 0 (zero singularity!)
//   theta     = atan2(l, z_a)
//   theta_eff = max(0, theta - theta_core)
//
//   D     = 1 + (r_eff / S_behind)² + (a_ahead / S_ahead)² + (theta_eff / C)²
//   score = 1 / D
//
// Asymmetric leaky streak:
//   Inside  (stepPoints >= streakThreshold): streakLevel = min(streakLevel + 1, stepsToMax)
//   Outside (stepPoints <  streakThreshold): streakLevel = max(0, streakLevel - decayRatio)
//   multiplier = 1 + (multMax - 1) * (streakLevel / stepsToMax)
//
// See specs/045-m2-tracking/plan.md § Revision 2026-12-03 for the full derivation.
class FitnessComputer {
public:
    // Locked Unified Surface 2 (S2B) defaults (specs/045-m2-tracking/plan.md § Revision 2026-12-03).
    // Setting FitCoreRadius > 0 / FitCoreAngleDeg > 0 switches to S2A via .ini only.
    static constexpr double kDefaultBehindScale      = 5.0;   // m (S_behind)
    static constexpr double kDefaultAheadScale       = 2.0;   // m (S_ahead)
    static constexpr double kDefaultCrossSectionDeg  = 45.0;  // deg (C)
    static constexpr double kDefaultCoreRadius       = 0.0;   // m (d_core; 0 = S2B smooth dome, 1 = S2A flat ball)
    static constexpr double kDefaultApexOffset       = 0.5;   // m (a_apex, ahead of rabbit/target, > 0)
    static constexpr double kDefaultGoalAlong        = -3.0;  // m (a_goal, peak along-track offset <= 0)
    static constexpr double kDefaultCoreAngleDeg     = 0.0;   // deg (theta_core; 0 = S2B, 15 = S2A)
    static constexpr double kDefaultStreakThreshold  = 0.5;
    static constexpr int    kDefaultStreakStepsToMax = 100;   // 5.0 s at 20 Hz
    static constexpr double kDefaultStreakMultMax    = 5.0;
    static constexpr double kDefaultStreakDecayRatio = 4.0;   // FitStreakDecayRatio

    // Constitution III/VII: all 11 parameters are REQUIRED — no silent default
    // arguments. Use the named kDefault* constants above only when explicitly
    // constructing a reference fixture.
    FitnessComputer(double distScaleBehind, double distScaleAhead, double coneAngleDeg,
                    double streakThreshold, int streakStepsToMax, double streakMultMax,
                    double coreRadius, double apexOffset, double goalAlong,
                    double coreAngleDeg, double streakDecayRatio);

    // Compute step score from along-track and cross-track distances.
    // along: positive = ahead of rabbit/target, negative = behind (preferred)
    // lateralDist: perpendicular distance (always >= 0)
    // Returns: stepPoints in (0, 1], 1.0 at the goal peak (and throughout d_core if > 0).
    double computeStepScore(double along, double lateralDist) const;

    // 030 M11.wrap / 045 Phase 0d diagnostics — decompose stepScore into its terms
    // so callers can attribute "why score is low" (geom.too_far vs geom.angle vs ahead).
    // distTermSq  = (r_eff / distScaleBehind)² + (a_ahead / distScaleAhead)²
    // angleTermSq = (theta_eff / coneAngleRad)²
    // score       = 1 / (1 + distTermSq + angleTermSq)
    struct ScoreTerms {
        double score;       // 1 / (1 + distTermSq + angleTermSq)
        double distTermSq;  // (r_eff / S_behind)² + (a_ahead / S_ahead)²
        double angleTermSq; // (theta_eff / C)²
        bool ahead;         // along > 0 (chase forward of rabbit/target)
    };
    ScoreTerms decomposeStepScore(double along, double lateralDist) const;

    // 041 P2-2 / 045 Phase 0d — ∂score/∂position, WORLD frame, per metre.
    //
    // Exact closed-form gradient of Unified Surface 2:
    //   ∇D = (2·r_eff / S_behind²)·((p - a_goal·t) / d_g)
    //      + (2·a_ahead / S_ahead²)·t
    //      + (2·theta_eff / C²)·∇theta
    // where:
    //   ∇theta = (z_a / (l² + z_a²))·ê_l + 1_{a < 0}·(l / (l² + z_a²))·t
    //   ∇score = -(1 / D²)·∇D
    //
    // Because z_a = a_apex + max(0, -a) >= a_apex > 0 everywhere in R³,
    // ‖∇theta‖ = 1/sqrt(l² + z_a²) <= 1/a_apex — zero 1/d singularity anywhere,
    // and ∇score == 0 at the goal peak (and throughout d_core when > 0).
    gp_vec3 scoreGradientWorld(const gp_vec3& offset, const gp_vec3& tangent) const;

    // Update asymmetric leaky streak state and return stepPoints × streak_multiplier.
    //
    // Inside  (stepPoints >= threshold): streakLevel = min(streakLevel + 1, stepsToMax)
    // Outside (stepPoints <  threshold): streakLevel = max(0, streakLevel - decayRatio)
    double applyStreak(double stepPoints);

    // Reset streak and diagnostics (call at start of each scenario).
    void resetStreak();

    // Diagnostics & accessors
    double getStreakLevel() const { return streakLevel_; }
    double getMaxStreakLevel() const { return maxStreakLevel_; }
    double getStreakMultiplier() const {
        const double maxLevel = static_cast<double>(std::max(1, streakStepsToMax_));
        return 1.0 + (streakMultMax_ - 1.0) * (streakLevel_ / maxLevel);
    }
    int getMaxStreak() const { return static_cast<int>(std::lround(maxStreakLevel_)); }
    int getStreakSteps() const { return totalStreakSteps_; }
    int getStreakCount() const { return static_cast<int>(std::lround(streakLevel_)); }
    double getMaxMultiplier() const { return maxMultiplier_; }
    double getStreakThreshold() const { return streakThreshold_; }
    double getStreakDecayRatio() const { return streakDecayRatio_; }

private:
    double distScaleBehind_;   // m, outer radial distance scale (S_behind)
    double distScaleAhead_;    // m, ahead-of-goal distance scale (S_ahead)
    double coneAngleRad_;      // radians, angular excess scale (C)
    double coreRadius_;        // m, flat-top core radius around goal (d_core; 0 = S2B)
    double apexOffset_;        // m, cone apex offset ahead of rabbit/target (a_apex > 0)
    double goalAlong_;         // m, along-track goal peak offset (a_goal <= 0, default -3.0)
    double coreAngleRad_;      // radians, flat-top cone half-angle (theta_core; 0 = S2B)
    double streakThreshold_;
    int streakStepsToMax_;
    double streakMultMax_;
    double streakDecayRatio_;  // FitStreakDecayRatio (>= 0)

    // Per-scenario state
    double streakLevel_ = 0.0;
    double maxStreakLevel_ = 0.0;
    int totalStreakSteps_ = 0;
    double maxMultiplier_ = 1.0;
};

#endif
