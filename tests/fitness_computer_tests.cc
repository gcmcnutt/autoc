#include <gtest/gtest.h>
#include <cmath>
#include <type_traits>
#include <vector>

#include "autoc/eval/cone_constants.h"
#include "autoc/eval/envelope_state.h"
#include "autoc/eval/fitness_computer.h"

namespace {

// Locked Unified Surface 2 (S2B) defaults (specs/045-m2-tracking/plan.md § Revision 2026-12-03).
constexpr double kBehindScale = 5.0;        // m (S_behind)
constexpr double kAheadScale = 2.0;         // m (S_ahead)
constexpr double kCrossSectionDeg = 45.0;   // deg (C)
constexpr double kCoreRadius = 0.0;         // m (d_core; 0 = S2B smooth dome)
constexpr double kApexOffset = 0.5;         // m (a_apex)
constexpr double kGoalAlong = -3.0;         // m (a_goal, 3 m behind target/rabbit)
constexpr double kCoreAngleDeg = 0.0;       // deg (theta_core; 0 = S2B smooth dome)
constexpr double kStreakThresh = 0.5;
constexpr int kStreakSteps = 100;           // 5.0 s at 20 Hz (50 ms)
constexpr double kStreakMultMax = 5.0;
constexpr double kStreakDecayRatio = 4.0;   // FitStreakDecayRatio

FitnessComputer makeDefaultS2B() {
    return FitnessComputer(kBehindScale, kAheadScale, kCrossSectionDeg,
                           kStreakThresh, kStreakSteps, kStreakMultMax,
                           kCoreRadius, kApexOffset, kGoalAlong,
                           kCoreAngleDeg, kStreakDecayRatio);
}

// S2A flat-ball configuration (pure .ini change, zero code change).
FitnessComputer makeS2A() {
    return FitnessComputer(/*distScaleBehind=*/4.5, /*distScaleAhead=*/1.0,
                           /*coneAngleDeg=*/30.0, kStreakThresh, kStreakSteps, kStreakMultMax,
                           /*coreRadius=*/1.0, /*apexOffset=*/0.5,
                           /*goalAlong=*/-3.0, /*coreAngleDeg=*/15.0,
                           kStreakDecayRatio);
}

// Independent reference implementation of Unified Surface 2.
double refScore(double along, double lat,
                double behindScale = kBehindScale,
                double aheadScale = kAheadScale,
                double crossSectionDeg = kCrossSectionDeg,
                double coreRadius = kCoreRadius,
                double apexOffset = kApexOffset,
                double goalAlong = kGoalAlong,
                double coreAngleDeg = kCoreAngleDeg) {
    const double l = std::fabs(lat);
    const double aRel = along - goalAlong;
    const double dG = std::hypot(aRel, l);
    const double rEff = std::max(0.0, dG - coreRadius);
    const double aAhead = std::max(0.0, aRel - coreRadius);
    const double zA = apexOffset + std::max(0.0, -along);
    const double theta = std::atan2(l, zA);
    const double thetaEff = std::max(0.0, theta - coreAngleDeg * M_PI / 180.0);
    const double cRad = crossSectionDeg * M_PI / 180.0;
    const double D = 1.0
                     + (rEff / behindScale) * (rEff / behindScale)
                     + (aAhead / aheadScale) * (aAhead / aheadScale)
                     + (thetaEff / cRad) * (thetaEff / cRad);
    return 1.0 / D;
}

}  // namespace

// ========================================================================
// Unified Surface 2 (S2B default + S2A configurable) scoring tests (045 Phase 0d)
// ========================================================================

TEST(FitnessComputer045, NamedDefaultConstantsMatchExplicitS2BAndNoSilentFallback) {
    // Constitution III/VII: FitnessComputer requires all 11 explicit arguments
    // (no silent 6-arg constructor) and EnvelopeState::advance requires all 4.
    static_assert(!std::is_constructible_v<FitnessComputer,
                                           double, double, double, double, int, double>,
                  "FitnessComputer must not allow silent 6-arg fallback construction");
    static_assert(std::is_constructible_v<FitnessComputer,
                                          double, double, double, double, int, double,
                                          double, double, double, double, double>,
                  "FitnessComputer must require all 11 explicit parameters");

    const FitnessComputer fromDefaults(
        FitnessComputer::kDefaultBehindScale,
        FitnessComputer::kDefaultAheadScale,
        FitnessComputer::kDefaultCrossSectionDeg,
        FitnessComputer::kDefaultStreakThreshold,
        FitnessComputer::kDefaultStreakStepsToMax,
        FitnessComputer::kDefaultStreakMultMax,
        FitnessComputer::kDefaultCoreRadius,
        FitnessComputer::kDefaultApexOffset,
        FitnessComputer::kDefaultGoalAlong,
        FitnessComputer::kDefaultCoreAngleDeg,
        FitnessComputer::kDefaultStreakDecayRatio);
    const FitnessComputer explicitArg = makeDefaultS2B();

    const std::pair<double, double> pts[] = {
        {-3.0, 0.0}, {-1.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, {-3.0, 5.0}, {-6.0, 5.0}, {-10.0, 0.0},
    };
    for (const auto& [a, l] : pts) {
        EXPECT_DOUBLE_EQ(fromDefaults.computeStepScore(a, l), explicitArg.computeStepScore(a, l));
    }
    EXPECT_DOUBLE_EQ(fromDefaults.getStreakDecayRatio(), kStreakDecayRatio);
}

TEST(FitnessComputer045, ConeConstantsDefaultMemberInitializersMatchS2B) {
    // Legacy 6-field initializer (e.g. un-regenerated nn_program_generated.cpp)
    // must populate the 5 Phase 0d fields with locked S2B defaults.
    const autoc::eval::ConeConstants legacy6{5.0, 2.0, 45.0, 0.5, 5.0, 5.0};
    EXPECT_DOUBLE_EQ(legacy6.distScaleBehind, kBehindScale);
    EXPECT_DOUBLE_EQ(legacy6.coreRadius, kCoreRadius);
    EXPECT_DOUBLE_EQ(legacy6.apexOffset, kApexOffset);
    EXPECT_DOUBLE_EQ(legacy6.goalAlong, kGoalAlong);
    EXPECT_DOUBLE_EQ(legacy6.coreAngleDeg, kCoreAngleDeg);
    EXPECT_DOUBLE_EQ(legacy6.streakDecayRatio, kStreakDecayRatio);

    const autoc::eval::ConeConstants def{};
    EXPECT_DOUBLE_EQ(def.distScaleBehind, kBehindScale);
    EXPECT_DOUBLE_EQ(def.distScaleAhead, kAheadScale);
    EXPECT_DOUBLE_EQ(def.coneAngleDeg, kCrossSectionDeg);
    EXPECT_DOUBLE_EQ(def.coreRadius, kCoreRadius);
    EXPECT_DOUBLE_EQ(def.apexOffset, kApexOffset);
    EXPECT_DOUBLE_EQ(def.goalAlong, kGoalAlong);
    EXPECT_DOUBLE_EQ(def.coreAngleDeg, kCoreAngleDeg);
    EXPECT_DOUBLE_EQ(def.streakDecayRatio, kStreakDecayRatio);
}

TEST(FitnessComputer045, S2BExactReferenceValuesAndCrashHullClearance) {
    const auto fc = makeDefaultS2B();
    const gp_vec3 tangent(1.0f, 0.0f, 0.0f);

    // Peak at (-3.0, 0): s == 1.000, ||grad s|| == 0.0.
    const auto peakTerms = fc.decomposeStepScore(-3.0, 0.0);
    EXPECT_DOUBLE_EQ(peakTerms.score, 1.0);
    EXPECT_DOUBLE_EQ(peakTerms.distTermSq, 0.0);
    EXPECT_DOUBLE_EQ(peakTerms.angleTermSq, 0.0);
    const gp_vec3 gPeak = fc.scoreGradientWorld(gp_vec3(-3.0f, 0.0f, 0.0f), tangent);
    EXPECT_TRUE(gPeak.allFinite());
    EXPECT_DOUBLE_EQ(static_cast<double>(gPeak.norm()), 0.0);

    // Crash-hull boundary (-1.0, 0): s ≈ 0.463 < 0.50 (clear of 1 m crash hull!).
    const double sNeg1 = fc.computeStepScore(-1.0, 0.0);
    EXPECT_NEAR(sNeg1, 1.0 / (1.0 + (2.0 / 5.0) * (2.0 / 5.0) + 1.0), 1e-12);
    EXPECT_NEAR(sNeg1, 0.462963, 1e-4);
    EXPECT_LT(sNeg1, kStreakThresh);

    // At target/rabbit (0.0, 0): s ≈ 0.277.
    const double sZero = fc.computeStepScore(0.0, 0.0);
    EXPECT_NEAR(sZero, refScore(0.0, 0.0), 1e-12);
    EXPECT_NEAR(sZero, 0.277008, 1e-4);

    // Ahead (+1.0, 0): s ≈ 0.177.
    const double sPos1 = fc.computeStepScore(1.0, 0.0);
    EXPECT_NEAR(sPos1, refScore(1.0, 0.0), 1e-12);
    EXPECT_NEAR(sPos1, 0.177305, 1e-4);

    // 022 gravity-fix check at l = 5.0 m: strictly below 0.50 streak threshold.
    const double sNeg3Lat5 = fc.computeStepScore(-3.0, 5.0);
    EXPECT_NEAR(sNeg3Lat5, refScore(-3.0, 5.0), 1e-12);
    EXPECT_NEAR(sNeg3Lat5, 0.28618, 1e-4);
    EXPECT_LT(sNeg3Lat5, kStreakThresh);

    const double sNeg6Lat5 = fc.computeStepScore(-6.0, 5.0);
    EXPECT_NEAR(sNeg6Lat5, refScore(-6.0, 5.0), 1e-12);
    EXPECT_NEAR(sNeg6Lat5, 0.32712, 1e-4);
    EXPECT_LT(sNeg6Lat5, kStreakThresh);

    // Behind-peak monotonic decay: (-6.0, 0) ≈ 0.735, (-10.0, 0) ≈ 0.338.
    const double sNeg6 = fc.computeStepScore(-6.0, 0.0);
    EXPECT_NEAR(sNeg6, 1.0 / (1.0 + (3.0 / 5.0) * (3.0 / 5.0)), 1e-12);
    EXPECT_NEAR(sNeg6, 0.735294, 1e-4);
    EXPECT_GT(sNeg6, kStreakThresh);

    const double sNeg10 = fc.computeStepScore(-10.0, 0.0);
    EXPECT_NEAR(sNeg10, 1.0 / (1.0 + (7.0 / 5.0) * (7.0 / 5.0)), 1e-12);
    EXPECT_NEAR(sNeg10, 0.337838, 1e-4);
    EXPECT_LT(sNeg10, kStreakThresh);

    // Continuity across a = 0+ on-axis (no cliff).
    const double sBehindEps = fc.computeStepScore(-0.01, 0.0);
    const double sAheadEps = fc.computeStepScore(+0.01, 0.0);
    EXPECT_NEAR(sBehindEps, sZero, 3e-3);
    EXPECT_NEAR(sAheadEps, sZero, 3e-3);
    EXPECT_GT(sBehindEps, sZero);
    EXPECT_GT(sZero, sAheadEps);

    // Monotonic decrease away from peak (-3.0, 0) in both directions.
    EXPECT_GT(fc.computeStepScore(-3.0, 0.0), fc.computeStepScore(-1.0, 0.0));
    EXPECT_GT(fc.computeStepScore(-1.0, 0.0), fc.computeStepScore(0.0, 0.0));
    EXPECT_GT(fc.computeStepScore(0.0, 0.0), fc.computeStepScore(1.0, 0.0));
    EXPECT_GT(fc.computeStepScore(-3.0, 0.0), fc.computeStepScore(-6.0, 0.0));
    EXPECT_GT(fc.computeStepScore(-6.0, 0.0), fc.computeStepScore(-10.0, 0.0));

    // Strictly positive everywhere in far field (outer funnel preserves guidance).
    EXPECT_GT(fc.computeStepScore(-50.0, 0.0), 0.0);
    EXPECT_GT(fc.computeStepScore(0.0, 50.0), 0.0);
    EXPECT_GT(fc.computeStepScore(50.0, 50.0), 0.0);
}

TEST(FitnessComputer045, S2AFlatBallModeHasUnitCoreAndCrashHullClearance) {
    const auto fc = makeS2A();
    const gp_vec3 tangent(1.0f, 0.0f, 0.0f);

    // Inside r <= 1.0 m around (-3.0, 0) AND theta <= 15 deg: s == 1.0, grad == 0.
    // Note: at a = -3.0, z_a = 3.5 m => l <= 3.5 * tan(15 deg) = 0.938 m.
    const gp_vec3 corePoints[] = {
        gp_vec3(-3.0f, 0.0f, 0.0f),       // goal center
        gp_vec3(-2.0f, 0.0f, 0.0f),       // front edge of 1 m ball (a_rel = +1.0)
        gp_vec3(-4.0f, 0.0f, 0.0f),       // rear edge of 1 m ball (a_rel = -1.0)
        gp_vec3(-3.0f, 0.8f, 0.0f),       // d_g = 0.8 <= 1.0, atan2(0.8, 3.5) = 12.88 deg <= 15 deg
        gp_vec3(-3.5f, 0.5f, -0.4f),      // d_g = 0.812 <= 1.0, l = 0.640, z_a = 4.0 => 9.09 deg <= 15 deg
    };

    for (const gp_vec3& p : corePoints) {
        const double a = static_cast<double>(p.dot(tangent));
        const double l = static_cast<double>((p - static_cast<gp_scalar>(a) * tangent).norm());
        const auto terms = fc.decomposeStepScore(a, l);
        EXPECT_DOUBLE_EQ(terms.score, 1.0) << "p=" << p.transpose();
        EXPECT_DOUBLE_EQ(terms.distTermSq, 0.0) << "p=" << p.transpose();
        EXPECT_DOUBLE_EQ(terms.angleTermSq, 0.0) << "p=" << p.transpose();

        const gp_vec3 g = fc.scoreGradientWorld(p, tangent);
        EXPECT_TRUE(g.allFinite()) << "p=" << p.transpose();
        EXPECT_DOUBLE_EQ(static_cast<double>(g.norm()), 0.0) << "p=" << p.transpose();
    }

    // Crash-hull boundary (-1.0, 0): r_eff = 1.0, a_ahead = 1.0 => D = 1 + (1/4.5)^2 + 1 = 2.04938 => s ≈ 0.488 < 0.50!
    const double sNeg1 = fc.computeStepScore(-1.0, 0.0);
    EXPECT_NEAR(sNeg1, refScore(-1.0, 0.0, 4.5, 1.0, 30.0, 1.0, 0.5, -3.0, 15.0), 1e-12);
    EXPECT_NEAR(sNeg1, 0.487952, 1e-4);
    EXPECT_LT(sNeg1, kStreakThresh);

    // Decompose invariant across S2A regimes.
    const std::pair<double, double> pts[] = {
        {-12.0, 4.0}, {-3.0, 2.0}, {-1.0, 0.0}, {0.0, 3.0}, {3.5, 2.5},
    };
    for (const auto& [a, l] : pts) {
        const auto t = fc.decomposeStepScore(a, l);
        EXPECT_NEAR(t.score, 1.0 / (1.0 + t.distTermSq + t.angleTermSq), 1e-12);
        EXPECT_NEAR(t.score, refScore(a, l, 4.5, 1.0, 30.0, 1.0, 0.5, -3.0, 15.0), 1e-10);
        EXPECT_EQ(t.ahead, a > 0.0);
    }
}

// ========================================================================
// Mars Climate Orbiter finite-difference verification of scoreGradientWorld
// ========================================================================

TEST(FitnessComputer045, ScoreGradientMatchesCentralFiniteDifferenceAcrossAllRegimes) {
    using Vec3d = Eigen::Matrix<double, 3, 1>;

    // Non-axis-aligned unit tangent so coordinate-projection bugs cannot hide.
    const Vec3d tangent_d = Vec3d(0.6, -0.48, 0.64).normalized();
    const gp_vec3 tangent(static_cast<gp_scalar>(tangent_d.x()),
                          static_cast<gp_scalar>(tangent_d.y()),
                          static_cast<gp_scalar>(tangent_d.z()));
    const Vec3d e1 = tangent_d.cross(Vec3d(0.0, 0.0, 1.0)).normalized();
    const Vec3d e2 = tangent_d.cross(e1).normalized();

    auto checkFiniteDifferences = [&](const FitnessComputer& fc, const char* label,
                                      const std::vector<Vec3d>& offsets) {
        auto scoreAt = [&](const Vec3d& p) {
            const double a = p.dot(tangent_d);
            const double l = (p - a * tangent_d).norm();
            return fc.decomposeStepScore(a, l).score;
        };

        constexpr double h = 1e-6;
        const Vec3d basis[3] = {Vec3d::UnitX(), Vec3d::UnitY(), Vec3d::UnitZ()};

        for (size_t idx = 0; idx < offsets.size(); ++idx) {
            const Vec3d& p = offsets[idx];
            const gp_vec3 pf(static_cast<gp_scalar>(p.x()),
                             static_cast<gp_scalar>(p.y()),
                             static_cast<gp_scalar>(p.z()));
            const gp_vec3 g = fc.scoreGradientWorld(pf, tangent);
            ASSERT_TRUE(g.allFinite()) << label << " NaN/Inf at idx=" << idx;

            Vec3d fd;
            for (int axis = 0; axis < 3; ++axis) {
                fd[axis] = (scoreAt(p + h * basis[axis]) - scoreAt(p - h * basis[axis])) / (2.0 * h);
            }

            const double tol = 1e-4 * fd.norm() + 1e-5;
            EXPECT_NEAR(static_cast<double>(g.x()), fd.x(), tol)
                << label << " idx=" << idx << " p=" << p.transpose();
            EXPECT_NEAR(static_cast<double>(g.y()), fd.y(), tol)
                << label << " idx=" << idx << " p=" << p.transpose();
            EXPECT_NEAR(static_cast<double>(g.z()), fd.z(), tol)
                << label << " idx=" << idx << " p=" << p.transpose();
        }
    };

    // 16 smooth 3D test points covering all regimes of S2B (and S2A):
    //   - at goal peak (-3, 0)
    //   - near goal behind & ahead on-axis
    //   - between goal and target (-1.5, 0) & crash-hull edge (-1.0, 0)
    //   - behind peak + 3D lateral (gravity-sag operating point & far field)
    //   - between goal and target + 3D lateral (a < 0, a_rel > 0, l > 0)
    //   - at origin (0, 0) on-axis (l = 0 => no a=0 angular kink!)
    //   - ahead of target on-axis (+1.0, 0) & (+4.0, 0)
    //   - ahead of target + 3D lateral
    //   - tiny distance from target (0.05, 0.02) — zero 1/d blowup!
    //   - far field behind + 3D lateral
    const std::vector<Vec3d> s2bOffsets = {
        -3.0 * tangent_d,                                    // 1. exact goal peak
        -3.5 * tangent_d,                                    // 2. slightly behind goal on-axis
        -2.5 * tangent_d,                                    // 3. slightly ahead of goal on-axis
        -1.0 * tangent_d,                                    // 4. crash-hull edge on-axis
        Vec3d::Zero(),                                       // 5. target origin (l=0, smooth!)
        1.0 * tangent_d,                                     // 6. ahead of target on-axis
        4.0 * tangent_d,                                     // 7. far ahead on-axis
        -3.0 * tangent_d + 1.8 * e1,                         // 8. gravity-sag operating point
        -3.0 * tangent_d + 0.4 * e1 - 0.3 * e2,              // 9. close 3D around goal
        -1.5 * tangent_d + 1.2 * e1 + 0.7 * e2,              // 10. between goal & target, 3D
        -6.0 * tangent_d + 5.0 * e1 - 3.0 * e2,              // 11. behind & wide 3D
        -10.0 * tangent_d + 2.0 * e1,                        // 12. far behind, narrow angle
        0.5 * tangent_d + 1.8 * e2,                          // 13. ahead + lateral
        3.0 * tangent_d + 4.0 * e1 + 2.0 * e2,               // 14. far ahead + 3D lateral
        -25.0 * tangent_d - 9.0 * e1 + 7.0 * e2,             // 15. far field 3D
        0.05 * tangent_d + 0.02 * e1,                        // 16. tiny d near target (no 1/d blowup)
    };
    const auto fcS2B = makeDefaultS2B();
    checkFiniteDifferences(fcS2B, "S2B", s2bOffsets);

    // Also verify S2A across core interior + outside-core regimes (14 points, avoiding kink boundaries).
    const std::vector<Vec3d> s2aOffsets = {
        -3.0 * tangent_d,                                    // 1. S2A core center
        -3.4 * tangent_d + 0.3 * e1 - 0.2 * e2,              // 2. S2A core interior 3D
        -1.0 * tangent_d,                                    // 3. S2A crash-hull edge
        -6.0 * tangent_d,                                    // 4. S2A behind on-axis
        -3.0 * tangent_d + 1.8 * e1,                         // 5. S2A gravity-sag op point
        -3.0 * tangent_d + 0.96 * e1,                        // 6. S2A inside r<=1, outside 15 deg (theta=15.34 deg)
        -1.5 * tangent_d + 1.2 * e1 + 0.7 * e2,              // 7. S2A between goal & target 3D
        -6.0 * tangent_d + 5.0 * e1 - 3.0 * e2,              // 8. S2A behind & wide 3D
        -10.0 * tangent_d + 1.5 * e1,                        // 9. S2A far behind inside 15 deg cone
        Vec3d::Zero(),                                       // 10. S2A target origin
        1.0 * tangent_d,                                     // 11. S2A ahead on-axis
        0.5 * tangent_d + 1.8 * e2,                          // 12. S2A ahead + lateral
        3.0 * tangent_d + 4.0 * e1 + 2.0 * e2,               // 13. S2A far ahead + 3D lateral
        -25.0 * tangent_d - 9.0 * e1 + 7.0 * e2,             // 14. S2A far field 3D
    };
    checkFiniteDifferences(makeS2A(), "S2A", s2aOffsets);

    // Explicitly verify the a = 0 seam outside the axis (a = 0, l = 5 m) on S2B:
    // - zero NaN/Inf
    // - lateral component matches central finite difference along e1
    // - one-sided along derivatives bracket the a=0 seam cleanly (Clarke subdifferential)
    auto scoreS2B = [&](const Vec3d& p) {
        const double a = p.dot(tangent_d);
        const double l = (p - a * tangent_d).norm();
        return fcS2B.decomposeStepScore(a, l).score;
    };
    constexpr double h = 1e-6;
    const Vec3d seam = 5.0 * e1;
    const gp_vec3 seam_f(static_cast<gp_scalar>(seam.x()),
                         static_cast<gp_scalar>(seam.y()),
                         static_cast<gp_scalar>(seam.z()));
    const gp_vec3 g_seam = fcS2B.scoreGradientWorld(seam_f, tangent);
    ASSERT_TRUE(g_seam.allFinite());
    const double fd_lat = (scoreS2B(seam + h * e1) - scoreS2B(seam - h * e1)) / (2.0 * h);
    EXPECT_NEAR(g_seam.cast<double>().dot(e1), fd_lat, 1e-4 * std::fabs(fd_lat) + 1e-5);
    const double leftSlope = (scoreS2B(seam) - scoreS2B(seam - h * tangent_d)) / h;
    const double rightSlope = (scoreS2B(seam + h * tangent_d) - scoreS2B(seam)) / h;
    EXPECT_LT(leftSlope, rightSlope);  // stepping behind widens cone => steeper backward pull on left
    const double seamAlongGrad = g_seam.cast<double>().dot(tangent_d);
    EXPECT_GE(seamAlongGrad, leftSlope - 1e-4);
    EXPECT_LE(seamAlongGrad, rightSlope + 1e-4);
}

TEST(FitnessComputer045, ScoreGradientIsStrictlyBoundedEverywhereNoSingularity) {
    const auto fc = makeDefaultS2B();
    const gp_vec3 tangent(1.0f, 0.0f, 0.0f);

    // Dense sweep across the entire domain including near origin, near goal peak,
    // and near a = 0 seam — verify zero NaN/Inf and max ||grad s|| < 0.40 /m for S2B.
    double maxNorm = 0.0;
    for (int ia = -200; ia <= 100; ++ia) {
        const double a = ia * 0.1;  // -20.0 m .. +10.0 m in 0.1 m steps
        for (int il = 0; il <= 100; ++il) {
            const double l = il * 0.1;  // 0.0 m .. 10.0 m in 0.1 m steps
            const gp_vec3 p(static_cast<gp_scalar>(a), static_cast<gp_scalar>(l), 0.0f);
            const gp_vec3 g = fc.scoreGradientWorld(p, tangent);
            ASSERT_TRUE(g.allFinite()) << "a=" << a << " l=" << l;
            maxNorm = std::max(maxNorm, static_cast<double>(g.norm()));
        }
    }
    // Also probe microscopic distances around origin and goal peak.
    for (double a : {-3.0 - 1e-6, -3.0, -3.0 + 1e-6, -1e-6, 0.0, 1e-6}) {
        for (double l : {0.0, 1e-7, 1e-4, 1e-2}) {
            const gp_vec3 p(static_cast<gp_scalar>(a), static_cast<gp_scalar>(l), 0.0f);
            const gp_vec3 g = fc.scoreGradientWorld(p, tangent);
            ASSERT_TRUE(g.allFinite()) << "a=" << a << " l=" << l;
            maxNorm = std::max(maxNorm, static_cast<double>(g.norm()));
        }
    }
    // S2B smooth dome stays comfortably bounded: 0.25 < max ||grad s|| < 0.40 /m.
    EXPECT_GT(maxNorm, 0.25);
    EXPECT_LT(maxNorm, 0.40);
}

// ========================================================================
// Asymmetric Leaky Streak tests (FitStreakDecayRatio = 4.0)
// ========================================================================

TEST(FitnessComputer045, LeakyStreakSingleGrazeAndFullDrain) {
    auto fc = makeDefaultS2B();
    fc.resetStreak();

    // Ramp to full over 100 ticks (5.0 s at 20 Hz).
    for (int i = 0; i < kStreakSteps; ++i) {
        fc.applyStreak(0.8);
    }
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 100.0);
    EXPECT_EQ(fc.getStreakCount(), 100);
    EXPECT_EQ(fc.getMaxStreak(), 100);
    EXPECT_EQ(fc.getStreakSteps(), 100);
    EXPECT_NEAR(fc.getStreakMultiplier(), 5.0, 1e-12);
    EXPECT_NEAR(fc.getMaxMultiplier(), 5.0, 1e-12);

    // Extra ticks while full stay clamped at 100 (no hidden over-accumulation).
    for (int i = 0; i < 20; ++i) {
        const double pts = fc.applyStreak(0.8);
        EXPECT_NEAR(pts, 0.8 * 5.0, 1e-12);
    }
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 100.0);

    // Single 50 ms graze: 100 -> 96, M: 5.0 -> 4.84.
    const double grazePts = fc.applyStreak(0.4);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 96.0);
    EXPECT_EQ(fc.getStreakCount(), 96);
    EXPECT_NEAR(fc.getStreakMultiplier(), 4.84, 1e-12);
    EXPECT_NEAR(grazePts, 0.4 * 4.84, 1e-12);

    // 24 more ticks outside (total 25 ticks = 1.25 s) drains 100 -> 0 cleanly.
    for (int i = 0; i < 23; ++i) {
        fc.applyStreak(0.4);
        EXPECT_GT(fc.getStreakLevel(), 0.0);
    }
    fc.applyStreak(0.4);  // 25th outside tick
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 0.0);
    EXPECT_EQ(fc.getStreakCount(), 0);
    EXPECT_NEAR(fc.getStreakMultiplier(), 1.0, 1e-12);

    // Further outside ticks stay clamped at 0.0 (never negative).
    const double floorPts = fc.applyStreak(0.2);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 0.0);
    EXPECT_NEAR(floorPts, 0.2 * 1.0, 1e-12);
}

TEST(FitnessComputer045, LeakyStreakThresholdBoundaryAndRecovery) {
    auto fc = makeDefaultS2B();
    fc.resetStreak();

    // Exactly at threshold (>= 0.5) builds streak.
    fc.applyStreak(0.50);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 1.0);
    EXPECT_EQ(fc.getStreakSteps(), 1);

    // Build to 10, graze once -> 6, rebuild 4 ticks -> back to 10.
    for (int i = 0; i < 9; ++i) fc.applyStreak(0.8);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 10.0);
    fc.applyStreak(0.499);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 6.0);
    for (int i = 0; i < 4; ++i) fc.applyStreak(0.8);
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 10.0);

    // Reset clears all diagnostics cleanly.
    fc.resetStreak();
    EXPECT_DOUBLE_EQ(fc.getStreakLevel(), 0.0);
    EXPECT_EQ(fc.getMaxStreak(), 0);
    EXPECT_EQ(fc.getStreakSteps(), 0);
    EXPECT_NEAR(fc.getMaxMultiplier(), 1.0, 1e-12);
}

TEST(FitnessComputer045, ExactStepForStepParityWithEnvelopeStateAt50ms) {
    auto fc = makeDefaultS2B();
    fc.resetStreak();
    autoc::eval::EnvelopeState env;
    env.reset();

    constexpr double kTickMsec = 50.0;
    constexpr double kRampSec = 5.0;  // 100 ticks * 50 ms

    // Complex trajectory: partial build, graze, rebuild past cap, sustain at cap,
    // double graze, recover, sustained drain to 0, extra outside, rebuild.
    std::vector<double> scores;
    scores.insert(scores.end(), 15, 0.8);   // build to 15
    scores.insert(scores.end(), 2, 0.3);    // decay -8 -> 7
    scores.insert(scores.end(), 110, 0.9);  // hit cap 100 & sustain 17 ticks
    scores.insert(scores.end(), 1, 0.45);   // single graze -> 96
    scores.insert(scores.end(), 2, 0.7);    // recover -> 98
    scores.insert(scores.end(), 30, 0.1);   // full drain -> 0 and stay 0
    scores.insert(scores.end(), 10, 0.6);   // rebuild -> 10

    for (size_t i = 0; i < scores.size(); ++i) {
        const double s = scores[i];
        fc.applyStreak(s);
        env.advance(s >= kStreakThresh, kTickMsec, kRampSec, kStreakDecayRatio);

        const double fcNorm = fc.getStreakLevel() / static_cast<double>(kStreakSteps);
        const double envNormDouble = env.accum_msec / (kRampSec * 1000.0);
        const double envNormFloat = static_cast<double>(env.normalizedSecs(kRampSec));

        EXPECT_NEAR(envNormDouble, fcNorm, 1e-12) << "tick " << i;
        EXPECT_NEAR(envNormFloat, fcNorm, 1e-6) << "tick " << i;

        const double envMult = 1.0 + (kStreakMultMax - 1.0) * envNormFloat;
        EXPECT_NEAR(envMult, fc.getStreakMultiplier(), 1e-5) << "tick " << i;
    }
}
