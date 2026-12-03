#include "autoc/eval/fitness_computer.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr double kDegToRad = M_PI / 180.0;
}  // namespace

FitnessComputer::FitnessComputer(double distScaleBehind, double distScaleAhead, double coneAngleDeg,
                                 double streakThreshold, int streakStepsToMax, double streakMultMax,
                                 double coreRadius, double apexOffset, double goalAlong,
                                 double coreAngleDeg, double streakDecayRatio)
    : distScaleBehind_(distScaleBehind),
      distScaleAhead_(distScaleAhead),
      coneAngleRad_(coneAngleDeg * kDegToRad),
      coreRadius_(std::max(0.0, coreRadius)),
      apexOffset_(std::max(0.0, apexOffset)),
      goalAlong_(goalAlong),
      coreAngleRad_(std::max(0.0, coreAngleDeg) * kDegToRad),
      streakThreshold_(streakThreshold),
      streakStepsToMax_(std::max(1, streakStepsToMax)),
      streakMultMax_(streakMultMax),
      streakDecayRatio_(std::max(0.0, streakDecayRatio)) {}

double FitnessComputer::computeStepScore(double along, double lateralDist) const {
    return decomposeStepScore(along, lateralDist).score;
}

FitnessComputer::ScoreTerms FitnessComputer::decomposeStepScore(double along, double lateralDist) const {
    // 045 Phase 0d (Unified Surface 2 — S2B default / S2A via coreRadius, coreAngleDeg):
    //   a_rel     = a - goalAlong
    //   d_g       = hypot(a_rel, l)
    //   r_eff     = max(0, d_g - d_core)
    //   a_ahead   = max(0, a_rel - d_core)
    //   z_a       = a_apex + max(0, -a)
    //   theta     = atan2(l, z_a)
    //   theta_eff = max(0, theta - theta_core)
    //   D         = 1 + (r_eff / S_behind)² + (a_ahead / S_ahead)² + (theta_eff / C)²
    //   score     = 1 / D
    ScoreTerms t;
    t.ahead = (along > 0.0);

    const double lat = std::fabs(lateralDist);
    const double aRel = along - goalAlong_;
    const double dG = std::hypot(aRel, lat);

    const double rEff = std::max(0.0, dG - coreRadius_);
    const double aAhead = std::max(0.0, aRel - coreRadius_);
    const double zA = apexOffset_ + std::max(0.0, -along);
    const double theta = (lat > 0.0 || zA > 0.0) ? std::atan2(lat, zA) : 0.0;
    const double thetaEff = std::max(0.0, theta - coreAngleRad_);

    const double effBehind = rEff / distScaleBehind_;
    const double effAhead = aAhead / distScaleAhead_;
    const double effAngle = thetaEff / coneAngleRad_;

    t.distTermSq = effBehind * effBehind + effAhead * effAhead;
    t.angleTermSq = effAngle * effAngle;
    t.score = 1.0 / (1.0 + t.distTermSq + t.angleTermSq);
    return t;
}

double FitnessComputer::applyStreak(double stepPoints) {
    // Asymmetric leaky streak: builds +1/tick inside, decays -streakDecayRatio_/tick outside.
    // Clamped to [0.0, streakStepsToMax_].
    const double maxLevel = static_cast<double>(streakStepsToMax_);
    if (stepPoints >= streakThreshold_) {
        streakLevel_ = std::min(streakLevel_ + 1.0, maxLevel);
        totalStreakSteps_++;
    } else {
        streakLevel_ = std::max(0.0, streakLevel_ - streakDecayRatio_);
    }
    maxStreakLevel_ = std::max(maxStreakLevel_, streakLevel_);
    const double multiplier = getStreakMultiplier();
    maxMultiplier_ = std::max(maxMultiplier_, multiplier);
    return stepPoints * multiplier;
}

void FitnessComputer::resetStreak() {
    streakLevel_ = 0.0;
    maxStreakLevel_ = 0.0;
    totalStreakSteps_ = 0;
    maxMultiplier_ = 1.0;
}

// 041 P2-2 / 045 Phase 0d — exact closed-form gradient of Unified Surface 2.
gp_vec3 FitnessComputer::scoreGradientWorld(const gp_vec3& offset,
                                            const gp_vec3& tangent) const {
    using Vec3d = Eigen::Matrix<double, 3, 1>;
    const Vec3d p(static_cast<double>(offset.x()),
                  static_cast<double>(offset.y()),
                  static_cast<double>(offset.z()));
    const Vec3d t(static_cast<double>(tangent.x()),
                  static_cast<double>(tangent.y()),
                  static_cast<double>(tangent.z()));

    const double a = p.dot(t);
    const Vec3d lVec = p - a * t;
    const double l = lVec.norm();
    const double aRel = a - goalAlong_;
    const double dG = std::hypot(aRel, l);

    const double rEff = std::max(0.0, dG - coreRadius_);
    const double aAhead = std::max(0.0, aRel - coreRadius_);
    const double zA = apexOffset_ + std::max(0.0, -a);
    const double theta = (l > 0.0 || zA > 0.0) ? std::atan2(l, zA) : 0.0;
    const double thetaEff = std::max(0.0, theta - coreAngleRad_);

    // At the goal peak (or anywhere inside coreRadius / coreAngleDeg) all excess terms vanish.
    if (rEff <= 0.0 && aAhead <= 0.0 && thetaEff <= 0.0) {
        return gp_vec3::Zero();
    }

    const double effBehind = rEff / distScaleBehind_;
    const double effAhead = aAhead / distScaleAhead_;
    const double effAngle = thetaEff / coneAngleRad_;
    const double D = 1.0 + effBehind * effBehind + effAhead * effAhead + effAngle * effAngle;

    Vec3d gradD = Vec3d::Zero();

    // Radial excess term around goal point r + a_goal*t:
    //   (2 * r_eff / S_behind^2) * ((p - a_goal * t) / d_g)
    if (rEff > 0.0 && dG > 1e-12) {
        const Vec3d pGoal = p - goalAlong_ * t;
        gradD += (pGoal / dG) * (2.0 * rEff / (distScaleBehind_ * distScaleBehind_));
    }

    // Ahead-of-goal excess term: (2 * a_ahead / S_ahead^2) * t
    if (aAhead > 0.0) {
        gradD += t * (2.0 * aAhead / (distScaleAhead_ * distScaleAhead_));
    }

    // Angular excess term: (2 * theta_eff / C^2) * grad(theta)
    // where grad(theta) = (z_a / (l^2 + z_a^2)) * e_l + 1_{a < 0} * (l / (l^2 + z_a^2)) * t
    if (thetaEff > 0.0 && l > 1e-12) {
        const double denom = l * l + zA * zA;
        if (denom > 1e-18) {
            const Vec3d eL = lVec / l;
            Vec3d gradTheta = eL * (zA / denom);
            if (a < 0.0) {
                gradTheta += t * (l / denom);
            }
            gradD += gradTheta * (2.0 * thetaEff / (coneAngleRad_ * coneAngleRad_));
        }
    }

    // score = 1 / D  =>  grad(score) = -(1 / D^2) * grad(D)
    const Vec3d gradS = gradD * (-1.0 / (D * D));
    return gp_vec3(static_cast<gp_scalar>(gradS.x()),
                   static_cast<gp_scalar>(gradS.y()),
                   static_cast<gp_scalar>(gradS.z()));
}
