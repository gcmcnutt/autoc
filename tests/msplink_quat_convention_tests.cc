// T040/T042 — bench-derived harness for INAV quat → aerospace q_EB
// conversion used at the msplink boundary.
//
// Evidence (bench 2026-04-19, this FC, post-alignment-by-INAV):
//   Nose up 30°        : raw INAV qy = -0.2   → aerospace expects +sin(15°) = +0.26
//   Nose down 30°      : raw INAV qy = +0.25  → aerospace expects -0.26
//   Right wing down 30°: raw INAV qx = +0.2   → aerospace expects +0.26  (match)
//   Nose east 90°      : raw INAV qz = -0.7   → aerospace expects +sin(45°) = +0.71
//   Compound (nose up 30°, RWD 30°): raw (0.92, +0.26, -0.3, 0)
//                                    → aerospace (0.93, +0.25, +0.25, -0.07)
//
// Conclusion: raw INAV airframe-frame quat has qy and qz sign-inverted vs
// aerospace (qx and qw are already aerospace-compatible). The boundary
// transform is therefore (w, x, -y, -z).

#include <gtest/gtest.h>
#include <cmath>
#include <sstream>
#include <string>

#include "autoc/imu/inav_quat_convention.h"
#include "autoc/rpc/protocol.h"
#include "autoc/types.h"

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

// Return the body-frame FRD vector corresponding to world NED gravity (0,0,+1).
// In autoc/Eigen, q rotates body -> world (v_world = q * v_body), so
// world -> body is q.inverse() * v_world.
gp_vec3 bodyGravityFromQuat(const gp_quat& q_body_to_world) {
  const gp_vec3 world_gravity(0.0f, 0.0f, 1.0f);  // NED: Z down
  return q_body_to_world.inverse() * world_gravity;
}

float bodyGravityZFromQuat(const gp_quat& q_body_to_world) {
  return bodyGravityFromQuat(q_body_to_world).z();
}

// Extract aerospace pitch (nose-up positive) from q_EB.
float pitchDeg(const gp_quat& q_EB) {
  const float w = q_EB.w(), x = q_EB.x(), y = q_EB.y(), z = q_EB.z();
  float s = 2.0f * (w * y - x * z);
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  return std::asin(s) / kDegToRad;
}

// Extract aerospace roll (right-wing-down positive) from q_EB.
float rollDeg(const gp_quat& q_EB) {
  const float w = q_EB.w(), x = q_EB.x(), y = q_EB.y(), z = q_EB.z();
  return std::atan2(2.0f * (y * z + w * x),
                    w * w - x * x - y * y + z * z) / kDegToRad;
}

// Extract aerospace yaw (nose-right positive) from q_EB.
float yawDeg(const gp_quat& q_EB) {
  const float w = q_EB.w(), x = q_EB.x(), y = q_EB.y(), z = q_EB.z();
  return std::atan2(2.0f * (x * y + w * z),
                    w * w + x * x - y * y - z * z) / kDegToRad;
}

}  // namespace

// ----------------------------------------------------------------------------
// Contract tests — empirically-grounded expectations
// ----------------------------------------------------------------------------

TEST(InavQuatConvention, IdentityIsIdentity) {
  // Level attitude, nose north: INAV sends identity → we return identity.
  const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  gp_quat out = autoc::imu::inavQuatToAerospaceEB(q);
  EXPECT_NEAR(out.w(), 1.0f, 1e-6f);
  EXPECT_NEAR(out.x(), 0.0f, 1e-6f);
  EXPECT_NEAR(out.y(), 0.0f, 1e-6f);
  EXPECT_NEAR(out.z(), 0.0f, 1e-6f);
}

TEST(InavQuatConvention, PureNoseUpBenchSample) {
  // Bench 2026-04-19: physically hold nose up 30°. Raw INAV airframe quat
  // reads (1, 0, -0.2, 0) (qy negative in INAV's nose-down-positive pitch
  // convention). After our (w, x, -y, -z) boundary transform, qy flips to
  // positive and aerospace Euler extraction gives nose-up.
  const float s = std::sin(15.0f * kDegToRad);
  const float c = std::cos(15.0f * kDegToRad);
  const float q_raw[4] = {c, 0.0f, -s, 0.0f};  // INAV: nose-up with qy negative
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);

  EXPECT_NEAR(pitchDeg(q_eb), +30.0f, 1.0f)
      << "nose-up 30° should extract aerospace pitch +30° after qy flip";
  EXPECT_NEAR(rollDeg(q_eb), 0.0f, 1.0f);
  EXPECT_NEAR(yawDeg(q_eb), 0.0f, 1.0f);
}

TEST(InavQuatConvention, QyAndQzAreFlippedFromRaw) {
  // Transform spec: flip qy AND qz; pass qw and qx through. Verify
  // component-wise with a unit-normalized input.
  const float n = std::sqrt(0.64f + 0.01f + 0.04f + 0.09f);  // ≈ 0.883
  const float q_raw[4] = {0.8f / n, 0.1f / n, 0.2f / n, 0.3f / n};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);

  EXPECT_NEAR(q_eb.w(),  0.8f / n, 1e-4f);
  EXPECT_NEAR(q_eb.x(),  0.1f / n, 1e-4f);
  EXPECT_NEAR(q_eb.y(), -0.2f / n, 1e-4f);
  EXPECT_NEAR(q_eb.z(), -0.3f / n, 1e-4f);
}

TEST(InavQuatConvention, PureYawEastFlipsYawSign) {
  // Raw INAV yaw-east 90° has qz=-sin(45°) (yaw-N→W-positive in INAV).
  // After the boundary flip qz becomes +sin(45°), aerospace yaw +90°.
  const float s = std::sin(45.0f * kDegToRad);
  const float c = std::cos(45.0f * kDegToRad);
  const float q_raw[4] = {c, 0.0f, 0.0f, -s};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);

  EXPECT_NEAR(yawDeg(q_eb), +90.0f, 1.0f)
      << "nose-east should extract aerospace yaw +90° after qz flip";
  EXPECT_NEAR(pitchDeg(q_eb), 0.0f, 1.0f);
  EXPECT_NEAR(rollDeg(q_eb), 0.0f, 1.0f);
}

TEST(InavQuatConvention, PureRollRightWingDownPassesThrough) {
  // Raw INAV right-wing-down 30° has qx = +sin(15°), same sign as aerospace
  // (roll axis is nominally the same in both). Verify the boundary does
  // not touch qx.
  const float s = std::sin(15.0f * kDegToRad);
  const float c = std::cos(15.0f * kDegToRad);
  const float q_raw[4] = {c, s, 0.0f, 0.0f};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);

  EXPECT_NEAR(rollDeg(q_eb), +30.0f, 1.0f)
      << "right-wing-down 30° should extract aerospace roll +30°";
  EXPECT_NEAR(pitchDeg(q_eb), 0.0f, 1.0f);
  EXPECT_NEAR(yawDeg(q_eb), 0.0f, 1.0f);
}

TEST(InavQuatConvention, CompoundNoseUpRightWingDownBenchSample) {
  // Bench 2026-04-19: physically pitch up 30° + right wing down 30° (yaw 0).
  // Raw INAV quat observed ≈ (0.92, +0.26, -0.3, 0).
  // After (w, x, -y, -z): (0.92, +0.26, +0.3, 0).
  // Expected aerospace q_EB ZYX (pitch +30, roll +30, yaw 0):
  //   w = cos(15°)·cos(15°)                    = 0.933
  //   x = cos(15°)·sin(15°)                    = 0.250
  //   y = sin(15°)·cos(15°)                    = 0.250
  //   z = -sin(15°)·sin(15°)                   = -0.067
  const float c = std::cos(15.0f * kDegToRad);
  const float s = std::sin(15.0f * kDegToRad);
  const float w_aero =  c * c;
  const float x_aero =  c * s;
  const float y_aero =  s * c;
  const float z_aero = -s * s;

  // Raw INAV for same physical attitude: qy and qz flipped vs aerospace.
  const float q_raw[4] = {w_aero, x_aero, -y_aero, -z_aero};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);

  EXPECT_NEAR(pitchDeg(q_eb), +30.0f, 1.0f);
  EXPECT_NEAR(rollDeg(q_eb),  +30.0f, 1.0f);
  EXPECT_NEAR(yawDeg(q_eb),     0.0f, 1.0f);

  EXPECT_NEAR(q_eb.w(), w_aero, 1e-4f);
  EXPECT_NEAR(q_eb.x(), x_aero, 1e-4f);
  EXPECT_NEAR(q_eb.y(), y_aero, 1e-4f);
  EXPECT_NEAR(q_eb.z(), z_aero, 1e-4f);
}

TEST(InavQuatConvention, ZeroInputDoesNotNaN) {
  // Degenerate zero quat (shouldn't happen in practice but the function
  // handles it gracefully).
  const float q_raw[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);
  // Should fall back to identity.
  EXPECT_NEAR(q_eb.w(), 1.0f, 1e-6f);
  EXPECT_NEAR(q_eb.x(), 0.0f, 1e-6f);
  EXPECT_NEAR(q_eb.y(), 0.0f, 1e-6f);
  EXPECT_NEAR(q_eb.z(), 0.0f, 1e-6f);
}

TEST(InavQuatConvention, OutputIsUnitNormalized) {
  // Non-unit input should be normalized on output.
  const float q_raw[4] = {10.0f, 0.0f, 0.0f, 0.0f};
  gp_quat q_eb = autoc::imu::inavQuatToAerospaceEB(q_raw);
  EXPECT_NEAR(q_eb.norm(), 1.0f, 1e-5f);
}

TEST(InavQuatConvention, BodyGravityProjectionMatchesWorldToBodyInverse) {
  // Level: gravity (0,0,+1) NED projects to body (0,0,+1).
  EXPECT_NEAR(bodyGravityZFromQuat(gp_quat::Identity()), +1.0f, 1e-5f);

  // Nose up +30° around +Y: body +x tilts upward (-Z world), so gravity (+Z world)
  // has NEGATIVE body-x component (-sin(30°) = -0.5) and +cos(30°) body-z.
  const gp_quat q_pitch_up(Eigen::AngleAxis<gp_scalar>(30.0f * kDegToRad, gp_vec3::UnitY()));
  const gp_vec3 g_body_pitch = bodyGravityFromQuat(q_pitch_up);
  EXPECT_NEAR(g_body_pitch.x(), -0.5f, 1e-5f);
  EXPECT_NEAR(g_body_pitch.y(),  0.0f, 1e-5f);
  EXPECT_NEAR(g_body_pitch.z(),  std::cos(30.0f * kDegToRad), 1e-5f);

  // Right wing down +30° around +X: body +y tilts downward (+Z world), so gravity
  // has POSITIVE body-y component (+sin(30°) = +0.5).
  const gp_quat q_rwd(Eigen::AngleAxis<gp_scalar>(30.0f * kDegToRad, gp_vec3::UnitX()));
  const gp_vec3 g_body_roll = bodyGravityFromQuat(q_rwd);
  EXPECT_NEAR(g_body_roll.x(),  0.0f, 1e-5f);
  EXPECT_NEAR(g_body_roll.y(), +0.5f, 1e-5f);
  EXPECT_NEAR(g_body_roll.z(),  std::cos(30.0f * kDegToRad), 1e-5f);
}

// ----------------------------------------------------------------------------
// 045 F-15 — Direct Tait-Bryan RPY extraction (order & negative-yaw stability)
// ----------------------------------------------------------------------------

TEST(EvalResultsDumpRPY, TaitBryanOrderAndNegativeYawNoBranchFlip) {
  // Construct q = Rz(yaw) * Ry(pitch) * Rx(roll) with NEGATIVE yaw (-120°),
  // positive pitch (+25°), positive roll (+15°). Eigen's eulerAngles(2,1,0)
  // forces yaw into [0, pi] and flips pitch/roll by pi — quatToTaitBryanRPY
  // must recover the exact [roll, pitch, yaw] without any branch flip or swap.
  const float roll_rad  =  15.0f * kDegToRad;
  const float pitch_rad =  25.0f * kDegToRad;
  const float yaw_rad   = -120.0f * kDegToRad;

  const gp_quat q =
      gp_quat(Eigen::AngleAxis<gp_scalar>(yaw_rad,   gp_vec3::UnitZ())) *
      gp_quat(Eigen::AngleAxis<gp_scalar>(pitch_rad, gp_vec3::UnitY())) *
      gp_quat(Eigen::AngleAxis<gp_scalar>(roll_rad,  gp_vec3::UnitX()));

  const gp_vec3 rpy = quatToTaitBryanRPY(q);
  EXPECT_NEAR(rpy.x(), roll_rad,  1e-5f) << "element 0 must be roll";
  EXPECT_NEAR(rpy.y(), pitch_rad, 1e-5f) << "element 1 must be pitch (no pi flip at yaw < 0)";
  EXPECT_NEAR(rpy.z(), yaw_rad,   1e-5f) << "element 2 must be yaw (negative yaw preserved)";

  // Also verify EvalResults::dump() prints orientRPY in [roll, pitch, yaw] order.
  EvalResults res;
  ScenarioTicks sc;
  EvalTick tick;
  tick.state.setOrientation(q);
  sc.ticks.push_back(tick);
  res.tickList.push_back(sc);

  std::ostringstream os;
  res.dump(os);
  const std::string dumped = os.str();

  char expected[128];
  snprintf(expected, sizeof(expected), "orientRPY[%8.2f %8.2f %8.2f]",
           roll_rad, pitch_rad, yaw_rad);
  EXPECT_NE(dumped.find(expected), std::string::npos)
      << "EvalResults::dump() orientRPY mismatch; expected '" << expected
      << "' in:\n" << dumped;
}

// ----------------------------------------------------------------------------
// 045 F-14 — Xiao playback RC polarity (inverted pitch) & NN-unit unscaling
// ----------------------------------------------------------------------------

TEST(XiaoPlaybackDecode, PitchSignInvertedRollThrottleDirectAndClamped) {
  // Xiao writes MSP PWM: roll = 1500 + cmd*500, pitch = 1500 - cmd*500, throttle = 1500 + cmd*500.
  // Nose-up pitch (+0.6) -> rc_sent[1] = 1200 us -> renderer must decode +0.6 (not -0.6!).
  EXPECT_NEAR(xiaoRcToPitchCmd(1200.0f), +0.6f, 1e-6f);
  EXPECT_NEAR(xiaoRcToPitchCmd(1000.0f), +1.0f, 1e-6f);
  EXPECT_NEAR(xiaoRcToPitchCmd(1800.0f), -0.6f, 1e-6f);
  EXPECT_NEAR(xiaoRcToPitchCmd(2000.0f), -1.0f, 1e-6f);
  EXPECT_NEAR(xiaoRcToPitchCmd(1500.0f),  0.0f, 1e-6f);
  EXPECT_NEAR(xiaoRcToPitchCmd(800.0f),  +1.0f, 1e-6f);  // clamped

  // Roll & throttle are direct (+1 = 2000 us, -1 = 1000 us).
  EXPECT_NEAR(xiaoRcToRollCmd(1800.0f),     +0.6f, 1e-6f);
  EXPECT_NEAR(xiaoRcToRollCmd(1200.0f),     -0.6f, 1e-6f);
  EXPECT_NEAR(xiaoRcToThrottleCmd(2000.0f), +1.0f, 1e-6f);
  EXPECT_NEAR(xiaoRcToThrottleCmd(1000.0f), -1.0f, 1e-6f);
}

TEST(XiaoPlaybackDecode, NNUnitUnscalingMatchesPhysicalScaleConstants) {
  // 26 m target distance is stored as 1.0 NN unit -> must unscale to 26.0 m.
  EXPECT_NEAR(xiaoDistToMeters(1.0f), 26.0f, 1e-5f);
  EXPECT_NEAR(xiaoDistToMeters(0.5f), 13.0f, 1e-5f);
  // 16 m/s closing rate is stored as 1.0 NN unit -> must unscale to 16.0 m/s (sign preserved).
  EXPECT_NEAR(xiaoClosingRateToMps(+1.0f), +16.0f, 1e-5f);
  EXPECT_NEAR(xiaoClosingRateToMps(-0.5f),  -8.0f, 1e-5f);
  // Cruise speed (Layout v7: kCruiseSpeed_mps = 15.5 m/s) is stored as 1.0 NN unit.
  EXPECT_NEAR(xiaoAirspeedToMps(1.0f), kCruiseSpeed_mps, 1e-5f);
  EXPECT_NEAR(xiaoAirspeedToMps(1.5f), 1.5f * kCruiseSpeed_mps, 1e-5f);
}
