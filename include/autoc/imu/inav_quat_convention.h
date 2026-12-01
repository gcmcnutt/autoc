// INAV quaternion → aerospace q_BE (body→world, NED/FRD) convention conversion.
//
// Background (see docs/COORDINATE_CONVENTIONS.md):
//
// INAV's AHRS publishes `orientation` as q_{NWU ← FLU} (`~/inav/src/main/flight/imu.c`),
// representing airframe body (FLU: +x forward, +y left, +z up) to earth (NWU: +X north,
// +Y west, +Z up). In this frame pitch is nose-down-positive and yaw is nose-left-positive
// (N→W), matching INAV's `attitude[]` and `gyroADCf[]`. Board alignment
// (`align_board_roll/pitch/yaw`) is already applied inside INAV before these values leave
// the FC, so the numbers arriving at xiao are airframe-body-frame — not board-frame.
//
// Our documented convention (docs/COORDINATE_CONVENTIONS.md) is aerospace
// NED / FRD / RHR: pitch positive = nose UP, roll positive = right-wing
// DOWN, yaw positive = nose RIGHT (N→E). Transforming both the world frame
// (NWU → NED) and the body frame (FLU → FRD) is a proper 180° rotation about
// the X axis (unit quaternion i = (0, 1, 0, 0), det = +1):
//   q_aerospace = i ⊗ q_inav ⊗ i⁻¹ = (w, +x, -y, -z)
//   ω_FRD       = i ⊗ ω_FLU  ⊗ i⁻¹ = (+p, -q, -r)
//   f_FRD       = i ⊗ f_FLU  ⊗ i⁻¹ = (+ax, -ay, -az)
//
// Bench verification on this FC (2026-04-19, post board-alignment 1700/0/900):
//   Nose up 30°:        raw qy = −0.2  → we want +0.26 (aerospace nose-up-pos)
//   Nose down 30°:      raw qy = +0.25 → we want −0.26
//   Right wing down 30°: raw qx = +0.2  → we want +0.26 (already correct)
//   Nose east 90°:      raw qz = −0.7  → we want +0.71 (aerospace N→E-pos)
//
// Mathematical validity: because q' = i ⊗ q ⊗ i⁻¹ is conjugation by a unit
// quaternion in SO(3) (NOT a reflection), it is a proper rotation that
// preserves Hamilton composition (q1' ⊗ q2' = (q1 ⊗ q2)') and satisfies
// dq'/dt = 0.5 · q' ⊗ ω_FRD with the matching body-rate flip (p, -q, -r).
// In Eigen, q * v_body = v_world and q.inverse() * v_world = v_body.

#pragma once

#include <autoc/types.h>

namespace autoc {
namespace imu {

// Convert an INAV-sent quaternion (q_{NWU ← FLU}, scalar-first (w, x, y, z))
// into an aerospace body→earth quaternion (q_{NED ← FRD}) via proper 180°
// X-axis conjugation i ⊗ q ⊗ i⁻¹ = (w, x, -y, -z).
//
// Input: INAV wire format q[0..3] = (w, x, y, z), scalar-first.
// Output: aerospace gp_quat (v_world = q * v_body, v_body = q.inverse() * v_world).
inline gp_quat inavQuatToAerospaceEB(const float q[4]) {
  // Conjugation by i = (0, 1, 0, 0): flip qy (pitch axis) and qz (yaw axis).
  gp_quat out(q[0], q[1], -q[2], -q[3]);
  if (out.norm() == 0.0f) {
    return gp_quat::Identity();
  }
  out.normalize();
  return out;
}

}  // namespace imu
}  // namespace autoc
