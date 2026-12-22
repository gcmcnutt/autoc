#pragma once

// 046 Phase 5B — All-attitude estimated airspeed from a frozen horizontal wind
// snapshot (shared between CRRCSim, unit tests, and Xiao firmware).
//
// Physics & sign convention (Mars Climate Orbiter verified against BOTH
// CRRCSim EOM01::ls_aux and INAV wind_estimator.c):
//   - `groundVelNedMps` is 3D ground velocity in NED (m/s).
//   - `windSnapshotNedMps` is the airmass velocity in NED (m/s, blowing TOWARD +dir):
//       tailwind: wind aligned with groundVel  => v_air < v_gnd
//       headwind: wind opposite to groundVel   => v_air > v_gnd
//     Therefore: v_air_ned = groundVelNedMps - (wind_N, wind_E, 0).
//   - Vertical wind component is STRICTLY zeroed (wind_z = 0). Real Flight 2
//     blackbox (2026-12-08, calm day) proved INAV's wind_estimator.c drifts
//     wind[2] to +2.44 m/s median / +6.82 m/s peak from nose-up angle-of-attack,
//     while freezing the pre-engage horizontal snapshot (wx, wy, 0) works cleanly
//     at all attitudes (climbs, dives, inverted, knife-edge) over 30-60 s spans.

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "autoc/types.h"

#ifndef ARDUINO
#include <random>
#endif

namespace autoc {
namespace eval {

// 1-sigma horizontal wind-estimate snapshot error (m/s per axis, 2.5σ clamped
// = ±3.75 m/s) modelling steady wind-estimator error + unmodeled gusts/thermals.
constexpr gp_scalar kWindEstimateErrorSigmaMps = static_cast<gp_scalar>(1.5);
constexpr gp_scalar kWindEstimateErrorClampSigma = static_cast<gp_scalar>(2.5);

// Hard sanity clamp on horizontal wind snapshot components (m/s) so a corrupted
// FC wind estimate on hardware can never blow up airspeed.
constexpr gp_scalar kMaxSanityWindMps = static_cast<gp_scalar>(15.0);

inline gp_vec3 sanitizeHorizontalWindSnapshot(gp_scalar wNorthMps, gp_scalar wEastMps) {
    if (!std::isfinite(static_cast<double>(wNorthMps))) wNorthMps = static_cast<gp_scalar>(0);
    if (!std::isfinite(static_cast<double>(wEastMps)))  wEastMps  = static_cast<gp_scalar>(0);
    const gp_scalar wn = std::max(-kMaxSanityWindMps, std::min(kMaxSanityWindMps, wNorthMps));
    const gp_scalar we = std::max(-kMaxSanityWindMps, std::min(kMaxSanityWindMps, wEastMps));
    return gp_vec3(wn, we, static_cast<gp_scalar>(0));
}

// All-attitude estimated airspeed magnitude (m/s) from 3D ground velocity and a
// frozen horizontal wind snapshot. Strictly ignores windSnapshotNedMps.z().
inline gp_scalar estimateAirspeedFromWindSnapshot(const gp_vec3& groundVelNedMps,
                                                  const gp_vec3& windSnapshotNedMps) {
    const gp_vec3 airVel(
        groundVelNedMps.x() - windSnapshotNedMps.x(),
        groundVelNedMps.y() - windSnapshotNedMps.y(),
        groundVelNedMps.z());
    const gp_scalar spd = airVel.norm();
    return std::isfinite(static_cast<double>(spd)) ? spd : static_cast<gp_scalar>(0);
}

// 046 Phase 5B — Xiao flight-span wind-snapshot latch state machine.
// Rules (operator 2026-12-09):
//   - Starts at (0, 0, 0) on arm; resets to (0, 0, 0) ONLY on disarm.
//   - Snapshots INAV's running horizontal wind estimate ONLY on a
//     LOITER (NAV_POSHOLD) -> AUTOC=Y rising edge when windValid is true.
//   - Persists across subsequent autoc spans (disengage does NOT clear it):
//       * Never engaged from LOITER => snapshot stays (0, 0, 0).
//       * Span 1 engaged from LOITER => latched; Span 2 from ACRO reuses it.
//       * Span 3 re-entered from LOITER => refreshes snapshot.
//   - Pitot is NOT consumed here (diagnostic cross-check only, never NN input).
struct WindSnapshotLatch {
    gp_vec3 snapshotNedMps = gp_vec3::Zero();
    bool preEngagePoshold = false;
    bool hasLatchedSnapshot = false;

    void onDisarm() {
        snapshotNedMps = gp_vec3::Zero();
        preEngagePoshold = false;
        hasLatchedSnapshot = false;
    }

    // Call each tick while autoc is NOT engaged.
    void observeIdle(bool isArmed, bool isPoshold) {
        if (!isArmed) {
            onDisarm();
            return;
        }
        preEngagePoshold = isPoshold;
    }

    // Call once on the autoc engage rising edge. Returns true iff snapshot updated.
    bool onAutocEngage(bool isPosholdNow, bool windValid,
                       gp_scalar estWindNorthMps, gp_scalar estWindEastMps) {
        const bool fromLoiter = preEngagePoshold || isPosholdNow;
        preEngagePoshold = false;
        if (fromLoiter && windValid) {
            snapshotNedMps = sanitizeHorizontalWindSnapshot(estWindNorthMps, estWindEastMps);
            hasLatchedSnapshot = true;
            return true;
        }
        return false;
    }
};

#ifndef ARDUINO
template <typename Rng>
inline gp_vec3 drawWindSnapshotErrorNed(
    Rng& rng,
    gp_scalar sigmaMps = kWindEstimateErrorSigmaMps,
    gp_scalar clampSigma = kWindEstimateErrorClampSigma) {
    if (sigmaMps <= static_cast<gp_scalar>(0)) {
        return gp_vec3::Zero();
    }
    std::normal_distribution<double> dist(0.0, static_cast<double>(sigmaMps));  // raw-ok: std::normal_distribution
    const gp_scalar lim = clampSigma * sigmaMps;
    const gp_scalar errN = std::max(-lim, std::min(lim, static_cast<gp_scalar>(dist(rng))));
    const gp_scalar errE = std::max(-lim, std::min(lim, static_cast<gp_scalar>(dist(rng))));
    return gp_vec3(errN, errE, static_cast<gp_scalar>(0));
}

inline gp_vec3 makeSimWindSnapshot(const gp_vec3& launchLocalAirmassNedMps,
                                   const gp_vec3& errorNedMps,
                                   bool enableError) {
    const gp_scalar wn = launchLocalAirmassNedMps.x() +
                         (enableError ? errorNedMps.x() : static_cast<gp_scalar>(0));
    const gp_scalar we = launchLocalAirmassNedMps.y() +
                         (enableError ? errorNedMps.y() : static_cast<gp_scalar>(0));
    return sanitizeHorizontalWindSnapshot(wn, we);
}
#endif

}  // namespace eval
}  // namespace autoc
