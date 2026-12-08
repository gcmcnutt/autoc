#pragma once

// 030 V1.5 priming (2026-05-08) — pure helper that applies the
// variation-ramp scale factor to a ScenarioMetadata's entry offsets in
// place. Extracted from autoc.cc::populateVariationOffsets so workers can
// run the same scaling locally on cached base metas (ScenarioMetadata
// pre-populated at full scale, sent once via WorkerInit).
//
// Callers MUST already have meta.entry*Offset / meta.entrySpeedFactor /
// meta.windDirectionOffset / meta.entry{North,East,Alt}Offset populated
// at FULL SCALE (i.e. as drawn from the joint-PRNG variation table at
// startup with scale=1.0). This function does the per-eval scaling +
// position clamp; identical formula to the legacy populateVariationOffsets
// so byte-equivalent training fitness is preserved.

#include <algorithm>
#include <cmath>

#include "autoc/eval/aircraft_state.h"  // SIM_INITIAL_ALTITUDE
#include "autoc/eval/arena.h"           // FlightArena
#include "autoc/rpc/scenario_metadata.h"
#include "autoc/types.h"  // gp_scalar

namespace autoc::eval {

// 045 F-07: Arena-derived entry position safe bounds (replaces stale hardcoded
// ENTRY_SAFE_ALT_MIN/MAX (+3/-80) that predated the -55 m / [25, 105] m AGL
// arena). Margins keep entry dither comfortably inside the hard arena walls
// so no scenario starts at or beyond egress.
inline constexpr double kEntrySafeHorizontalMargin_m = 15.0;  // raw-ok: arena geometry
inline constexpr double kEntrySafeVerticalMargin_m   = 10.0;  // raw-ok: arena geometry

struct EntrySafeBounds {
    double maxRadius_m;   // >= 0, horizontal distance cap from virtual origin
    double minAltNed_m;   // <= 0, highest allowed NED z offset (most negative = closest to ceiling)
    double maxAltNed_m;   // >= 0, lowest allowed NED z offset (most positive = closest to floor)
};

inline EntrySafeBounds computeEntrySafeBounds(const FlightArena& arena) {
    const double armAgl_m = -static_cast<double>(SIM_INITIAL_ALTITUDE);  // 55.0 m AGL
    const double upClearance_m = static_cast<double>(arena.ceiling_agl_m) - armAgl_m;
    const double downClearance_m = armAgl_m - static_cast<double>(arena.floor_agl_m);
    return EntrySafeBounds{
        std::max(0.0, static_cast<double>(arena.radius_m) - kEntrySafeHorizontalMargin_m),
        -std::max(0.0, upClearance_m - kEntrySafeVerticalMargin_m),
        std::max(0.0, downClearance_m - kEntrySafeVerticalMargin_m),
    };
}

inline void applyVariationScale(ScenarioMetadata& meta, gp_scalar scale,
                                const FlightArena& arena = FlightArena{},
                                bool rampWind = true) {
    // Angular offsets: scale toward 0.
    // 046-t2: In tracker mode with shared M1 wind (TrackerChaseUseSourceScenarioSeed=1),
    // callers pass rampWind=false so windDirectionOffset stays at full scale (1.0)
    // matching the recorded M1 source airspace from Gen 1, while chase's independent
    // entry pose/position dither and crash penalties ramp cleanly via VariationRampStep.
    meta.entryHeadingOffset *= scale;
    meta.entryRollOffset *= scale;
    meta.entryPitchOffset *= scale;
    if (rampWind) {
        meta.windDirectionOffset *= scale;
    }

    // Speed factor: interpolate from 1.0 (nominal) toward the base value.
    // At scale=0 → 1.0; at scale=1 → base value.
    meta.entrySpeedFactor = 1.0 + scale * (meta.entrySpeedFactor - 1.0);

    // Position offsets: scale and clamp to arena-derived safe bounds.
    const EntrySafeBounds bounds = computeEntrySafeBounds(arena);
    double northScaled = meta.entryNorthOffset * scale;
    double eastScaled = meta.entryEastOffset * scale;
    double altScaled = meta.entryAltOffset * scale;

    // Horizontal radius clamp.
    double horizDist = std::sqrt(northScaled * northScaled + eastScaled * eastScaled);
    if (horizDist > bounds.maxRadius_m && horizDist > 0.0) {
        double clampFactor = bounds.maxRadius_m / horizDist;
        northScaled *= clampFactor;
        eastScaled *= clampFactor;
    }
    // Altitude clamp (NED: Down is +, minAltNed_m <= 0 <= maxAltNed_m).
    altScaled = std::clamp(altScaled, bounds.minAltNed_m, bounds.maxAltNed_m);

    meta.entryNorthOffset = northScaled;
    meta.entryEastOffset = eastScaled;
    meta.entryAltOffset = altScaled;
}

// 046 FR-005b — Target-anchored, arena-clamped chase spawn offsets (NED meters).
// Anchors nominal chase launch `1.5 * effectiveTrail_m` BEHIND target's initial
// position along its initial velocity direction (falling back to +X North when
// target speed < 0.5 m/s, matching CRRCSim's due-South -X launch convention), then
// adds chase's own independent entry dither and clamps inside computeEntrySafeBounds.
struct ChaseSpawnOffsetsNed {
    double north_m;  // raw-ok: host/FDM NED meters matching ScenarioMetadata::entry*Offset
    double east_m;   // raw-ok: host/FDM NED meters matching ScenarioMetadata::entry*Offset
    double alt_m;    // raw-ok: host/FDM NED meters matching ScenarioMetadata::entry*Offset
};

inline ChaseSpawnOffsetsNed computeTrackerChaseSpawnOffsets(
    const gp_vec3& targetPos0,
    const gp_vec3& targetVel0,
    gp_scalar effectiveTrail_m,
    double chaseNorthOffset_m,  // raw-ok: ScenarioMetadata entry offset (m)
    double chaseEastOffset_m,   // raw-ok: ScenarioMetadata entry offset (m)
    double chaseAltOffset_m,    // raw-ok: ScenarioMetadata entry offset (m)
    const FlightArena& arena) {
    // Behind unit vector = -vel_unit (fallback +X North for due-South launch).
    gp_vec3 behindDir(static_cast<gp_scalar>(1.0), static_cast<gp_scalar>(0.0), static_cast<gp_scalar>(0.0));
    const gp_scalar vNorm = targetVel0.norm();
    if (vNorm >= static_cast<gp_scalar>(0.5)) {
        behindDir = -targetVel0 / vNorm;
    }
    const gp_vec3 anchor = targetPos0 + behindDir * (static_cast<gp_scalar>(1.5) * effectiveTrail_m);

    double north = static_cast<double>(anchor.x()) + chaseNorthOffset_m;  // raw-ok: SI meters
    double east  = static_cast<double>(anchor.y()) + chaseEastOffset_m;   // raw-ok: SI meters
    double alt   = static_cast<double>(anchor.z()) + chaseAltOffset_m;    // raw-ok: SI meters

    const EntrySafeBounds bounds = computeEntrySafeBounds(arena);
    const double horizDist = std::sqrt(north * north + east * east);      // raw-ok: SI meters
    if (horizDist > bounds.maxRadius_m && horizDist > 0.0) {
        const double clampFactor = bounds.maxRadius_m / horizDist;        // raw-ok: ratio
        north *= clampFactor;
        east *= clampFactor;
    }
    alt = std::clamp(alt, bounds.minAltNed_m, bounds.maxAltNed_m);
    return ChaseSpawnOffsetsNed{north, east, alt};
}

}  // namespace autoc::eval
