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
                                const FlightArena& arena = FlightArena{}) {
    // Angular offsets: scale toward 0.
    meta.entryHeadingOffset *= scale;
    meta.entryRollOffset *= scale;
    meta.entryPitchOffset *= scale;
    meta.windDirectionOffset *= scale;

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

    // 037 (operator 2026-06-10): craft variations are NOT ramped -- only the
    // ENV variations above (entry pose, wind, position) ramp as a difficulty
    // curriculum. Rationale: the ramp exists to keep a fresh random population
    // from being killed by UNFLYABLE difficulty before it learns the core task,
    // and that risk is environmental (extreme entry poses, big gusts), not the
    // airframe. A varied craft -- CG/drag/trim/thrust/control-effectiveness plus
    // the 037 actuator dynamics (servoSlew/thrustTau) -- is still
    // perfectly flyable; it is DIVERSITY, not difficulty. Ramping it would only
    // delay fleet-robustness training to the hard end of the env curriculum and
    // (for the dynamics) means physically-odd interpolation of a time constant.
    // So craft is present at its FULL drawn magnitude from gen 0: the base meta
    // already holds the full draws (generateCraftFromClassPRNG), so we leave the
    // craft fields UNTOUCHED here -- `scale` affects ONLY the env fields above.
    //
    // NOTE: future CAMERA variations (tracker mode) are the same category --
    // sensor/airframe diversity, not difficulty -- and should likewise NOT be
    // ramped when they land.
}

}  // namespace autoc::eval
