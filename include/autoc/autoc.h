#ifndef AUTOC_H
#define AUTOC_H

#include <vector>

#include "autoc/types.h"
#include "autoc/nn/topology.h"

// Forward declarations
struct WorkerContext;

// ========================================================================
// FITNESS (022): Point-accumulation with ellipsoidal scoring surface
// See specs/022-tracking-cone-fitness/spec.md
// Config params: FitBehindScale, FitAheadScale, FitCrossScale, etc. in autoc.ini
// ========================================================================

// 045 F-07: Entry position safe bounds are now derived from the active
// FlightArena (radius - 15 m, floor/ceiling inset 10 m relative to
// SIM_INITIAL_ALTITUDE) via autoc::eval::computeEntrySafeBounds() in
// include/autoc/eval/scenario_meta_apply.h — replacing the stale hardcoded
// ENTRY_SAFE_RADIUS / ENTRY_SAFE_ALT_MIN (+3m) / ENTRY_SAFE_ALT_MAX (-80m)
// macros from the pre-041 -25 m start altitude era.

// 033 cleanup: windSeed removed from both structs. Per-class PRNG seeds
// (wind, rabbit, entry, craft, camera) are derived ON THE WORKER from
// ScenarioMetadata.scenarioSeed via autoc::util::deriveClassSubSeeds().
// These autoc-internal types now carry only the indexing data needed to
// build the per-individual scenario library.
struct WindScenarioConfig {
  int windVariantIndex = 0;
};

struct ScenarioDescriptor {
  std::vector<std::vector<Path>> pathList;
  std::vector<WindScenarioConfig> windScenarios;
  int pathVariantIndex = -1;   // -1 = unset/aggregated
  int windVariantIndex = -1;   // -1 = unset/aggregated
};

// Global aircraft state used by the evaluation loop
extern AircraftState aircraftState;

#endif
