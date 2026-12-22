#pragma once

// 047 T035 (FR-018, FR-020) — Cereal-free, ARM-portable virtual target
// representation shared by desktop nn2cpp (--mode m2), unit tests, and
// Xiao firmware (xiaoblesense_m2_sim).
//
// See specs/047-sim-plant-m2-flight/data-model.md §4 and
// specs/047-sim-plant-m2-flight/contracts/nn2cpp-m2-export.md §2.

#include <cmath>
#include <cstdint>

#include "autoc/eval/source_trajectory.h"
#include "autoc/types.h"

#ifndef ARDUINO
#include <algorithm>
#include <array>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "autoc/eval/wind_variation.h"
#endif

namespace autoc::eval {

constexpr int kEmbeddedVirtualTargetCount = 6;
constexpr gp_scalar kPackedTargetPosScale = static_cast<gp_scalar>(128.0);     // 7.8125 mm res, ±256 m range
constexpr gp_scalar kPackedTargetPosMaxM = static_cast<gp_scalar>(250.0);      // fail-loud guard (< ±256 m)
constexpr gp_scalar kPackedTargetQuatScale = static_cast<gp_scalar>(32767.0);  // ~3.05e-5 res

// Compact, Flash-only (const) per-tick target pose — 14 B/sample (0 B RAM).
struct PackedTargetSample {
    int16_t pos_ned[3];    // virtual NED m × kPackedTargetPosScale
    int16_t quat_wxyz[4];  // unit Hamilton quat × kPackedTargetQuatScale
};
static_assert(sizeof(PackedTargetSample) == 14,
              "PackedTargetSample must be exactly 14 bytes for Xiao Flash budget");

struct EmbeddedVirtualTarget {
    int32_t source_scenario_index;     // exact M1 scenario index in 0..293
    int16_t path_variant_index;        // course slot 0..5
    int16_t wind_variant_index;        // source wind variant index
    float wind_speed_mps;              // raw-ok: Flash-packed provenance field (data-model.md §4)
    uint16_t sample_count;             // number of 20 Hz ticks
    const PackedTargetSample* samples; // pointer to const Flash array
};

inline bool packTargetSample(const gp_vec3& pos_ned,
                             const gp_quat& orient,
                             PackedTargetSample& out) {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(pos_ned[i]) || std::abs(pos_ned[i]) > kPackedTargetPosMaxM) {
            return false;
        }
        const gp_scalar scaled = std::round(pos_ned[i] * kPackedTargetPosScale);
        if (scaled < static_cast<gp_scalar>(-32767) || scaled > static_cast<gp_scalar>(32767)) {
            return false;
        }
        out.pos_ned[i] = static_cast<int16_t>(scaled);
    }
    gp_quat q = orient;
    const gp_scalar qn = q.norm();
    if (!std::isfinite(qn) || qn < static_cast<gp_scalar>(1e-6)) {
        return false;
    }
    q = q.normalized();
    const gp_scalar comps[4] = {q.w(), q.x(), q.y(), q.z()};
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(comps[i])) {
            return false;
        }
        gp_scalar s = std::round(comps[i] * kPackedTargetQuatScale);
        if (s < static_cast<gp_scalar>(-32767)) s = static_cast<gp_scalar>(-32767);
        if (s > static_cast<gp_scalar>(32767)) s = static_cast<gp_scalar>(32767);
        out.quat_wxyz[i] = static_cast<int16_t>(s);
    }
    return true;
}

inline SourceTickSample unpackTargetSample(const PackedTargetSample& packed,
                                           double simTimeMsec = 0.0) {  // raw-ok: SourceTickSample::simTimeMsec boundary
    SourceTickSample out{};
    out.simTimeMsec = simTimeMsec;
    const gp_scalar invPos = static_cast<gp_scalar>(1.0) / kPackedTargetPosScale;
    out.position = gp_vec3(
        static_cast<gp_scalar>(packed.pos_ned[0]) * invPos,
        static_cast<gp_scalar>(packed.pos_ned[1]) * invPos,
        static_cast<gp_scalar>(packed.pos_ned[2]) * invPos);
    const gp_scalar invQ = static_cast<gp_scalar>(1.0) / kPackedTargetQuatScale;
    gp_quat q(
        static_cast<gp_scalar>(packed.quat_wxyz[0]) * invQ,
        static_cast<gp_scalar>(packed.quat_wxyz[1]) * invQ,
        static_cast<gp_scalar>(packed.quat_wxyz[2]) * invQ,
        static_cast<gp_scalar>(packed.quat_wxyz[3]) * invQ);
    if (q.norm() > static_cast<gp_scalar>(1e-6)) {
        q.normalize();
    } else {
        q = gp_quat::Identity();
    }
    out.orientation = q;
    out.velocity = gp_vec3::Zero();
    return out;
}

#ifndef ARDUINO

// Deterministic realized horizontal wind speed (m/s) for a source scenario
// derived from its recorded scenarioSeed (matching worker WindClassDraws).
inline gp_scalar computeScenarioWindSpeedMps(uint64_t scenarioSeed,
                                             double windSpeedMinMps,  // raw-ok: ini double
                                             double windSpeedMaxMps) {  // raw-ok: ini double
    const double lo = (windSpeedMinMps >= 0.0 && windSpeedMaxMps >= windSpeedMinMps) ? windSpeedMinMps : 0.0;  // raw-ok: host-side SI wind
    const double hi = (windSpeedMinMps >= 0.0 && windSpeedMaxMps >= windSpeedMinMps) ? windSpeedMaxMps : 7.0;  // raw-ok: host-side SI wind
    const WindClassDraws wd = windClassDrawsForScenario(scenarioSeed, 0.0);
    return static_cast<gp_scalar>(lerp(lo, hi, wd.envelope.uSpeed));
}

// Deterministic 6-of-294 selection contract (contracts/nn2cpp-m2-export.md §2).
// Auto-selection (explicitScenarioIndices empty): for each course slot 0..5,
// retain trajectories with samples.size() >= max(MIN_SCENARIO_TICKS,
// int(0.90 * slot_max_ticks)), and select the lowest realized horizontal wind
// speed (tie-break by smallest sourceScenarioIndex). Preserves recorded arena
// coordinates verbatim.
// Explicit override (explicitScenarioIndices size == 6): selects exact
// sourceScenarioIndex per slot and requires >= MIN_SCENARIO_TICKS samples.
inline bool selectEmbeddedVirtualTargets(
    const std::vector<SourceScenarioTrajectory>& trajectories,
    const std::vector<int>& explicitScenarioIndices,
    std::array<const SourceScenarioTrajectory*, kEmbeddedVirtualTargetCount>& selectedOut,
    std::string& errorOut,
    double windSpeedMinMps = 0.0,   // raw-ok: ini double
    double windSpeedMaxMps = 7.0) { // raw-ok: ini double
    selectedOut.fill(nullptr);
    if (trajectories.empty()) {
        errorOut = "source trajectory library is empty";
        return false;
    }

    if (!explicitScenarioIndices.empty()) {
        if (static_cast<int>(explicitScenarioIndices.size()) != kEmbeddedVirtualTargetCount) {
            std::ostringstream oss;
            oss << "--scenarios requires exactly " << kEmbeddedVirtualTargetCount
                << " comma-separated scenario indices (got " << explicitScenarioIndices.size() << ")";
            errorOut = oss.str();
            return false;
        }
        for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
            const int want = explicitScenarioIndices[slot];
            const SourceScenarioTrajectory* found = nullptr;
            for (const auto& tr : trajectories) {
                if (tr.sourceScenarioIndex == want) {
                    found = &tr;
                    break;
                }
            }
            if (!found) {
                std::ostringstream oss;
                oss << "--scenarios slot " << slot << " references missing sourceScenarioIndex=" << want;
                errorOut = oss.str();
                return false;
            }
            if (static_cast<int>(found->samples.size()) < MIN_SCENARIO_TICKS) {
                std::ostringstream oss;
                oss << "--scenarios slot " << slot << " (sourceScenarioIndex=" << want
                    << ") has only " << found->samples.size()
                    << " samples (< MIN_SCENARIO_TICKS=" << MIN_SCENARIO_TICKS << ")";
                errorOut = oss.str();
                return false;
            }
            selectedOut[slot] = found;
        }
        return true;
    }

    // Auto-select lowest-wind full-length candidate per course slot 0..5.
    std::array<std::vector<const SourceScenarioTrajectory*>, kEmbeddedVirtualTargetCount> bySlot;
    for (const auto& tr : trajectories) {
        const int p = tr.variation.pathVariantIndex;
        if (p >= 0 && p < kEmbeddedVirtualTargetCount) {
            bySlot[p].push_back(&tr);
        }
    }

    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        const auto& cands = bySlot[slot];
        if (cands.empty()) {
            std::ostringstream oss;
            oss << "no candidate trajectories found for course slot " << slot;
            errorOut = oss.str();
            return false;
        }
        size_t slotMaxTicks = 0;
        for (const auto* tr : cands) {
            slotMaxTicks = std::max(slotMaxTicks, tr->samples.size());
        }
        const int minTicks = std::max(
            MIN_SCENARIO_TICKS,
            static_cast<int>(static_cast<double>(slotMaxTicks) * 0.90));

        const SourceScenarioTrajectory* best = nullptr;
        for (const auto* tr : cands) {
            if (static_cast<int>(tr->samples.size()) < minTicks) {
                continue;
            }
            if (!best) {
                best = tr;
                continue;
            }
            const gp_scalar wCand = computeScenarioWindSpeedMps(
                tr->variation.scenarioSeed, windSpeedMinMps, windSpeedMaxMps);
            const gp_scalar wBest = computeScenarioWindSpeedMps(
                best->variation.scenarioSeed, windSpeedMinMps, windSpeedMaxMps);
            if (wCand < wBest - static_cast<gp_scalar>(1e-6) ||
                (std::abs(wCand - wBest) <= static_cast<gp_scalar>(1e-6) &&
                 tr->sourceScenarioIndex < best->sourceScenarioIndex)) {
                best = tr;
            }
        }
        if (!best) {
            std::ostringstream oss;
            oss << "no clean full-length candidate (>= " << minTicks
                << " ticks) found for course slot " << slot;
            errorOut = oss.str();
            return false;
        }
        selectedOut[slot] = best;
    }
    return true;
}

#endif  // ARDUINO

}  // namespace autoc::eval
