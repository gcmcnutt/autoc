// 034 US4 — Contract tests for craft variation invariants.
//
// Mirrors the per-task spec in tasks.md T043 and the invariants in
// specs/034-energy-objective-cleanup/contracts/craft-variation-contract.md.
//
// What this file covers (autoc-side; FDM application is verified live by
// the operator's M1→M1 replay gate per T044):
//   (a) σ=0 no-op:            all-zero sigmas produce all-zero deltas /
//                             1.0 thrustScale (FR-021, SC-004).
//   (b) Same-seed determinism: identical scenarioSeed → identical drawn
//                             craft deltas bit-for-bit (FR-018, SC-005).
//   (c) Ramp scaling:         applyVariationScale at scale=0/0.5/1.0 mutates
//                             ScenarioMetadata craft fields by the documented
//                             formulas (additive *= scale; thrustScale toward
//                             1.0). Eval-mode replay invariant (FR-019).
//   (d) craftSeed round-trip: ScenarioMetadata serializes + deserializes
//                             craftSeed and all craft deltas via cereal
//                             without loss (FR-020).
//
// Not covered here (deferred to T044 operator-run gate):
//   - End-to-end FDM perturbation: nominal cache + Global::craft* + per-eval
//     trajectory bit-equality. Replay gate exercises this top-down.

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <cereal/archives/binary.hpp>

#include "autoc/control/inav_fw_rate.h"
#include "autoc/eval/aircraft_state.h"  // pulled in via autoc.h transitive — keep explicit to match the convention in tracker_dmp_roundtrip_tests
#include "autoc/eval/arena.h"
#include "autoc/eval/craft_variation.h"
#include "autoc/eval/scenario_meta_apply.h"
#include "autoc/eval/specific_force.h"
#include "autoc/rpc/protocol.h"  // brings in scenario_metadata.h + the cereal save/load specializations for gp_vec3 (needed for ScenarioMetadata.originOffset round-trip)
#include "autoc/util/scenario_prng.h"

using autoc::eval::CraftDeltas;
using autoc::eval::CraftSigmas;
using autoc::eval::applyVariationScale;
using autoc::eval::generateCraftFromClassPRNG;
using autoc::util::ClassPRNG;
using autoc::util::deriveClassSubSeeds;

namespace {

// Tolerance for gp_scalar equality. PRNG output is exactly bit-deterministic
// per seed, so 0.0 is the strict tolerance. The ramp arithmetic uses gp_scalar
// (float) multiplication; we allow a tiny epsilon for round-trip post-cereal.
constexpr gp_scalar kStrict = static_cast<gp_scalar>(0.0);
constexpr gp_scalar kFloatEps = static_cast<gp_scalar>(1e-6);

}  // namespace

// ============================================================================
// (a) σ=0 no-op — all-zero sigmas → exact nominal deltas (FR-021, SC-004)
// ============================================================================

TEST(CraftVariation, ZeroSigmaProducesNominalDeltas) {
    CraftSigmas zeros;  // all default to 0.0
    ClassPRNG prng(0xDEADBEEFu);  // seed arbitrary — σ=0 collapses every draw

    CraftDeltas d = generateCraftFromClassPRNG(prng, zeros);

    EXPECT_FLOAT_EQ(d.craftCGDelta, static_cast<gp_scalar>(0.0));
    EXPECT_FLOAT_EQ(d.craftDragDelta, static_cast<gp_scalar>(0.0));
    EXPECT_FLOAT_EQ(d.craftTrimDelta, static_cast<gp_scalar>(0.0));
    EXPECT_FLOAT_EQ(d.craftThrustScale, static_cast<gp_scalar>(1.0));
    EXPECT_FLOAT_EQ(d.craftPitchEffDelta, static_cast<gp_scalar>(0.0));
    EXPECT_FLOAT_EQ(d.craftRollEffDelta, static_cast<gp_scalar>(0.0));
}

// ============================================================================
// (b) Same-seed determinism (FR-018, SC-005) — identical scenarioSeed gives
//     identical CraftDeltas. Two independent ClassPRNG instances seeded
//     identically must produce bit-equal output.
// ============================================================================

TEST(CraftVariation, SameSeedProducesIdenticalDraw) {
    CraftSigmas sigmas;
    sigmas.craftCGSigma = 0.03;
    sigmas.craftDragSigma = 0.05;
    sigmas.craftTrimSigma = 0.01;
    sigmas.craftThrustSigma = 0.05;
    sigmas.craftPitchEffSigma = 0.05;
    sigmas.craftRollEffSigma = 0.05;

    constexpr uint32_t kSeed = 0x12345678u;
    ClassPRNG prngA(kSeed);
    ClassPRNG prngB(kSeed);

    CraftDeltas a = generateCraftFromClassPRNG(prngA, sigmas);
    CraftDeltas b = generateCraftFromClassPRNG(prngB, sigmas);

    EXPECT_EQ(a.craftCGDelta, b.craftCGDelta);
    EXPECT_EQ(a.craftDragDelta, b.craftDragDelta);
    EXPECT_EQ(a.craftTrimDelta, b.craftTrimDelta);
    EXPECT_EQ(a.craftThrustScale, b.craftThrustScale);
    EXPECT_EQ(a.craftPitchEffDelta, b.craftPitchEffDelta);
    EXPECT_EQ(a.craftRollEffDelta, b.craftRollEffDelta);

    // Confirm the draw actually moved (σ > 0 + non-zero seed): if EVERY field
    // is exactly nominal it implies the PRNG silently returned zeros and the
    // determinism check above passed trivially. At least one of the additive
    // deltas should be non-zero. (Thrust draw could land exactly at 1.0 with
    // probability 0 from a continuous distribution.)
    const bool any_perturbed = (a.craftCGDelta != static_cast<gp_scalar>(0.0))
        || (a.craftDragDelta != static_cast<gp_scalar>(0.0))
        || (a.craftTrimDelta != static_cast<gp_scalar>(0.0))
        || (a.craftPitchEffDelta != static_cast<gp_scalar>(0.0))
        || (a.craftRollEffDelta != static_cast<gp_scalar>(0.0));
    EXPECT_TRUE(any_perturbed) << "non-zero sigma + seed should yield non-zero draw";
}

// ============================================================================
// (b cont.) ScenarioSeed cascade — deriveClassSubSeeds(scenarioSeed).craft is
//     the actual upstream feed to generateCraftFromClassPRNG; confirm two
//     identical scenarioSeeds give identical craft draws end-to-end.
// ============================================================================

TEST(CraftVariation, SameScenarioSeedProducesIdenticalDrawViaCascade) {
    CraftSigmas sigmas;
    sigmas.craftCGSigma = 0.1;
    sigmas.craftDragSigma = 0.05;
    sigmas.craftThrustSigma = 0.05;

    constexpr uint64_t kScenarioSeed = 0xABCDEF1234567890ull;
    const auto subA = deriveClassSubSeeds(kScenarioSeed);
    const auto subB = deriveClassSubSeeds(kScenarioSeed);
    EXPECT_EQ(subA.craft, subB.craft);

    ClassPRNG prngA(subA.craft);
    ClassPRNG prngB(subB.craft);
    CraftDeltas a = generateCraftFromClassPRNG(prngA, sigmas);
    CraftDeltas b = generateCraftFromClassPRNG(prngB, sigmas);

    EXPECT_EQ(a.craftCGDelta, b.craftCGDelta);
    EXPECT_EQ(a.craftDragDelta, b.craftDragDelta);
    EXPECT_EQ(a.craftThrustScale, b.craftThrustScale);
}

// ============================================================================
// (c) Ramp scaling — applyVariationScale at scale=0 maps craft to nominal,
//     at scale=1 leaves draw unchanged, at scale=0.5 halfway (FR-019).
//
// These tests mutate a ScenarioMetadata in place and check the documented
// formula: additive deltas `*= scale`; craftThrustScale interpolated toward
// 1.0 as `1.0 + scale * (x - 1.0)`. Entry/wind fields are also mutated by
// applyVariationScale but those are covered by separate tests; we leave them
// at their defaults so any unintended cross-pollination would surface.
// ============================================================================

namespace {

// Helper to populate a meta with known non-nominal craft draws. Picked
// values that exercise sign and magnitude on every axis.
ScenarioMetadata makeMetaWithDraws() {
    ScenarioMetadata m;
    m.craftCGDelta       = static_cast<gp_scalar>(0.04);
    m.craftDragDelta     = static_cast<gp_scalar>(-0.06);
    m.craftTrimDelta     = static_cast<gp_scalar>(0.02);
    m.craftThrustScale   = static_cast<gp_scalar>(1.10);
    m.craftPitchEffDelta = static_cast<gp_scalar>(-0.03);
    m.craftRollEffDelta  = static_cast<gp_scalar>(0.07);
    return m;
}

}  // namespace

TEST(CraftVariation, ScaleZeroLeavesCraftAtFullDrawnMagnitude) {
    // 88a52ea (operator 2026-06-09): env-only variation ramp — craft fields
    // are NOT ramped and pass through applyVariationScale untouched at any
    // scale (scenario_meta_apply.h). Pre-88a52ea this test asserted
    // collapse-to-nominal at scale 0; stale assertion updated with 037.
    ScenarioMetadata original = makeMetaWithDraws();
    ScenarioMetadata m = original;
    applyVariationScale(m, static_cast<gp_scalar>(0.0));
    EXPECT_FLOAT_EQ(m.craftCGDelta, original.craftCGDelta);
    EXPECT_FLOAT_EQ(m.craftDragDelta, original.craftDragDelta);
    EXPECT_FLOAT_EQ(m.craftTrimDelta, original.craftTrimDelta);
    EXPECT_FLOAT_EQ(m.craftThrustScale, original.craftThrustScale);
    EXPECT_FLOAT_EQ(m.craftPitchEffDelta, original.craftPitchEffDelta);
    EXPECT_FLOAT_EQ(m.craftRollEffDelta, original.craftRollEffDelta);
}

TEST(CraftVariation, ScaleOneLeavesDrawsUnchanged) {
    ScenarioMetadata original = makeMetaWithDraws();
    ScenarioMetadata m = original;
    applyVariationScale(m, static_cast<gp_scalar>(1.0));
    EXPECT_FLOAT_EQ(m.craftCGDelta, original.craftCGDelta);
    EXPECT_FLOAT_EQ(m.craftDragDelta, original.craftDragDelta);
    EXPECT_FLOAT_EQ(m.craftTrimDelta, original.craftTrimDelta);
    EXPECT_FLOAT_EQ(m.craftThrustScale, original.craftThrustScale);
    EXPECT_FLOAT_EQ(m.craftPitchEffDelta, original.craftPitchEffDelta);
    EXPECT_FLOAT_EQ(m.craftRollEffDelta, original.craftRollEffDelta);
}

TEST(CraftVariation, ScaleHalfLeavesCraftUntouched) {
    // 88a52ea env-only ramp: partial scale does NOT halve craft additives
    // nor interpolate thrust — craft fields are scale-invariant (see
    // ScaleZeroLeavesCraftAtFullDrawnMagnitude above).
    ScenarioMetadata original = makeMetaWithDraws();
    ScenarioMetadata m = original;
    applyVariationScale(m, static_cast<gp_scalar>(0.5));

    EXPECT_FLOAT_EQ(m.craftCGDelta, original.craftCGDelta);
    EXPECT_FLOAT_EQ(m.craftDragDelta, original.craftDragDelta);
    EXPECT_FLOAT_EQ(m.craftTrimDelta, original.craftTrimDelta);
    EXPECT_FLOAT_EQ(m.craftPitchEffDelta, original.craftPitchEffDelta);
    EXPECT_FLOAT_EQ(m.craftRollEffDelta, original.craftRollEffDelta);
    EXPECT_FLOAT_EQ(m.craftThrustScale, original.craftThrustScale);
}

// ============================================================================
// (c cont.) Ramp invariant — the DRAW is independent of any per-eval scale.
// Re-drawing with the same seed at gen 1 and gen N gives bit-identical
// deltas; the per-eval ramping happens in applyVariationScale, not in
// generateCraftFromClassPRNG.
// ============================================================================

TEST(CraftVariation, DrawIsIndependentOfApplyScale) {
    CraftSigmas sigmas;
    sigmas.craftCGSigma = 0.05;
    sigmas.craftThrustSigma = 0.05;

    constexpr uint32_t kSeed = 0xCAFEBABEu;
    ClassPRNG prng_gen1(kSeed);
    ClassPRNG prng_genN(kSeed);

    const CraftDeltas d_gen1 = generateCraftFromClassPRNG(prng_gen1, sigmas);
    const CraftDeltas d_genN = generateCraftFromClassPRNG(prng_genN, sigmas);

    // Bit-equal draw regardless of which gen the call happens in. The
    // variation ramp only enters at applyVariationScale time downstream.
    EXPECT_EQ(d_gen1.craftCGDelta, d_genN.craftCGDelta);
    EXPECT_EQ(d_gen1.craftThrustScale, d_genN.craftThrustScale);
}

// ============================================================================
// (d) Cereal round-trip — ScenarioMetadata serializes + deserializes all
//     six craft deltas plus craftSeed without loss (FR-020).
// ============================================================================

TEST(CraftVariation, ScenarioMetadataRoundTripsAllCraftFields) {
    ScenarioMetadata src = makeMetaWithDraws();
    src.craftSeed = 0xBADF00Du;
    // Also set scenarioSeed and a couple of legacy fields so the round-trip
    // exercises the appended-at-end position correctly.
    src.scenarioSeed = 0x0123456789ABCDEFull;
    src.pathVariantIndex = 3;
    src.windVariantIndex = 17;
    src.scenarioSequence = 42;
    src.craftClP = static_cast<gp_scalar>(-0.52);   // 044 — appended LAST

    std::stringstream buf;
    {
        cereal::BinaryOutputArchive oa(buf);
        oa(src);
    }

    ScenarioMetadata dst;
    {
        cereal::BinaryInputArchive ia(buf);
        ia(dst);
    }

    EXPECT_EQ(dst.craftCGDelta, src.craftCGDelta);
    EXPECT_EQ(dst.craftDragDelta, src.craftDragDelta);
    EXPECT_EQ(dst.craftTrimDelta, src.craftTrimDelta);
    EXPECT_EQ(dst.craftThrustScale, src.craftThrustScale);
    EXPECT_EQ(dst.craftPitchEffDelta, src.craftPitchEffDelta);
    EXPECT_EQ(dst.craftRollEffDelta, src.craftRollEffDelta);
    EXPECT_EQ(dst.craftSeed, src.craftSeed);

    // Confirm the legacy fields still round-trip — guards against an
    // accidental field-order shuffle in the serialize() walk.
    EXPECT_EQ(dst.scenarioSeed, src.scenarioSeed);
    EXPECT_EQ(dst.pathVariantIndex, src.pathVariantIndex);
    EXPECT_EQ(dst.windVariantIndex, src.windVariantIndex);
    EXPECT_EQ(dst.scenarioSequence, src.scenarioSequence);
    EXPECT_EQ(dst.craftClP, src.craftClP);
}

// ============================================================================
// 043 US5 — IMU imperfection axes + craftCmQ pitch damping.
// ============================================================================

namespace {
// The six pre-043 additive/multiplicative sigmas + the two 037 actuator sigmas,
// all non-zero, so a draw exercises every pre-existing axis.
CraftSigmas preExistingSigmas() {
    CraftSigmas s;
    s.craftCGSigma = 0.03; s.craftDragSigma = 0.05; s.craftTrimSigma = 0.01;
    s.craftThrustSigma = 0.05; s.craftPitchEffSigma = 0.05; s.craftRollEffSigma = 0.05;
    s.craftServoSlewSigma = 4.0; s.craftThrustTauSigma = 0.06;
    return s;
}
}  // namespace

// T017 — σ=0 on every NEW axis is a bit-identical no-op: the new fields sit at
// nominal (0 misalign / 1.0 scale / 0 bias / kCraftCmQCenter cmQ) AND — because the new
// draws are appended at the BOTTOM — every pre-existing draw keeps its value
// whether the new sigmas are 0 or not (draw order frozen; FR-053, SC-009).
TEST(CraftVariationImu, ZeroSigmaNewAxesAreNominalNoOp) {
    CraftSigmas s = preExistingSigmas();  // new-axis sigmas stay 0.0 (defaults)
    ClassPRNG prng(0x0043A5A5u);
    CraftDeltas d = generateCraftFromClassPRNG(prng, s);

    EXPECT_EQ(d.craftImuMisalignRoll,  static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftImuMisalignPitch, static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftImuMisalignYaw,   static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftGyroScaleX, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftGyroScaleY, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftGyroScaleZ, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftAccelScaleX, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftAccelScaleY, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftAccelScaleZ, static_cast<gp_scalar>(1.0));
    EXPECT_EQ(d.craftAccelBiasX, static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftAccelBiasY, static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftAccelBiasZ, static_cast<gp_scalar>(0.0));
    EXPECT_EQ(d.craftCmQ, autoc::eval::kCraftCmQCenter);   // 043 t6: -1.0 (was -4.2)
}

// T017/SC-009 — the appended draws do NOT disturb any pre-existing draw. Same
// seed, new sigmas 0 vs. >0: every pre-existing field is bit-identical.
TEST(CraftVariationImu, AppendedDrawsLeavePreExistingUnchanged) {
    constexpr uint32_t kSeed = 0x5EED0043u;
    CraftSigmas without = preExistingSigmas();       // new sigmas = 0
    CraftSigmas with = preExistingSigmas();           // new sigmas > 0
    with.craftImuMisalignSigma = 2.0; with.craftGyroScaleSigma = 0.02;
    with.craftAccelScaleSigma = 0.02; with.craftAccelBiasSigma = 0.04;
    with.craftCmQSigma = 0.32;

    ClassPRNG pa(kSeed), pb(kSeed);
    CraftDeltas a = generateCraftFromClassPRNG(pa, without);
    CraftDeltas b = generateCraftFromClassPRNG(pb, with);

    // Every pre-existing axis identical bit-for-bit (drawn before the new tail).
    EXPECT_EQ(a.craftCGDelta, b.craftCGDelta);
    EXPECT_EQ(a.craftDragDelta, b.craftDragDelta);
    EXPECT_EQ(a.craftTrimDelta, b.craftTrimDelta);
    EXPECT_EQ(a.craftThrustScale, b.craftThrustScale);
    EXPECT_EQ(a.craftPitchEffDelta, b.craftPitchEffDelta);
    EXPECT_EQ(a.craftRollEffDelta, b.craftRollEffDelta);
    EXPECT_EQ(a.craftServoSlew, b.craftServoSlew);
    EXPECT_EQ(a.craftThrustTau, b.craftThrustTau);
    EXPECT_EQ(a.craftServoPwmPhase, b.craftServoPwmPhase);
    // And the new axes actually moved off nominal in `b`.
    EXPECT_NE(b.craftImuMisalignRoll, static_cast<gp_scalar>(0.0));
    EXPECT_NE(b.craftCmQ, autoc::eval::kCraftCmQCenter);
}

// T018 — σ>0 replays identically from the same scenarioSeed (new axes too), and
// the five pre-existing class sub-seeds are unchanged by the metadata growth.
TEST(CraftVariationImu, NewAxesReplayFromScenarioSeedAndSubSeedsStable) {
    CraftSigmas s = preExistingSigmas();
    s.craftImuMisalignSigma = 2.0; s.craftGyroScaleSigma = 0.02;
    s.craftAccelScaleSigma = 0.02; s.craftAccelBiasSigma = 0.04; s.craftCmQSigma = 0.32;

    constexpr uint64_t kScenarioSeed = 0xABCDEF1234567890ull;
    const auto subA = deriveClassSubSeeds(kScenarioSeed);
    const auto subB = deriveClassSubSeeds(kScenarioSeed);
    // The five class sub-seeds are a frozen cascade — growing ScenarioMetadata
    // must not touch them.
    EXPECT_EQ(subA.wind, subB.wind);
    EXPECT_EQ(subA.rabbit, subB.rabbit);
    EXPECT_EQ(subA.entry, subB.entry);
    EXPECT_EQ(subA.craft, subB.craft);
    EXPECT_EQ(subA.camera, subB.camera);

    ClassPRNG pa(subA.craft), pb(subB.craft);
    CraftDeltas a = generateCraftFromClassPRNG(pa, s);
    CraftDeltas b = generateCraftFromClassPRNG(pb, s);
    EXPECT_EQ(a.craftImuMisalignRoll,  b.craftImuMisalignRoll);
    EXPECT_EQ(a.craftGyroScaleY,       b.craftGyroScaleY);
    EXPECT_EQ(a.craftAccelBiasZ,       b.craftAccelBiasZ);
    EXPECT_EQ(a.craftCmQ,              b.craftCmQ);
}

// T019 — craftCmQ centres at the fitted value with σ=0 and clamps to the class
// range; at the ini σ the ±2.5σ truncation reaches the clamps and never leaves
// the range. 043 t6 (2026-10-13): centre -4.2 → -1.0, clamp [-5.0,-3.6] → [-2.0,-0.2],
// σ 0.32 → 0.6, after the measured I_yy (0.0094, was 0.0013) made the old
// streamer-era damping values meaningless (sim-pitch-fidelity-proposal.md § 2b).
TEST(CraftVariationImu, CraftCmQCentersAndClamps) {
    using autoc::eval::kCraftCmQCenter;
    using autoc::eval::kCraftCmQMin;
    using autoc::eval::kCraftCmQMax;
    // 044 FR-007: centred at the midpoint of bare (-1.0) and streamer-on (-3.5,
    // the 2026-10-18 flight fit), spanning both (043 t6 was -1.0 in [-2.0, -0.2]).
    EXPECT_EQ(kCraftCmQCenter, static_cast<gp_scalar>(-2.25));
    EXPECT_EQ(kCraftCmQMin, static_cast<gp_scalar>(-3.5));
    EXPECT_EQ(kCraftCmQMax, static_cast<gp_scalar>(-1.0));

    // σ=0 → exactly the center.
    { CraftSigmas z; ClassPRNG p(0x1u);
      EXPECT_EQ(generateCraftFromClassPRNG(p, z).craftCmQ, kCraftCmQCenter); }

    // σ=0.6 over many seeds: every draw in-range; 2.5σ = 1.5 overshoots both
    // clamps (-3.75 / -0.75), so the extremes must sit AT the clamps — proving the
    // clamp and the reach are both correct. (The operating σ is 0.5: 2.5σ = the
    // clamps exactly.)
    CraftSigmas s; s.craftCmQSigma = 0.6;
    gp_scalar lo = kCraftCmQMax, hi = kCraftCmQMin;
    for (uint32_t seed = 1; seed <= 5000; ++seed) {
        ClassPRNG p(seed);
        gp_scalar v = generateCraftFromClassPRNG(p, s).craftCmQ;
        EXPECT_GE(v, kCraftCmQMin);
        EXPECT_LE(v, kCraftCmQMax);
        lo = std::min(lo, v); hi = std::max(hi, v);
    }
    EXPECT_LT(lo, static_cast<gp_scalar>(-3.45));   // reaches the -3.5 floor
    EXPECT_GT(hi, static_cast<gp_scalar>(-1.05));   // reaches the -1.0 ceiling
}

// ============================================================================
// 044 US2 (FR-006) — craftClP roll-damping axis + roll-authority scaling.
// ============================================================================

// Absolute Cl_p, Gaussian about a centre on a ~3 Hz roll corner at 15 m/s
// (I_xx 0.0069), clamped to the ~5 Hz .. ~1.5 Hz span. APPENDED as the last
// craft draw so every earlier draw keeps its value.
TEST(CraftVariationRoll, CraftClPCentersAndClamps_044) {
    using autoc::eval::kCraftClPCenter;
    using autoc::eval::kCraftClPMin;
    using autoc::eval::kCraftClPMax;
    EXPECT_EQ(kCraftClPCenter, static_cast<gp_scalar>(-0.36));
    EXPECT_EQ(kCraftClPMin, static_cast<gp_scalar>(-0.60));
    EXPECT_EQ(kCraftClPMax, static_cast<gp_scalar>(-0.18));

    { CraftSigmas z; ClassPRNG p(0x1u);
      EXPECT_EQ(generateCraftFromClassPRNG(p, z).craftClP, kCraftClPCenter); }

    // σ 0.10: 2.5σ = 0.25 reaches -0.61 (fast clamp -0.60) and -0.11 (slow clamp
    // -0.18 bites), so both clamps are reached over many seeds.
    CraftSigmas s; s.craftClPSigma = 0.10;
    gp_scalar lo = kCraftClPMax, hi = kCraftClPMin;
    for (uint32_t seed = 1; seed <= 5000; ++seed) {
        ClassPRNG p(seed);
        const gp_scalar v = generateCraftFromClassPRNG(p, s).craftClP;
        EXPECT_GE(v, kCraftClPMin);
        EXPECT_LE(v, kCraftClPMax);
        lo = std::min(lo, v); hi = std::max(hi, v);
    }
    EXPECT_LT(lo, static_cast<gp_scalar>(-0.58));
    EXPECT_EQ(hi, kCraftClPMax);
}

// The wire struct's defaults are the class centres (a meta built without a draw
// — e.g. craft variations off — describes the nominal craft, not a stale value).
TEST(CraftVariationRoll, MetadataDefaultsAreTheClassCentres_044) {
    const ScenarioMetadata m;
    EXPECT_EQ(m.craftClP, autoc::eval::kCraftClPCenter);
    EXPECT_EQ(m.craftCmQ, autoc::eval::kCraftCmQCenter);
}

// Appended last: turning craftClPSigma on changes NO earlier draw.
TEST(CraftVariationRoll, CraftClPAppendedLeavesEarlierDrawsUnchanged_044) {
    CraftSigmas base = preExistingSigmas(); base.craftCmQSigma = 0.5;
    CraftSigmas withClP = base; withClP.craftClPSigma = 0.10;
    ClassPRNG pa(0xC0FFEEu), pb(0xC0FFEEu);
    const CraftDeltas a = generateCraftFromClassPRNG(pa, base);
    const CraftDeltas b = generateCraftFromClassPRNG(pb, withClP);
    EXPECT_EQ(a.craftCGDelta, b.craftCGDelta);
    EXPECT_EQ(a.craftRollEffDelta, b.craftRollEffDelta);
    EXPECT_EQ(a.craftServoPwmPhase, b.craftServoPwmPhase);
    EXPECT_EQ(a.craftCmQ, b.craftCmQ);
    EXPECT_EQ(a.craftClP, autoc::eval::kCraftClPCenter);
    EXPECT_NE(b.craftClP, autoc::eval::kCraftClPCenter);
}

// FR-006: aileron authority scales WITH roll damping so the steady roll rate
// per aileron, p_ss = Cl_da * 2V / (|Cl_p| * b), is unchanged for every draw;
// craftRollEffDelta still applies on top. The FDM sets Cl_p / Cl_da from this
// helper and nothing else, so this test covers what the FDM applies. NaN
// craftClP (non-autoc runs, e.g. the step test without a carrier) keeps the
// model's nominal pair.
TEST(CraftVariationRoll, RollCoefficientsKeepSteadyRollRatePerAileron_044) {
    using autoc::eval::craftRollCoefficients;
    const double nomClp = -0.135, nomClda = 0.0633;   // hb1_streamer.xml (t6)
    for (double clp : {-0.60, -0.48, -0.36, -0.24, -0.18}) {
        for (double eff : {0.0, 0.05, -0.05}) {
            const auto rc = craftRollCoefficients(clp, eff, nomClp, nomClda);
            EXPECT_DOUBLE_EQ(rc.Cl_p, clp);
            EXPECT_NEAR(rc.Cl_da / std::abs(rc.Cl_p), (nomClda / std::abs(nomClp)) * (1.0 + eff), 1e-12);
        }
    }
    const auto unset = craftRollCoefficients(std::nan(""), 0.05, nomClp, nomClda);
    EXPECT_DOUBLE_EQ(unset.Cl_p, nomClp);
    EXPECT_DOUBLE_EQ(unset.Cl_da, nomClda * 1.05);
}

// T020 — craftCGDelta and craftCmQ are INDEPENDENT draws: they do not
// double-count the static/dynamic pitch split. Turning craftCmQSigma on (it is
// drawn well after CG) must not change the CG draw at all (FR-052b).
TEST(CraftVariationImu, CgAndCmQAreIndependentDraws) {
    constexpr uint32_t kSeed = 0xC0FFEEu;
    CraftSigmas base; base.craftCGSigma = 0.05;                 // cmQ sigma = 0
    CraftSigmas withCmQ = base; withCmQ.craftCmQSigma = 0.32;   // add only cmQ

    ClassPRNG pa(kSeed), pb(kSeed);
    CraftDeltas a = generateCraftFromClassPRNG(pa, base);
    CraftDeltas b = generateCraftFromClassPRNG(pb, withCmQ);

    // CG is drawn first, so enabling cmQ cannot shift it.
    EXPECT_EQ(a.craftCGDelta, b.craftCGDelta);
    // cmQ moved only in `b`.
    EXPECT_EQ(a.craftCmQ, autoc::eval::kCraftCmQCenter);   // 043 t6: -1.0 (was -4.2)
    EXPECT_NE(b.craftCmQ, autoc::eval::kCraftCmQCenter);
}

// T016 (FR-055) — applyVariationScale leaves the new IMU/cmQ fields UNTOUCHED
// at any scale: craft is diversity, not difficulty, so it is never ramped.
TEST(CraftVariationImu, NewAxesAreNotRamped) {
    ScenarioMetadata original = makeMetaWithDraws();
    original.craftImuMisalignRoll = static_cast<gp_scalar>(3.1);
    original.craftGyroScaleY = static_cast<gp_scalar>(1.04);
    original.craftAccelBiasZ = static_cast<gp_scalar>(-0.05);
    original.craftCmQ = static_cast<gp_scalar>(-4.8);

    for (gp_scalar scale : {static_cast<gp_scalar>(0.0),
                            static_cast<gp_scalar>(0.5),
                            static_cast<gp_scalar>(1.0)}) {
        ScenarioMetadata m = original;
        applyVariationScale(m, scale);
        EXPECT_EQ(m.craftImuMisalignRoll, original.craftImuMisalignRoll);
        EXPECT_EQ(m.craftGyroScaleY, original.craftGyroScaleY);
        EXPECT_EQ(m.craftAccelBiasZ, original.craftAccelBiasZ);
        EXPECT_EQ(m.craftCmQ, original.craftCmQ);
    }
}

// The new IMU axes inherit the pipeline-wide ±2.5σ truncation (kGaussianSigmaClamp
// in ClassPRNG::nextGaussian) — same hard limit every other Gaussian variation
// uses, so no "occasional 5σ" outlier is possible. Assert the 2.5σ envelopes
// explicitly (contracts/craft-imu-axes.md: 2.5σ = the intended hard limit).
TEST(CraftVariationImu, NewAxesRespectTwoPointFiveSigmaLimit) {
    CraftSigmas s;
    s.craftImuMisalignSigma = 2.0;   // 2.5σ = ±5.0 deg
    s.craftGyroScaleSigma   = 0.02;  // 2.5σ = ±5%  -> [0.95, 1.05]
    s.craftAccelScaleSigma  = 0.02;  // 2.5σ = ±5%
    s.craftAccelBiasSigma   = 0.04;  // 2.5σ = ±0.10 g
    for (uint32_t seed = 1; seed <= 20000; ++seed) {
        ClassPRNG p(seed);
        CraftDeltas d = generateCraftFromClassPRNG(p, s);
        for (gp_scalar m : {d.craftImuMisalignRoll, d.craftImuMisalignPitch,
                            d.craftImuMisalignYaw}) {
            EXPECT_LE(std::abs(m), static_cast<gp_scalar>(5.0));
        }
        for (gp_scalar g : {d.craftGyroScaleX, d.craftGyroScaleY, d.craftGyroScaleZ,
                            d.craftAccelScaleX, d.craftAccelScaleY, d.craftAccelScaleZ}) {
            EXPECT_GE(g, static_cast<gp_scalar>(0.95));
            EXPECT_LE(g, static_cast<gp_scalar>(1.05));
        }
        for (gp_scalar b : {d.craftAccelBiasX, d.craftAccelBiasY, d.craftAccelBiasZ}) {
            EXPECT_LE(std::abs(b), static_cast<gp_scalar>(0.10));
        }
    }
}

// T019a (Constitution V read-side contract) — a pre-043 dmp FAILS LOUD on load,
// never a silent truncation or default-init. The 043 break appended 13 trailing
// scalars to ScenarioMetadata; a pre-043 wire is exactly the new wire minus that
// tail. Truncating it and loading into the current struct must THROW (cereal
// runs out of bytes reading the new fields) — a clear failure, not a quiet
// default-init of craftCmQ to -4.2. (The live-S3 fixture variant — one object
// from the T004 extract's source prefix — belongs in the AUTOC_S3_TESTS suite.)
TEST(CraftVariationImu, PreBreakDmpFailsLoudOnLoad) {
    ScenarioMetadata src = makeMetaWithDraws();
    src.scenarioSeed = 0x0123456789ABCDEFull;
    std::stringstream buf(std::ios::in | std::ios::out | std::ios::binary);
    { cereal::BinaryOutputArchive oa(buf); oa(src); }

    // Drop the 13 appended gp_scalar (the 043 tail) to emulate a pre-043 wire.
    std::string bytes = buf.str();
    ASSERT_GT(bytes.size(), 13 * sizeof(gp_scalar));
    bytes.resize(bytes.size() - 13 * sizeof(gp_scalar));

    std::stringstream shortBuf(bytes, std::ios::in | std::ios::binary);
    ScenarioMetadata dst;
    // Loud failure: cereal throws reading past the truncated end. It must NOT
    // silently succeed with dst.craftCmQ default-initialized.
    EXPECT_THROW({ cereal::BinaryInputArchive ia(shortBuf); ia(dst); },
                 std::exception);
}

// ============================================================================
// 045 M1 Parity & Coordinate Audit Tests (F-03, F-05, F-06, F-07, F-08, F-11, F-13c)
// ============================================================================

namespace {

std::string readRepoFile(const std::string& relPath) {
    const auto repoRoot = std::filesystem::path(__FILE__).parent_path().parent_path();
    std::ifstream in(repoRoot / relPath);
    if (!in.good()) return {};
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
}

std::string stripLineComments(const std::string& src) {
    std::string out;
    out.reserve(src.size());
    size_t pos = 0;
    while (pos < src.size()) {
        const size_t eol = src.find('\n', pos);
        const size_t lineEnd = (eol == std::string::npos) ? src.size() : eol;
        const size_t cmt = src.find("//", pos);
        const size_t codeEnd = (cmt != std::string::npos && cmt < lineEnd) ? cmt : lineEnd;
        out.append(src, pos, codeEnd - pos);
        if (eol != std::string::npos) out.push_back('\n');
        pos = (eol == std::string::npos) ? src.size() : eol + 1;
    }
    return out;
}

}  // namespace

// F-03: All 12 IMU imperfection parameters (misalign roll/pitch/yaw, gyro/accel
// scale, accel bias) produce exact physical sign & magnitude shifts on gyro,
// accel, quaternion board alignment, and ACRO rate-loop output.
TEST(SimParity_045, ImuImperfectionsMisalignScaleBiasAndAcro_F03) {
    using autoc::control::ImuImperfections;
    using autoc::control::applyImuGyroImperfections;
    using autoc::control::applyImuAccelImperfections;
    using autoc::control::imuMisalignQuatWxyz;
    using autoc::control::rotateBodyToImu;
    using autoc::control::InavFwRateGains;
    using autoc::control::InavFwRateState;
    using autoc::control::inavFwRateStep;

    // 1) Nominal (0 misalign, 1 scale, 0 bias) is bit-exact identity
    {
        ImuImperfections nom;
        double gx, gy, gz, ax, ay, az;
        applyImuGyroImperfections(nom, 1.2, -0.5, 0.3, gx, gy, gz);
        applyImuAccelImperfections(nom, 0.1, -0.2, -1.0, ax, ay, az);
        EXPECT_DOUBLE_EQ(gx, 1.2);
        EXPECT_DOUBLE_EQ(gy, -0.5);
        EXPECT_DOUBLE_EQ(gz, 0.3);
        EXPECT_DOUBLE_EQ(ax, 0.1);
        EXPECT_DOUBLE_EQ(ay, -0.2);
        EXPECT_DOUBLE_EQ(az, -1.0);
        double qw, qx, qy, qz;
        imuMisalignQuatWxyz(0.0, 0.0, 0.0, qw, qx, qy, qz);
        EXPECT_DOUBLE_EQ(qw, 1.0);
        EXPECT_DOUBLE_EQ(qx, 0.0);
        EXPECT_DOUBLE_EQ(qy, 0.0);
        EXPECT_DOUBLE_EQ(qz, 0.0);
    }

    // 2) Single-axis misalignment sign & magnitude proofs
    const double s5 = std::sin(5.0 * M_PI / 180.0);
    const double c5 = std::cos(5.0 * M_PI / 180.0);

    // +5 deg nose-up board pitch on level specific force (0, 0, -1) g:
    // IMU +x tilts upward toward -z_body -> senses +sin(5 deg) forward g.
    {
        double ax, ay, az;
        rotateBodyToImu(0.0, 5.0, 0.0, 0.0, 0.0, -1.0, ax, ay, az);
        EXPECT_NEAR(ax, +s5, 1e-12);
        EXPECT_NEAR(ay, 0.0, 1e-12);
        EXPECT_NEAR(az, -c5, 1e-12);
    }

    // +5 deg right-wing-down board roll on level specific force (0, 0, -1) g:
    // IMU +y tilts downward toward +z_body -> senses -sin(5 deg) lateral g.
    {
        double ax, ay, az;
        rotateBodyToImu(5.0, 0.0, 0.0, 0.0, 0.0, -1.0, ax, ay, az);
        EXPECT_NEAR(ax, 0.0, 1e-12);
        EXPECT_NEAR(ay, -s5, 1e-12);
        EXPECT_NEAR(az, -c5, 1e-12);
    }

    // +5 deg nose-right board yaw on pure body roll rate (+1, 0, 0) rad/s:
    // body +X sits to the left (-y_imu) of board +x_imu -> negative pitch rate.
    {
        double gx, gy, gz;
        rotateBodyToImu(0.0, 0.0, 5.0, 1.0, 0.0, 0.0, gx, gy, gz);
        EXPECT_NEAR(gx, +c5, 1e-12);
        EXPECT_NEAR(gy, -s5, 1e-12);
        EXPECT_NEAR(gz, 0.0, 1e-12);
    }

    // 3) 3-axis orthogonality + exact quaternion consistency:
    // q_{body<-imu}^{-1} * v_body == rotateBodyToImu(r, p, y, v_body)
    {
        const double r = -3.6, p = 3.7, y = 4.2;
        const Eigen::Vector3d vBody(0.8, -0.4, -1.1);
        double rx, ry, rz;
        rotateBodyToImu(r, p, y, vBody.x(), vBody.y(), vBody.z(), rx, ry, rz);
        const Eigen::Vector3d vRot(rx, ry, rz);
        EXPECT_NEAR(vRot.norm(), vBody.norm(), 1e-12);

        double qw, qx, qy, qz;
        imuMisalignQuatWxyz(r, p, y, qw, qx, qy, qz);
        const Eigen::Quaterniond qBodyFromImu(qw, qx, qy, qz);
        EXPECT_NEAR(qBodyFromImu.norm(), 1.0, 1e-12);
        const Eigen::Vector3d vViaQuat = qBodyFromImu.inverse() * vBody;
        EXPECT_NEAR(vViaQuat.x(), vRot.x(), 1e-12);
        EXPECT_NEAR(vViaQuat.y(), vRot.y(), 1e-12);
        EXPECT_NEAR(vViaQuat.z(), vRot.z(), 1e-12);
    }

    // 4) Per-axis gyro/accel scale & accel bias + ACRO inner-loop cross-coupling
    {
        ImuImperfections imp;
        imp.misalignYawDeg = 5.0;
        imp.gyroScaleX = 1.05;
        imp.gyroScaleY = 0.95;
        imp.gyroScaleZ = 1.02;
        imp.accelScaleX = 0.98;
        imp.accelScaleY = 1.03;
        imp.accelScaleZ = 0.96;
        imp.accelBiasX = +0.05;
        imp.accelBiasY = -0.04;
        imp.accelBiasZ = +0.08;

        double gx, gy, gz;
        applyImuGyroImperfections(imp, 100.0, 0.0, 0.0, gx, gy, gz);
        EXPECT_NEAR(gx, 100.0 * c5 * 1.05, 1e-9);
        EXPECT_NEAR(gy, -100.0 * s5 * 0.95, 1e-9);
        EXPECT_NEAR(gz, 0.0, 1e-12);

        double ax, ay, az;
        applyImuAccelImperfections(imp, 0.0, 0.0, -1.0, ax, ay, az);
        EXPECT_NEAR(ax, +0.05, 1e-12);
        EXPECT_NEAR(ay, -0.04, 1e-12);
        EXPECT_NEAR(az, -1.0 * 0.96 + 0.08, 1e-12);

        // ACRO inner loop fed the misaligned gyro sees roll->pitch coupling:
        // zero pitch command + negative sensed pitch rate -> positive pitch PID output.
        InavFwRateGains gp = autoc::control::pitchGainsDefault();
        gp.kI = 0.0; gp.kD = 0.0; gp.kFF = 0.0; gp.gyroLpfHz = 0.0;
        InavFwRateState spNom, spMis;
        const double pitchOutNom = inavFwRateStep(gp, spNom, 0.005, 0.0, 0.0);
        const double pitchOutMis = inavFwRateStep(gp, spMis, 0.005, 0.0, gy);
        EXPECT_DOUBLE_EQ(pitchOutNom, 0.0);
        EXPECT_NEAR(pitchOutMis, -gy * gp.kP, 1e-9);
        EXPECT_GT(pitchOutMis, 0.0);
    }
}

// F-05: Entry NED offsets (+North, +East, +Down) preserve sign and magnitude
// end-to-end through CRRCSim's runway init (feet) back to virtual NED meters.
TEST(SimParity_045, EntryPositionNedOffsetsEndToEnd_F05) {
    constexpr double kFtToM = 0.3048;
    const double nomAltFt = -static_cast<double>(SIM_INITIAL_ALTITUDE) / kFtToM;  // 55 m -> 180.446 ft

    // Asymmetric NED offset: +10 m North, +5 m East, +8 m Down (47 m AGL)
    const double northM = 10.0, eastM = 5.0, altDownM = 8.0;
    double posX_ft = 0.0, posY_ft = 0.0, alt_ft = nomAltFt;
    autoc::control::applyEntryOffsetsNedFeet(
        posX_ft, posY_ft, alt_ft,
        northM / kFtToM, eastM / kFtToM, altDownM / kFtToM);

    // EOM01 stores (X=posX, Y=posY, Z=-Altitude) in NED feet; inputdev_autoc
    // converts to meters and subtracts pathOriginOffset = (0, 0, SIM_INITIAL_ALTITUDE).
    const double virtNorth = posX_ft * kFtToM;
    const double virtEast  = posY_ft * kFtToM;
    const double virtDown  = (-alt_ft * kFtToM) - static_cast<double>(SIM_INITIAL_ALTITUDE);
    EXPECT_NEAR(virtNorth, northM, 1e-9);
    EXPECT_NEAR(virtEast,  eastM, 1e-9);
    EXPECT_NEAR(virtDown,  altDownM, 1e-9);
    EXPECT_NEAR(alt_ft * kFtToM, 47.0, 1e-9);  // +8 m Down lowered AGL from 55 to 47 m

    // Upward offset (-12 m NED Down) raises AGL from 55 to 67 m
    posX_ft = 0.0; posY_ft = 0.0; alt_ft = nomAltFt;
    autoc::control::applyEntryOffsetsNedFeet(posX_ft, posY_ft, alt_ft, 0.0, 0.0, -12.0 / kFtToM);
    EXPECT_NEAR(alt_ft * kFtToM, 67.0, 1e-9);
    EXPECT_NEAR((-alt_ft * kFtToM) - static_cast<double>(SIM_INITIAL_ALTITUDE), -12.0, 1e-9);

    // Source wiring guards: crrc_main calls applyEntryOffsetsNedFeet (not inverted
    // -Global::entryNorthOffset) and inputdev_autoc has no compensating negation.
    const std::string crrcMain = readRepoFile("crrcsim/src/crrc_main.cpp");
    ASSERT_FALSE(crrcMain.empty());
    EXPECT_NE(crrcMain.find("applyEntryOffsetsNedFeet"), std::string::npos);
    EXPECT_EQ(crrcMain.find("posX += -Global::entryNorthOffset"), std::string::npos);

    const std::string inputDev = readRepoFile("crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp");
    ASSERT_FALSE(inputDev.empty());
    EXPECT_EQ(inputDev.find("-static_cast<gp_scalar>(1.5) * init_.trailDistance"), std::string::npos);
}

// F-06: Arena thermal wind drift operates in ft/s directly (no duplicate M_TO_FT).
TEST(SimParity_045, ThermalDriftFtpsNoDoubleConversion_F06) {
    double dx = 0.0, dy = 0.0;

    // 12 ft/s wind FROM North (0 deg) -> drifts South (-12 ft/s in X, 0 in Y)
    autoc::control::computeThermalDriftFtps(12.0, 0.0, dx, dy);
    EXPECT_NEAR(dx, -12.0, 1e-12);
    EXPECT_NEAR(dy,   0.0, 1e-12);

    // 12 ft/s wind FROM East (90 deg) -> drifts West (0 in X, -12 ft/s in Y)
    autoc::control::computeThermalDriftFtps(12.0, 90.0, dx, dy);
    EXPECT_NEAR(dx,   0.0, 1e-12);
    EXPECT_NEAR(dy, -12.0, 1e-12);

    // 12 ft/s Baylands NW wind (330 deg) -> drifts SE at exactly 12.0 ft/s (NOT 39.37 ft/s)
    autoc::control::computeThermalDriftFtps(12.0, 330.0, dx, dy);
    EXPECT_NEAR(dx, -12.0 * std::cos(330.0 * M_PI / 180.0), 1e-12);
    EXPECT_NEAR(dy, -12.0 * std::sin(330.0 * M_PI / 180.0), 1e-12);
    EXPECT_NEAR(std::hypot(dx, dy), 12.0, 1e-12);

    // Source guard: ArenaThermalField::update must not multiply wind_vel by M_TO_FT
    const std::string thermalSrc = readRepoFile("crrcsim/src/mod_windfield/arena_thermal.cpp");
    ASSERT_FALSE(thermalSrc.empty());
    const size_t fnPos = thermalSrc.find("ArenaThermalField::update(");
    ASSERT_NE(fnPos, std::string::npos);
    const size_t fnEnd = thermalSrc.find("ArenaThermalField::calculateThermalWind(", fnPos);
    ASSERT_NE(fnEnd, std::string::npos);
    const std::string fnBody = stripLineComments(thermalSrc.substr(fnPos, fnEnd - fnPos));
    EXPECT_NE(fnBody.find("computeThermalDriftFtps"), std::string::npos);
    EXPECT_EQ(fnBody.find("M_TO_FT"), std::string::npos);
}

// F-07: Entry safe radius & altitude clamps derive from FlightArena relative to
// SIM_INITIAL_ALTITUDE, keeping every clamped spawn safely inside the arena.
TEST(SimParity_045, EntrySafeAltitudeClampsDerivedFromArena_F07) {
    using autoc::eval::ArenaEgressKind;
    using autoc::eval::EntrySafeBounds;
    using autoc::eval::FlightArena;
    using autoc::eval::checkArenaBounds;
    using autoc::eval::computeEntrySafeBounds;

    // Default [25, 105] m AGL arena, radius 70 m, arm at 55 m AGL
    const FlightArena arena;
    const EntrySafeBounds b = computeEntrySafeBounds(arena);
    EXPECT_DOUBLE_EQ(b.maxRadius_m, 55.0);   // 70 - 15 m margin
    EXPECT_DOUBLE_EQ(b.minAltNed_m, -40.0);  // 95 m AGL (10 m below 105 m ceiling)
    EXPECT_DOUBLE_EQ(b.maxAltNed_m, +20.0);  // 35 m AGL (10 m above 25 m floor)

    // Extreme upward offset (-100 m NED) clamps to -40 m (95 m AGL, inside arena)
    ScenarioMetadata mUp;
    mUp.entryAltOffset = static_cast<gp_scalar>(-100.0);
    applyVariationScale(mUp, static_cast<gp_scalar>(1.0), arena);
    EXPECT_FLOAT_EQ(mUp.entryAltOffset, static_cast<gp_scalar>(-40.0));
    AircraftState sUp{0, 15.0f, gp_vec3(15.0f, 0, 0), gp_quat::Identity(),
                      gp_vec3(0, 0, mUp.entryAltOffset), 0, 0, 0, 0};
    EXPECT_EQ(checkArenaBounds(sUp, arena), ArenaEgressKind::NONE);

    // Extreme downward offset (+50 m NED) clamps to +20 m (35 m AGL, NOT stale +3 m)
    ScenarioMetadata mDown;
    mDown.entryAltOffset = static_cast<gp_scalar>(50.0);
    applyVariationScale(mDown, static_cast<gp_scalar>(1.0), arena);
    EXPECT_FLOAT_EQ(mDown.entryAltOffset, static_cast<gp_scalar>(20.0));
    AircraftState sDown{0, 15.0f, gp_vec3(15.0f, 0, 0), gp_quat::Identity(),
                        gp_vec3(0, 0, mDown.entryAltOffset), 0, 0, 0, 0};
    EXPECT_EQ(checkArenaBounds(sDown, arena), ArenaEgressKind::NONE);

    // Extreme horizontal offset (80, 60) -> norm 100 clamps to 55 preserving bearing
    ScenarioMetadata mHoriz;
    mHoriz.entryNorthOffset = static_cast<gp_scalar>(80.0);
    mHoriz.entryEastOffset  = static_cast<gp_scalar>(60.0);
    applyVariationScale(mHoriz, static_cast<gp_scalar>(1.0), arena);
    EXPECT_NEAR(mHoriz.entryNorthOffset, 44.0, 1e-4);
    EXPECT_NEAR(mHoriz.entryEastOffset,  33.0, 1e-4);

    // Custom arena {100, 15, 125} -> {85, -60, +30}
    const FlightArena custom{100.0f, 15.0f, 125.0f};
    const EntrySafeBounds cb = computeEntrySafeBounds(custom);
    EXPECT_DOUBLE_EQ(cb.maxRadius_m, 85.0);
    EXPECT_DOUBLE_EQ(cb.minAltNed_m, -60.0);
    EXPECT_DOUBLE_EQ(cb.maxAltNed_m, +30.0);
}

// 046-t2: When rampWind=false (tracker mode sharing M1 source airspace),
// applyVariationScale ramps chase entry pose/position dither cleanly 0 -> 1
// while leaving windDirectionOffset bit-identical at full scale (1.0).
TEST(CraftVariation, RampWindFalsePinsWindWhileRampingChaseEntry) {
    const autoc::eval::FlightArena arena;
    ScenarioMetadata m;
    m.entryHeadingOffset = static_cast<gp_scalar>(0.5);
    m.entryRollOffset    = static_cast<gp_scalar>(-0.4);
    m.entryPitchOffset   = static_cast<gp_scalar>(0.3);
    m.entrySpeedFactor   = static_cast<gp_scalar>(1.10);
    m.entryNorthOffset   = static_cast<gp_scalar>(12.0);
    m.entryEastOffset    = static_cast<gp_scalar>(-8.0);
    m.entryAltOffset     = static_cast<gp_scalar>(6.0);
    m.windDirectionOffset = static_cast<gp_scalar>(1.234);

    // At scale=0.0 with rampWind=false: entry zeroes out, wind stays 1.234!
    ScenarioMetadata m0 = m;
    applyVariationScale(m0, static_cast<gp_scalar>(0.0), arena, /*rampWind=*/false);
    EXPECT_FLOAT_EQ(m0.entryHeadingOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.entryRollOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.entryPitchOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.entrySpeedFactor, 1.0f);
    EXPECT_FLOAT_EQ(m0.entryNorthOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.entryEastOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.entryAltOffset, 0.0f);
    EXPECT_FLOAT_EQ(m0.windDirectionOffset, static_cast<gp_scalar>(1.234));

    // At scale=0.5 with rampWind=false: entry halves, wind STILL 1.234!
    ScenarioMetadata mHalf = m;
    applyVariationScale(mHalf, static_cast<gp_scalar>(0.5), arena, /*rampWind=*/false);
    EXPECT_NEAR(mHalf.entryHeadingOffset, 0.25, 1e-6);
    EXPECT_NEAR(mHalf.entryNorthOffset, 6.0, 1e-6);
    EXPECT_FLOAT_EQ(mHalf.windDirectionOffset, static_cast<gp_scalar>(1.234));

    // Backward compat (M1 default rampWind=true): scale=0.0 zeroes windDirectionOffset
    ScenarioMetadata m1 = m;
    applyVariationScale(m1, static_cast<gp_scalar>(0.0), arena, /*rampWind=*/true);
    EXPECT_FLOAT_EQ(m1.windDirectionOffset, 0.0f);
}

// F-08: INAV throttle curve (min_check=1100 deadzone, 5% idle jump, compressed
// slope) + first-order thrust lag (craftThrustTau active at nominal thrustScale=1.0).
TEST(SimParity_045, ThrottleCurveAndFirstOrderThrustLag_F08) {
    using autoc::control::inavThrottleCurve;
    using autoc::control::stepFirstOrderLag;

    // Deadzone [-1.0, -0.80) -> motor OFF (0.0)
    EXPECT_DOUBLE_EQ(inavThrottleCurve(-1.0), 0.0);
    EXPECT_DOUBLE_EQ(inavThrottleCurve(-0.90), 0.0);
    EXPECT_DOUBLE_EQ(inavThrottleCurve(-0.8001), 0.0);

    // Idle step jump at -0.80 (1100 us -> 1050 us = 5%)
    EXPECT_NEAR(inavThrottleCurve(-0.80), 0.05, 1e-12);

    // Midpoint thr=0.0 -> 0.05 + 0.95 * 0.80 / 1.80 = 0.472222... (1472.2 us)
    EXPECT_NEAR(inavThrottleCurve(0.0), 0.05 + 0.95 * 0.80 / 1.80, 1e-12);

    // Full throttle +1.0 -> 1.0 (2000 us)
    EXPECT_NEAR(inavThrottleCurve(1.0), 1.0, 1e-12);

    // First-order thrust lag: tau=0 is instant; tau=0.150 s at dt=0.005 s reaches
    // 1 - 1/e after 30 steps (t == tau), independently of craftThrustScale == 1.0.
    EXPECT_DOUBLE_EQ(stepFirstOrderLag(0.0, 1.0, 0.005, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(stepFirstOrderLag(0.4, 1.0, 0.0, 0.150), 0.4);

    double state = 0.0;
    for (int i = 0; i < 30; ++i) {
        state = stepFirstOrderLag(state, 1.0, 0.005, 0.150);
    }
    EXPECT_NEAR(state, 1.0 - std::exp(-1.0), 1e-9);

    // Spindown 1.0 -> 0.0 decays to 1/e at t == tau
    state = 1.0;
    for (int i = 0; i < 30; ++i) {
        state = stepFirstOrderLag(state, 0.0, 0.005, 0.150);
    }
    EXPECT_NEAR(state, std::exp(-1.0), 1e-9);
}

// F-11 & F-13c: CD_stall="0.10" survives scenario reset (not overwritten to 0.05
// in initAirplaneState) and autoc_sensor_substep runs AFTER ls_accel() so
// a_world and q share the same substep timestamp.
TEST(SimParity_045, CdStallSurvivesResetAndSubstepOrder_F11_F13c) {
    const std::string xml = readRepoFile("crrcsim/models/hb1_streamer.xml");
    ASSERT_FALSE(xml.empty());
    EXPECT_NE(xml.find("CD_stall=\"0.10\""), std::string::npos);

    const std::string fdm = readRepoFile("crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp");
    ASSERT_FALSE(fdm.empty());

    // F-11: initAirplaneState must not assign CD_stall = ...
    const size_t initStart = fdm.find("CRRC_AirplaneSim_Larcsim::initAirplaneState(");
    const size_t initEnd   = fdm.find("CRRC_AirplaneSim_Larcsim::update(", initStart);
    ASSERT_NE(initStart, std::string::npos);
    ASSERT_NE(initEnd, std::string::npos);
    const std::string initBody = stripLineComments(fdm.substr(initStart, initEnd - initStart));
    EXPECT_EQ(initBody.find("CD_stall"), std::string::npos);

    // F-13c: inside update(), autoc_sensor_substep(dt) must appear strictly AFTER ls_accel(
    const size_t updEnd = fdm.find("CRRC_AirplaneSim_Larcsim::CRRC_AirplaneSim_Larcsim(", initEnd);
    ASSERT_NE(updEnd, std::string::npos);
    const std::string updBody = stripLineComments(fdm.substr(initEnd, updEnd - initEnd));
    const size_t accelPos  = updBody.find("ls_accel(");
    const size_t sensorPos = updBody.find("autoc_sensor_substep(");
    ASSERT_NE(accelPos, std::string::npos);
    ASSERT_NE(sensorPos, std::string::npos);
    EXPECT_GT(sensorPos, accelPos)
        << "autoc_sensor_substep(dt) must run AFTER ls_accel() to avoid 5 ms a_world/q skew";
}

// ============================================================================
// 045 Parity + Perf Upgrade Mars Climate Orbiter Tests:
//   - ClassSubSeeds::simNoise (slot 5 append-only)
//   - Latency + jitter (5 ms rounding, [5, 45] ms clamp, determinism, jitter=0)
//   - Gyro bias sign & magnitude in NN (applyImuGyroImperfections / Cached) & ACRO
//   - Compass/yaw WORLD-Z LEFT-multiply (exact +yaw NED shift, 0 gyro/accel coupling)
//   - Cached IMU 3x3 matrix + LocalToBody specific force + Dryden diagonal math
// ============================================================================

TEST(SimNoiseParity_045, SimNoiseSlotAppendedWithoutPerturbingSlots0To4) {
    using autoc::util::ScenarioRootPRNG;
    using autoc::util::mixClassSubSeed;

    const uint64_t seed = 0x51A015E00045ULL;
    const auto sub = deriveClassSubSeeds(seed);
    ScenarioRootPRNG root(seed);
    EXPECT_EQ(sub.wind,     mixClassSubSeed(root.next()));
    EXPECT_EQ(sub.rabbit,   mixClassSubSeed(root.next()));
    EXPECT_EQ(sub.entry,    mixClassSubSeed(root.next()));
    EXPECT_EQ(sub.craft,    mixClassSubSeed(root.next()));
    EXPECT_EQ(sub.camera,   mixClassSubSeed(root.next()));
    EXPECT_EQ(sub.simNoise, mixClassSubSeed(root.next()));

    EXPECT_NE(sub.simNoise, 0u);
    EXPECT_NE(sub.simNoise, sub.wind);
    EXPECT_NE(sub.simNoise, sub.craft);
    EXPECT_NE(sub.simNoise, sub.camera);
}

TEST(SimNoiseParity_045, LatencyJitterRoundingClampDeterminismAndZeroSigma) {
    using autoc::control::clampAndRoundLatencyMsec;
    using autoc::control::sampleComputeLatencyMsec;

    // Exact 5 ms rounding + [5, 45] ms hard clamp
    EXPECT_EQ(clampAndRoundLatencyMsec(-10.0), 5UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(0.0),   5UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(2.4),   5UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(7.4),   5UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(7.6),   10UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(22.4),  20UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(22.6),  25UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(27.4),  25UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(27.6),  30UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(45.0),  45UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(47.6),  45UL);
    EXPECT_EQ(clampAndRoundLatencyMsec(99.0),  45UL);

    // jitter = 0 exactness across 100 draws
    {
        ClassPRNG prng(0x123456u);
        for (int i = 0; i < 100; ++i) {
            EXPECT_EQ(sampleComputeLatencyMsec(10UL, 0.0, prng), 10UL);
            EXPECT_EQ(sampleComputeLatencyMsec(25UL, 0.0, prng), 25UL);
        }
    }

    // Deterministic replay + distribution bounds for mean=25, sigma=6.0
    // (2.5*sigma = 15 ms -> every draw in [10, 40] ms and a multiple of 5 ms)
    {
        const uint32_t subSeed = deriveClassSubSeeds(0xCAFE045ULL).simNoise;
        ClassPRNG prngA(subSeed), prngB(subSeed);
        double sum = 0.0;
        unsigned long minLat = 100, maxLat = 0;
        constexpr int N = 2000;
        for (int i = 0; i < N; ++i) {
            const unsigned long a = sampleComputeLatencyMsec(25UL, 6.0, prngA);
            const unsigned long b = sampleComputeLatencyMsec(25UL, 6.0, prngB);
            ASSERT_EQ(a, b) << "latency draw diverged at tick " << i;
            ASSERT_EQ(a % 5UL, 0UL) << "latency not a 5 ms substep multiple: " << a;
            ASSERT_GE(a, 10UL);
            ASSERT_LE(a, 40UL);
            minLat = std::min(minLat, a);
            maxLat = std::max(maxLat, a);
            sum += static_cast<double>(a);
        }
        EXPECT_NEAR(sum / N, 25.0, 1.0);
        EXPECT_LE(minLat, 15UL);
        EXPECT_GE(maxLat, 35UL);
    }

    // Extreme sigma=20.0 still respects [5, 45] ms hard clamp so single-slot
    // gPendingCommand never overwrites across 50 ms frames.
    {
        ClassPRNG prng(0xBEEF045u);
        unsigned long minLat = 100, maxLat = 0;
        for (int i = 0; i < 5000; ++i) {
            const unsigned long lat = sampleComputeLatencyMsec(25UL, 20.0, prng);
            ASSERT_GE(lat, 5UL);
            ASSERT_LE(lat, 45UL);
            ASSERT_EQ(lat % 5UL, 0UL);
            minLat = std::min(minLat, lat);
            maxLat = std::max(maxLat, lat);
        }
        EXPECT_EQ(minLat, 5UL);
        EXPECT_EQ(maxLat, 45UL);
    }
}

TEST(SimNoiseParity_045, GyroBiasSignAndMagnitudeInNnAndAcro) {
    using autoc::control::ImuImperfections;
    using autoc::control::CachedImuTransform;
    using autoc::control::applyImuGyroImperfections;
    using autoc::control::InavFwRateGains;
    using autoc::control::InavFwRateState;
    using autoc::control::inavFwRateStep;

    constexpr double kDeg2Rad = M_PI / 180.0;
    constexpr double kRad2Deg = 180.0 / M_PI;

    ImuImperfections imp;
    imp.misalignRollDeg  = -1.8;
    imp.misalignPitchDeg =  2.3;
    imp.misalignYawDeg   = -3.1;
    imp.gyroScaleX       =  1.03;
    imp.gyroScaleY       =  0.97;
    imp.gyroScaleZ       =  1.01;
    imp.gyroBiasRadS[0]  = +0.6 * kDeg2Rad;   // +0.6 deg/s roll bias
    imp.gyroBiasRadS[1]  = -0.9 * kDeg2Rad;   // -0.9 deg/s pitch bias
    imp.gyroBiasRadS[2]  = +1.2 * kDeg2Rad;   // +1.2 deg/s yaw bias

    CachedImuTransform cached;
    cached.build(imp, 0.0);

    // 1) Stationary craft (omega = 0): both uncached and cached NN paths read exact bias
    double ux, uy, uz, cx, cy, cz;
    applyImuGyroImperfections(imp, 0.0, 0.0, 0.0, ux, uy, uz);
    cached.applyGyro(0.0, 0.0, 0.0, cx, cy, cz);
    EXPECT_NEAR(ux, imp.gyroBiasRadS[0], 1e-12);
    EXPECT_NEAR(uy, imp.gyroBiasRadS[1], 1e-12);
    EXPECT_NEAR(uz, imp.gyroBiasRadS[2], 1e-12);
    EXPECT_NEAR(cx, ux, 1e-12);
    EXPECT_NEAR(cy, uy, 1e-12);
    EXPECT_NEAR(cz, uz, 1e-12);

    // 2) Moving craft: cached matches uncached to < 1e-12
    applyImuGyroImperfections(imp, 0.8, -0.4, 0.25, ux, uy, uz);
    cached.applyGyro(0.8, -0.4, 0.25, cx, cy, cz);
    EXPECT_NEAR(cx, ux, 1e-12);
    EXPECT_NEAR(cy, uy, 1e-12);
    EXPECT_NEAR(cz, uz, 1e-12);

    // 3) ACRO inner loop fed biased gyro at zero command + zero true body rate:
    //    +0.6 deg/s phantom roll rate -> negative P restoring output (-0.6 * kP),
    //    -0.9 deg/s phantom pitch rate -> positive P restoring output (+0.9 * kP).
    InavFwRateGains gRoll;
    gRoll.kI = 0.0; gRoll.kD = 0.0; gRoll.kFF = 0.0; gRoll.gyroLpfHz = 0.0;
    InavFwRateState sRoll;
    cached.applyGyro(0.0, 0.0, 0.0, cx, cy, cz);
    const double outRoll = inavFwRateStep(gRoll, sRoll, 0.005, 0.0, cx * kRad2Deg);
    EXPECT_NEAR(outRoll, -0.6 * gRoll.kP, 1e-9);
    EXPECT_LT(outRoll, 0.0);

    InavFwRateGains gPitch = autoc::control::pitchGainsDefault();
    gPitch.kI = 0.0; gPitch.kD = 0.0; gPitch.kFF = 0.0; gPitch.gyroLpfHz = 0.0;
    InavFwRateState sPitch;
    const double outPitch = inavFwRateStep(gPitch, sPitch, 0.005, 0.0, cy * kRad2Deg);
    EXPECT_NEAR(outPitch, +0.9 * gPitch.kP, 1e-9);
    EXPECT_GT(outPitch, 0.0);

    // 4) Zero cross-coupling from gyro bias onto accel
    ImuImperfections impNoGyroBias = imp;
    impNoGyroBias.gyroBiasRadS[0] = impNoGyroBias.gyroBiasRadS[1] = impNoGyroBias.gyroBiasRadS[2] = 0.0;
    CachedImuTransform cachedNoBias;
    cachedNoBias.build(impNoGyroBias, 0.0);
    double ax1, ay1, az1, ax2, ay2, az2;
    cached.applyAccel(0.15, -0.25, -1.0, ax1, ay1, az1);
    cachedNoBias.applyAccel(0.15, -0.25, -1.0, ax2, ay2, az2);
    EXPECT_DOUBLE_EQ(ax1, ax2);
    EXPECT_DOUBLE_EQ(ay1, ay2);
    EXPECT_DOUBLE_EQ(az1, az2);
}

TEST(SimNoiseParity_045, CompassYawWorldZLeftMultiplyExactHeadingShiftZeroImuCoupling) {
    using autoc::control::ImuImperfections;
    using autoc::control::CachedImuTransform;
    using autoc::control::imuMisalignQuatWxyz;

    constexpr double kDeg2Rad = M_PI / 180.0;
    constexpr double kRad2Deg = 180.0 / M_PI;

    auto makeQuatRPY = [](double rollDeg, double pitchDeg, double yawDeg) {
        const Eigen::AngleAxisd rz(yawDeg * kDeg2Rad, Eigen::Vector3d::UnitZ());
        const Eigen::AngleAxisd ry(pitchDeg * kDeg2Rad, Eigen::Vector3d::UnitY());
        const Eigen::AngleAxisd rx(rollDeg * kDeg2Rad, Eigen::Vector3d::UnitX());
        return Eigen::Quaterniond(rz * ry * rx);
    };

    // 1) Pure compass yaw (+12 deg) on banked+pitched+yawed craft (roll=+30, pitch=+20, yaw=+45):
    //    WORLD-Z LEFT-multiply shifts NED heading to exact +57 deg while leaving
    //    roll (+30 deg) and pitch (+20 deg) completely invariant!
    //    (A buggy RIGHT-multiply qTrue * q_z would corrupt roll and pitch!)
    {
        ImuImperfections nom;
        CachedImuTransform cached;
        const double yawOffsetDeg = +12.0;
        cached.build(nom, yawOffsetDeg * kDeg2Rad);

        const Eigen::Quaterniond qTrue = makeQuatRPY(30.0, 20.0, 45.0);
        double ow, ox, oy, oz;
        cached.applyObservedAttitudeWxyz(qTrue.w(), qTrue.x(), qTrue.y(), qTrue.z(),
                                         ow, ox, oy, oz);
        const gp_quat qObs(static_cast<gp_scalar>(ow),
                           static_cast<gp_scalar>(ox),
                           static_cast<gp_scalar>(oy),
                           static_cast<gp_scalar>(oz));
        const gp_vec3 rpy = quatToTaitBryanRPY(qObs);
        EXPECT_NEAR(rpy.x() * kRad2Deg, 30.0, 1e-4);
        EXPECT_NEAR(rpy.y() * kRad2Deg, 20.0, 1e-4);
        EXPECT_NEAR(rpy.z() * kRad2Deg, 57.0, 1e-4);

        // Contrast against a buggy RIGHT-multiply to confirm the test discriminates
        const Eigen::Quaterniond qRightBug =
            qTrue * Eigen::Quaterniond(Eigen::AngleAxisd(yawOffsetDeg * kDeg2Rad, Eigen::Vector3d::UnitZ()));
        const gp_vec3 rpyBug = quatToTaitBryanRPY(gp_quat(
            static_cast<gp_scalar>(qRightBug.w()),
            static_cast<gp_scalar>(qRightBug.x()),
            static_cast<gp_scalar>(qRightBug.y()),
            static_cast<gp_scalar>(qRightBug.z())));
        EXPECT_GT(std::abs(rpyBug.x() * kRad2Deg - 30.0) + std::abs(rpyBug.y() * kRad2Deg - 20.0), 1.0);

        // Zero gyro/accel cross-coupling from compass yaw offset
        double gx, gy, gz, ax, ay, az;
        cached.applyGyro(0.7, -0.3, 0.5, gx, gy, gz);
        cached.applyAccel(0.2, -0.1, -1.0, ax, ay, az);
        EXPECT_DOUBLE_EQ(gx, 0.7);
        EXPECT_DOUBLE_EQ(gy, -0.3);
        EXPECT_DOUBLE_EQ(gz, 0.5);
        EXPECT_DOUBLE_EQ(ax, 0.2);
        EXPECT_DOUBLE_EQ(ay, -0.1);
        EXPECT_DOUBLE_EQ(az, -1.0);
    }

    // 2) Combined compass yaw + 3-axis board misalignment matches
    //    q_z(compassYaw) * qTrue * qBodyFromImu to < 1e-12
    {
        ImuImperfections imp;
        imp.misalignRollDeg  = -2.4;
        imp.misalignPitchDeg =  3.1;
        imp.misalignYawDeg   = -4.5;
        const double compassYawRad = -8.5 * kDeg2Rad;

        CachedImuTransform cached;
        cached.build(imp, compassYawRad);

        const Eigen::Quaterniond qTrue = makeQuatRPY(-25.0, 14.0, 110.0);
        double ow, ox, oy, oz;
        cached.applyObservedAttitudeWxyz(qTrue.w(), qTrue.x(), qTrue.y(), qTrue.z(),
                                         ow, ox, oy, oz);

        double bw, bx, by, bz;
        imuMisalignQuatWxyz(imp.misalignRollDeg, imp.misalignPitchDeg, imp.misalignYawDeg,
                            bw, bx, by, bz);
        const Eigen::Quaterniond qBodyFromImu(bw, bx, by, bz);
        const Eigen::Quaterniond qZ(Eigen::AngleAxisd(compassYawRad, Eigen::Vector3d::UnitZ()));
        const Eigen::Quaterniond qRef = (qZ * qTrue * qBodyFromImu).normalized();

        // Compare up to quaternion sign (q == -q)
        const double dot = ow * qRef.w() + ox * qRef.x() + oy * qRef.y() + oz * qRef.z();
        EXPECT_NEAR(std::abs(dot), 1.0, 1e-12);
    }
}

TEST(SimPerfMath_045, CachedImuMatrixAndLocalToBodyMatchUncachedReference) {
    using autoc::control::ImuImperfections;
    using autoc::control::CachedImuTransform;
    using autoc::control::rotateBodyToImu;
    using autoc::control::applyImuGyroImperfections;
    using autoc::control::applyImuAccelImperfections;

    // 1) Cached 3x3 IMU rotation matrix matches uncached rotateBodyToImu to < 1e-12
    const double angles[][3] = {
        {0.0, 0.0, 0.0},
        {5.0, 0.0, 0.0},
        {0.0, -4.5, 0.0},
        {0.0, 0.0, 6.2},
        {-3.6, 3.7, 4.2},
        {12.5, -8.3, 19.7}
    };
    const double vecs[][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, -1.0},
        {0.8, -0.4, -1.1},
        {-1.7, 2.3, 0.6}
    };

    for (const auto& a : angles) {
        ImuImperfections imp;
        imp.misalignRollDeg  = a[0];
        imp.misalignPitchDeg = a[1];
        imp.misalignYawDeg   = a[2];
        imp.gyroScaleX = 1.04; imp.gyroScaleY = 0.96; imp.gyroScaleZ = 1.02;
        imp.gyroBiasRadS[0] = 0.01; imp.gyroBiasRadS[1] = -0.02; imp.gyroBiasRadS[2] = 0.015;
        imp.accelScaleX = 0.98; imp.accelScaleY = 1.03; imp.accelScaleZ = 0.97;
        imp.accelBiasX = 0.03; imp.accelBiasY = -0.05; imp.accelBiasZ = 0.02;

        CachedImuTransform cached;
        cached.build(imp, 0.07);

        for (const auto& v : vecs) {
            double rx1, ry1, rz1, rx2, ry2, rz2;
            rotateBodyToImu(a[0], a[1], a[2], v[0], v[1], v[2], rx1, ry1, rz1);
            cached.rotateBodyToImu(v[0], v[1], v[2], rx2, ry2, rz2);
            EXPECT_NEAR(rx2, rx1, 1e-12);
            EXPECT_NEAR(ry2, ry1, 1e-12);
            EXPECT_NEAR(rz2, rz1, 1e-12);

            applyImuGyroImperfections(imp, v[0], v[1], v[2], rx1, ry1, rz1);
            cached.applyGyro(v[0], v[1], v[2], rx2, ry2, rz2);
            EXPECT_NEAR(rx2, rx1, 1e-12);
            EXPECT_NEAR(ry2, ry1, 1e-12);
            EXPECT_NEAR(rz2, rz1, 1e-12);

            applyImuAccelImperfections(imp, v[0], v[1], v[2], rx1, ry1, rz1);
            cached.applyAccel(v[0], v[1], v[2], rx2, ry2, rz2);
            EXPECT_NEAR(rx2, rx1, 1e-12);
            EXPECT_NEAR(ry2, ry1, 1e-12);
            EXPECT_NEAR(rz2, rz1, 1e-12);
        }
    }

    // 2) EOM01 LocalToBody formula matches bodySpecificForce(accWorld, q, g) to < 1e-6
    const Eigen::Quaterniond quats[] = {
        Eigen::Quaterniond::Identity(),
        Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d(0.3, -0.6, 0.74).normalized())),
        Eigen::Quaterniond(Eigen::AngleAxisd(-1.4, Eigen::Vector3d(-0.5, 0.8, 0.33).normalized()))
    };
    const double g = 32.174;
    const Eigen::Vector3d aWorld(5.2, -11.4, 3.8);
    for (const auto& qd : quats) {
        const double e0 = qd.w(), e1 = qd.x(), e2 = qd.y(), e3 = qd.z();
        Eigen::Matrix3d L;
        L(0,0) = e0*e0 + e1*e1 - e2*e2 - e3*e3;
        L(0,1) = 2*(e1*e2 + e0*e3);
        L(0,2) = 2*(e1*e3 - e0*e2);
        L(1,0) = 2*(e1*e2 - e0*e3);
        L(1,1) = e0*e0 - e1*e1 + e2*e2 - e3*e3;
        L(1,2) = 2*(e2*e3 + e0*e1);
        L(2,0) = 2*(e1*e3 + e0*e2);
        L(2,1) = 2*(e2*e3 - e0*e1);
        L(2,2) = e0*e0 - e1*e1 - e2*e2 + e3*e3;

        const Eigen::Vector3d sfFast = L * (aWorld - Eigen::Vector3d(0.0, 0.0, g)) / g;
        const gp_quat qf(static_cast<gp_scalar>(e0), static_cast<gp_scalar>(e1),
                         static_cast<gp_scalar>(e2), static_cast<gp_scalar>(e3));
        const gp_vec3 af(static_cast<gp_scalar>(aWorld.x()),
                         static_cast<gp_scalar>(aWorld.y()),
                         static_cast<gp_scalar>(aWorld.z()));
        const gp_vec3 sfRef = autoc::eval::bodySpecificForce(af, qf, static_cast<gp_scalar>(g)).g_units;
        EXPECT_NEAR(sfFast.x(), sfRef.x(), 1e-5);
        EXPECT_NEAR(sfFast.y(), sfRef.y(), 1e-5);
        EXPECT_NEAR(sfFast.z(), sfRef.z(), 1e-5);
    }
}

TEST(SimPerfMath_045, DrydenDiagonalTransformMatchesFullMatrixMultiply) {
    using autoc::control::transformDrydenDiagonals;

    // Test both horizontal wind (wz == 0) AND thermal updraft (wz != 0 -> wx^2+wy^2 < 1)
    const Eigen::Vector3d winds[] = {
        Eigen::Vector3d(10.0, 0.0, 0.0),
        Eigen::Vector3d(-8.5, 5.2, 0.0),
        Eigen::Vector3d(6.0, -7.0, -4.5),   // thermal updraft
        Eigen::Vector3d(-3.0, 4.0, 6.0)     // downdraft
    };
    const Eigen::Quaterniond orientations[] = {
        Eigen::Quaterniond::Identity(),
        Eigen::Quaterniond(Eigen::AngleAxisd(0.9, Eigen::Vector3d(0.2, 0.8, -0.5).normalized())),
        Eigen::Quaterniond(Eigen::AngleAxisd(-2.1, Eigen::Vector3d(-0.7, 0.3, 0.6).normalized()))
    };

    const double Lu_in = 142.3, Lv_in = 71.15, Lw_in = 27.5;
    const double sigu_in = 2.41, sigw_in = 1.37;

    for (const auto& wRaw : winds) {
        const Eigen::Vector3d w = wRaw.normalized();
        Eigen::Matrix3d W;
        W << w.x(), -w.y(), 0.0,
             w.y(),  w.x(), 0.0,
             0.0,    0.0,   1.0;

        Eigen::Matrix3d L_diag = Eigen::Vector3d(Lu_in, Lv_in, Lw_in).asDiagonal();
        Eigen::Matrix3d S_diag = Eigen::Vector3d(sigu_in, sigu_in, sigw_in).asDiagonal();

        for (const auto& q : orientations) {
            const Eigen::Matrix3d Lmat = q.toRotationMatrix();
            const Eigen::Matrix3d L_ref = Lmat * (W * (L_diag * W.transpose())) * Lmat.transpose();
            const Eigen::Matrix3d S_ref = Lmat * (W * (S_diag * W.transpose())) * Lmat.transpose();

            double Larr[3][3];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    Larr[r][c] = Lmat(r, c);

            double Lu_out, Lv_out, Lw_out, sigu_out, sigv_out, sigw_out;
            transformDrydenDiagonals(Larr, w.x(), w.y(),
                                     Lu_in, Lv_in, Lw_in, sigu_in, sigw_in,
                                     Lu_out, Lv_out, Lw_out, sigu_out, sigv_out, sigw_out);

            EXPECT_NEAR(Lu_out,   L_ref(0, 0), 1e-12);
            EXPECT_NEAR(Lv_out,   L_ref(1, 1), 1e-12);
            EXPECT_NEAR(Lw_out,   L_ref(2, 2), 1e-12);
            EXPECT_NEAR(sigu_out, S_ref(0, 0), 1e-12);
            EXPECT_NEAR(sigv_out, S_ref(1, 1), 1e-12);
            EXPECT_NEAR(sigw_out, S_ref(2, 2), 1e-12);
        }
    }

    // Single pow(factor, 0.4) reuse check: p04^3 == pow(factor, 1.2)
    for (double alt : {10.0, 55.0, 180.0, 500.0, 1000.0}) {
        const double factor = 1.0 / (0.177 + 0.000823 * alt);
        const double p04 = std::pow(factor, 0.4);
        EXPECT_NEAR(alt * (p04 * p04 * p04), alt * std::pow(factor, 1.2), 1e-10);
    }
}
