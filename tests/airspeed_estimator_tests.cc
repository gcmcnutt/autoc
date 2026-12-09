#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "autoc/eval/airspeed_estimator.h"

using namespace autoc::eval;

TEST(AirspeedEstimator, HeadwindIncreasesAndTailwindDecreasesAirspeed) {
    // Mars Climate Orbiter sign + magnitude check:
    // Craft flying North at 10 m/s groundspeed into a 6 m/s headwind
    // (airmass moving South = -6 m/s N) => true airspeed = 16 m/s (> groundspeed).
    const gp_vec3 vHeadGnd(10.0f, 0.0f, 0.0f);
    const gp_vec3 wHead = sanitizeHorizontalWindSnapshot(-6.0f, 0.0f);
    EXPECT_NEAR(estimateAirspeedFromWindSnapshot(vHeadGnd, wHead), 16.0f, 1e-5f);

    // Craft flying North at 20 m/s groundspeed with a 6 m/s tailwind
    // (airmass moving North = +6 m/s N) => true airspeed = 14 m/s (< groundspeed).
    const gp_vec3 vTailGnd(20.0f, 0.0f, 0.0f);
    const gp_vec3 wTail = sanitizeHorizontalWindSnapshot(+6.0f, 0.0f);
    EXPECT_NEAR(estimateAirspeedFromWindSnapshot(vTailGnd, wTail), 14.0f, 1e-5f);
}

TEST(AirspeedEstimator, AllAttitudeVerticalDiveAndZeroVerticalWindInvariant) {
    // Vertical dive at +20 m/s Down with 5 m/s North horizontal wind:
    // air velocity = (-5, 0, +20) => norm = sqrt(425) = 20.6155 m/s.
    const gp_vec3 vDive(0.0f, 0.0f, 20.0f);
    // Even if a caller passes nonzero Z in windSnapshotNedMps, vertical wind
    // MUST be ignored (INAV wind[2] AoA artifact protection).
    const gp_vec3 wWithBadZ(5.0f, 0.0f, 6.82f);
    EXPECT_NEAR(estimateAirspeedFromWindSnapshot(vDive, wWithBadZ),
                std::sqrt(25.0f + 400.0f), 1e-4f);

    // Zero wind => identically equals 3D groundspeed.
    const gp_vec3 vClimb(8.0f, -6.0f, -10.0f);
    EXPECT_NEAR(estimateAirspeedFromWindSnapshot(vClimb, gp_vec3::Zero()),
                vClimb.norm(), 1e-5f);
}

TEST(AirspeedEstimator, SanitizeClampsHorizontalAndZeroesVertical) {
    const gp_vec3 clamped = sanitizeHorizontalWindSnapshot(42.0f, -30.0f);
    EXPECT_FLOAT_EQ(clamped.x(),  kMaxSanityWindMps);
    EXPECT_FLOAT_EQ(clamped.y(), -kMaxSanityWindMps);
    EXPECT_FLOAT_EQ(clamped.z(),  0.0f);
}

TEST(AirspeedEstimator, SimWindSnapshotErrorIsBoundedDeterministicAndOptional) {
    std::mt19937 rng1(12345u), rng2(12345u);
    const gp_vec3 e1 = drawWindSnapshotErrorNed(rng1);
    const gp_vec3 e2 = drawWindSnapshotErrorNed(rng2);
    EXPECT_FLOAT_EQ(e1.x(), e2.x());
    EXPECT_FLOAT_EQ(e1.y(), e2.y());
    EXPECT_FLOAT_EQ(e1.z(), 0.0f);

    const float lim = kWindEstimateErrorClampSigma * kWindEstimateErrorSigmaMps;
    for (int i = 0; i < 500; ++i) {
        const gp_vec3 e = drawWindSnapshotErrorNed(rng1);
        EXPECT_LE(std::abs(e.x()), lim + 1e-5f);
        EXPECT_LE(std::abs(e.y()), lim + 1e-5f);
        EXPECT_FLOAT_EQ(e.z(), 0.0f);
    }

    // With enableError=false, snapshot captures exact horizontal launch airmass.
    const gp_vec3 launchWind(4.0f, -3.0f, 1.8f);
    const gp_vec3 snapClean = makeSimWindSnapshot(launchWind, e1, /*enableError=*/false);
    EXPECT_FLOAT_EQ(snapClean.x(),  4.0f);
    EXPECT_FLOAT_EQ(snapClean.y(), -3.0f);
    EXPECT_FLOAT_EQ(snapClean.z(),  0.0f);

    // With enableError=true, snapshot adds horizontal residual error and zeroes Z.
    const gp_vec3 snapNoisy = makeSimWindSnapshot(launchWind, e1, /*enableError=*/true);
    EXPECT_NEAR(snapNoisy.x(), 4.0f + e1.x(), 1e-5f);
    EXPECT_NEAR(snapNoisy.y(), -3.0f + e1.y(), 1e-5f);
    EXPECT_FLOAT_EQ(snapNoisy.z(), 0.0f);
}

TEST(AirspeedEstimator, WindSnapshotLatchLoiterEdgeSemantics) {
    WindSnapshotLatch latch;

    // 1. Armed in ACRO (no LOITER) -> engage => stays (0, 0, 0).
    latch.observeIdle(/*isArmed=*/true, /*isPoshold=*/false);
    EXPECT_FALSE(latch.onAutocEngage(/*isPosholdNow=*/false, /*windValid=*/true, 4.0f, -2.0f));
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.norm(), 0.0f);
    EXPECT_FALSE(latch.hasLatchedSnapshot);

    // 2. Climb into LOITER -> engage (LOITER->AUTOC=Y edge) => snapshots (4.0, -2.0, 0).
    latch.observeIdle(/*isArmed=*/true, /*isPoshold=*/true);
    EXPECT_TRUE(latch.onAutocEngage(/*isPosholdNow=*/true, /*windValid=*/true, 4.0f, -2.0f));
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.x(),  4.0f);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.y(), -2.0f);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.z(),  0.0f);
    EXPECT_TRUE(latch.hasLatchedSnapshot);

    // 3. Disengage to ACRO, then Span 2 engage from ACRO => REUSES Span 1 snapshot
    //    even though INAV's running estimator drifted during Span 1 aerobatics!
    latch.observeIdle(/*isArmed=*/true, /*isPoshold=*/false);
    EXPECT_FALSE(latch.onAutocEngage(/*isPosholdNow=*/false, /*windValid=*/true, 9.0f, 9.0f));
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.x(),  4.0f);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.y(), -2.0f);

    // 4. Re-enter LOITER before Span 3, then engage => REFRESHES snapshot!
    latch.observeIdle(/*isArmed=*/true, /*isPoshold=*/true);
    EXPECT_TRUE(latch.onAutocEngage(/*isPosholdNow=*/false, /*windValid=*/true, -3.5f, 1.5f));
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.x(), -3.5f);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.y(),  1.5f);

    // 5. LOITER->AUTOC edge with windValid=false does NOT clobber existing snapshot.
    latch.observeIdle(/*isArmed=*/true, /*isPoshold=*/true);
    EXPECT_FALSE(latch.onAutocEngage(/*isPosholdNow=*/true, /*windValid=*/false, 0.0f, 0.0f));
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.x(), -3.5f);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.y(),  1.5f);

    // 6. Disarm resets snapshot back to (0, 0, 0) for next flight.
    latch.observeIdle(/*isArmed=*/false, /*isPoshold=*/false);
    EXPECT_FLOAT_EQ(latch.snapshotNedMps.norm(), 0.0f);
    EXPECT_FALSE(latch.hasLatchedSnapshot);
}
