// 047 US2 (FR-007, FR-010, SC-002):
// Desktop vs. embedded AeroStandard 6-course geometry parity test.
// Instantiates BOTH desktop GenerateAeroStandard and Xiao EmbeddedPathSelector
// with identical seeds across all 6 courses and asserts bit-identical waypoint
// counts, canonical origin, 3D coordinates, and cumulative odometer distances.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "autoc/eval/pathgen.h"
#include "autoc/eval/pathgen_core.h"
#include "embedded_pathgen_selector.h"

namespace {

void expectPathsIdentical(const std::vector<Path>& desktop,
                          const EmbeddedPathSelector& embedded,
                          const char* label) {
  ASSERT_FALSE(embedded.wasTruncated()) << label << ": embedded buffer truncated";
  ASSERT_EQ(static_cast<int>(desktop.size()), embedded.getSegmentCount())
      << label << ": segment count mismatch";
  ASSERT_GT(desktop.size(), 0u) << label << ": empty path";

  for (size_t i = 0; i < desktop.size(); ++i) {
    const Path& d = desktop[i];
    const Path& e = embedded.getSegment(static_cast<int>(i));
    EXPECT_FLOAT_EQ(d.start[0], e.start[0]) << label << " idx=" << i << " x";
    EXPECT_FLOAT_EQ(d.start[1], e.start[1]) << label << " idx=" << i << " y";
    EXPECT_FLOAT_EQ(d.start[2], e.start[2]) << label << " idx=" << i << " z";
    EXPECT_FLOAT_EQ(d.distanceFromStart, e.distanceFromStart)
        << label << " idx=" << i << " odometer";
  }
}

}  // namespace

TEST(PathgenUnifiedParity, SharedNominalRabbitSpeedConstantIsAchievable) {
  EXPECT_FLOAT_EQ(kDefaultRabbitSpeedMps, 14.0f);
  EXPECT_GT(kDefaultRabbitSpeedMps, 12.5f);  // above idle glide
  EXPECT_LT(kDefaultRabbitSpeedMps, 18.0f);  // leaves full-throttle catch-up headroom
}

TEST(PathgenUnifiedParity, AllSixAeroStandardCoursesMatchBitIdentically_RandomA) {
  constexpr unsigned int kTestSeedA = 12345u;
  constexpr unsigned int kTestSeedB = 13337u;
  setAeroStandardOptions(AeroStandardPath3::SeededRandomA, kTestSeedA);

  GenerateAeroStandard desktopGen;
  EmbeddedPathSelector embeddedGen;

  const char* kNames[6] = {
      "StraightAndLevel", "SpiralClimb", "HorizontalFigureEight",
      "SeededRandomA", "HighPerchSplitS", "SeededRandomB"};

  for (int slot = 0; slot < static_cast<int>(AERO_END_MARKER); ++slot) {
    const std::vector<Path> desktop = desktopGen.method(
        slot, SIM_PATH_BOUNDS, SIM_PATH_HEIGHT_BOUNDS, 0.0f, kTestSeedB);
    embeddedGen.generatePath(slot, 0.0f, kTestSeedB, kTestSeedA, /*slot3RandomA=*/true);
    expectPathsIdentical(desktop, embeddedGen, kNames[slot]);

    // Deterministic courses (slots 0, 1, 2, 4) start at canonical (0, 0, 0)
    if (slot == StraightAndLevel || slot == SpiralClimb ||
        slot == HorizontalFigureEight || slot == HighPerchSplitS) {
      EXPECT_NEAR(desktop[0].start.norm(), 0.0f, 1e-5f) << kNames[slot];
    }
  }
}

TEST(PathgenUnifiedParity, Slot3FortyFiveLoopAlsoMatchesBitIdentically) {
  constexpr unsigned int kTestSeedA = 12345u;
  constexpr unsigned int kTestSeedB = 13337u;
  setAeroStandardOptions(AeroStandardPath3::FortyFiveLoop, kTestSeedA);

  GenerateAeroStandard desktopGen;
  EmbeddedPathSelector embeddedGen;

  const std::vector<Path> desktop = desktopGen.method(
      FortyFiveDegreeAngledLoop, SIM_PATH_BOUNDS, SIM_PATH_HEIGHT_BOUNDS, 0.0f, kTestSeedB);
  embeddedGen.generatePath(
      FortyFiveDegreeAngledLoop, 0.0f, kTestSeedB, kTestSeedA, /*slot3RandomA=*/false);
  expectPathsIdentical(desktop, embeddedGen, "FortyFiveDegreeAngledLoop");
}
