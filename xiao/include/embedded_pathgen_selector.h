#ifndef EMBEDDED_PATHGEN_SELECTOR_H
#define EMBEDDED_PATHGEN_SELECTOR_H

// 047 US2 (FR-010): Thin static-buffer wrapper over the single canonical
// AeroStandard path generator in include/autoc/eval/pathgen_core.h.
// Zero dynamic heap allocation on Xiao nRF52840; preserves independent flight
// generalization seeds (EMBEDDED_PATH_SEED / EMBEDDED_PATH_SEED_A).

#include <autoc/eval/pathgen_core.h>
#include <vector>

// Maximum path length in meters (geometry-only paths have no timing)
constexpr gp_scalar EMBEDDED_MAX_PATH_LENGTH_M = kPathgenMaxPathLengthM;

// Maximum segments based on measured density (0.4m straight, 0.02 rad turns):
// At 2.5x density vs original, Path 4 needs ~892 segments
#define MAX_EMBEDDED_PATH_SEGMENTS 1000
// 043 T100a (operator 2026-10-03): the FLIGHT seeds are intentionally independent of
// autoc.ini (sim trains RandomPathSeedB=13337 / RandomPathSeedA=12345). A different
// random course in the air is a generalization test by design, not a defect.
#define EMBEDDED_PATH_SEED 67890         // slot 5 (SeededRandomB)
#define EMBEDDED_PATH_SEED_A 24680       // slot 3 (SeededRandomA) when EMBEDDED_PATH3_RANDOM_A
#ifndef EMBEDDED_PATH3_RANDOM_A
#define EMBEDDED_PATH3_RANDOM_A 1        // mirrors autoc.ini AeroStandardPath3=randomA (1) | fortyFive (0)
#endif
#define AERO_STANDARD_RANDOM_PATH_SECONDS 15

class EmbeddedPathSelector {
private:
  Path segments[MAX_EMBEDDED_PATH_SEGMENTS];
  int segment_count;
  bool was_truncated;

  struct StaticSink {
    Path* buf;
    int* count;
    bool* truncated;

    bool push(const Path& p) {
      if (*count >= MAX_EMBEDDED_PATH_SEGMENTS) {
        *truncated = true;
        return false;
      }
      buf[(*count)++] = p;
      return true;
    }
    size_t size() const { return static_cast<size_t>(*count); }
    const Path& operator[](size_t i) const { return buf[i]; }
    const Path& back() const { return buf[*count - 1]; }
  };

public:
  EmbeddedPathSelector() : segment_count(0), was_truncated(false) {}

  // Generate selected path at canonical origin (0, 0, 0).
  void generatePath(int pathIndex,
                    gp_scalar /*base*/ = static_cast<gp_scalar>(0.0f),
                    unsigned int seedB = EMBEDDED_PATH_SEED,
                    unsigned int seedA = EMBEDDED_PATH_SEED_A,
                    bool slot3RandomA = (EMBEDDED_PATH3_RANDOM_A != 0)) {
    segment_count = 0;
    was_truncated = false;
    StaticSink sink{segments, &segment_count, &was_truncated};
    autoc::eval::pathgen::generateAeroStandardPath(
        sink, pathIndex, SIM_PATH_BOUNDS, SIM_PATH_HEIGHT_BOUNDS,
        seedA, seedB, slot3RandomA, EMBEDDED_MAX_PATH_LENGTH_M);
  }

  int getSegmentCount() const { return segment_count; }

  const Path& getSegment(int index) const {
    if (index < 0) index = 0;
    if (index >= segment_count) index = segment_count - 1;
    return segments[index];
  }

  void copyToVector(std::vector<Path>& path_vector) const {
    path_vector.clear();
    for (int i = 0; i < segment_count; i++) {
      path_vector.push_back(segments[i]);
    }
  }

  gp_scalar getTotalPathLength() const {
    return segment_count > 0 ? segments[segment_count - 1].distanceFromStart
                             : static_cast<gp_scalar>(0.0f);
  }

  bool wasTruncated() const { return was_truncated; }
};

#endif // EMBEDDED_PATHGEN_SELECTOR_H
