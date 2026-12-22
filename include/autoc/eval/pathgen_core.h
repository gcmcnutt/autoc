#ifndef AUTOC_EVAL_PATHGEN_CORE_H
#define AUTOC_EVAL_PATHGEN_CORE_H

// 047 US2 (FR-007, FR-009, FR-010): Single canonical AeroStandard path
// generator shared by desktop (autoc/crrcsim) and embedded (xiao).
// Header-only, zero heap allocation (templated segment sink), cereal-free.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>

#include "autoc/eval/aircraft_state.h"
#include "autoc/types.h"

#ifndef NUM_SEGMENTS_PER_PATH
#define NUM_SEGMENTS_PER_PATH 16
#endif

// 047 FR-008 / FR-009: Shared nominal M1 target speed (m/s), grounded in
// Article 1's multi-flight speed envelope (~12.5 m/s idle glide, ~15.5 m/s
// cruise, ~19-21 m/s Vmax). Consumed directly by Xiao M1 flight code and
// pinned equal to autoc.ini RabbitSpeedNominal by ini_pair_consistency_tests.
constexpr gp_scalar kDefaultRabbitSpeedMps = static_cast<gp_scalar>(14.0f);

// Maximum path length in meters (geometry-only paths have no timing).
constexpr gp_scalar kPathgenMaxPathLengthM = static_cast<gp_scalar>(2000.0f);

// AeroStandard path types (6 standard courses).
enum AeroStandardPathType {
  StraightAndLevel = 0,
  SpiralClimb,
  HorizontalFigureEight,
  FortyFiveDegreeAngledLoop,
  HighPerchSplitS,
  SeededRandomB,
  AERO_END_MARKER  // Total: 6 paths
};

// Canonical Catmull-Rom cubic spline interpolation (matches desktop pathgen).
inline gp_vec3 cubicInterpolate(const gp_vec3& p0, const gp_vec3& p1,
                                const gp_vec3& p2, const gp_vec3& p3,
                                gp_scalar t) {
  const gp_scalar half = static_cast<gp_scalar>(0.5f);
  const gp_scalar two = static_cast<gp_scalar>(2.0f);
  const gp_scalar three = static_cast<gp_scalar>(3.0f);
  const gp_scalar four = static_cast<gp_scalar>(4.0f);
  const gp_scalar five = static_cast<gp_scalar>(5.0f);
  const gp_scalar t2 = t * t;
  const gp_scalar t3 = t2 * t;
  gp_scalar x = half * ((two * p1[0]) + (-p0[0] + p2[0]) * t +
                        (two * p0[0] - five * p1[0] + four * p2[0] - p3[0]) * t2 +
                        (-p0[0] + three * p1[0] - three * p2[0] + p3[0]) * t3);
  gp_scalar y = half * ((two * p1[1]) + (-p0[1] + p2[1]) * t +
                        (two * p0[1] - five * p1[1] + four * p2[1] - p3[1]) * t2 +
                        (-p0[1] + three * p1[1] - three * p2[1] + p3[1]) * t3);
  gp_scalar z = half * ((two * p1[2]) + (-p0[2] + p2[2]) * t +
                        (two * p0[2] - five * p1[2] + four * p2[2] - p3[2]) * t2 +
                        (-p0[2] + three * p1[2] - three * p2[2] + p3[2]) * t3);
  return gp_vec3(x, y, z);
}

// Generate random point in cylinder using mt19937 PRNG (desktop & Xiao identical).
inline gp_vec3 localRandomPointInCylinder(std::mt19937& rng, gp_scalar radius,
                                          gp_scalar height,
                                          gp_scalar base = static_cast<gp_scalar>(0.0f)) {
  std::uniform_real_distribution<gp_scalar> dist(static_cast<gp_scalar>(0.0f),
                                                 static_cast<gp_scalar>(1.0f));
  gp_scalar r = radius * std::cbrt(dist(rng));
  gp_scalar theta = dist(rng) * static_cast<gp_scalar>(M_PI * 2.0);
  gp_scalar z = base - dist(rng) * height;
  gp_scalar x = r * std::cos(theta);
  gp_scalar y = r * std::sin(theta);
  return gp_vec3(x, y, z);
}

namespace autoc {
namespace eval {
namespace pathgen {

template <typename Sink>
inline void addStraightSegment(Sink& sink, const gp_vec3& start,
                               const gp_vec3& direction, gp_scalar distance,
                               gp_scalar& totalDistance) {
  const gp_scalar step = static_cast<gp_scalar>(0.4f);
  gp_vec3 dir = direction.normalized();
  gp_scalar startD = (sink.size() == 0) ? static_cast<gp_scalar>(0.0f) : step;

  for (gp_scalar d = startD; d <= distance; d += step) {
    gp_vec3 point = start + dir * d;
    if (sink.size() > 0) {
      gp_scalar segmentDist = (point - sink.back().start).norm();
      totalDistance += segmentDist;
    }
    if (!sink.push(Path(point, gp_vec3::UnitX(), totalDistance,
                        static_cast<gp_scalar>(0.0f)))) {
      return;
    }
  }
}

template <typename Sink>
inline void addHorizontalTurn(Sink& sink, const gp_vec3& start, gp_scalar radius,
                              gp_scalar angleRadians, bool clockwise,
                              gp_scalar& totalDistance) {
  const gp_scalar step = static_cast<gp_scalar>(0.02f);

  gp_vec3 heading(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f),
                  static_cast<gp_scalar>(0.0f));
  if (sink.size() >= 2) {
    heading = (sink.back().start - sink[sink.size() - 2].start).normalized();
  }

  gp_vec3 headingXY(heading[0], heading[1], static_cast<gp_scalar>(0.0f));
  headingXY = headingXY.normalized();
  gp_vec3 rightPerpendicular(-headingXY[1], headingXY[0], static_cast<gp_scalar>(0.0f));
  gp_scalar sign = clockwise ? static_cast<gp_scalar>(1.0f) : static_cast<gp_scalar>(-1.0f);
  gp_vec3 center = start + rightPerpendicular * sign * radius;
  gp_scalar startAngle = std::atan2(start[1] - center[1], start[0] - center[0]);

  for (gp_scalar angle = step; angle <= angleRadians; angle += step) {
    gp_scalar totalAngle = startAngle + sign * angle;
    gp_vec3 point(center[0] + radius * std::cos(totalAngle),
                  center[1] + radius * std::sin(totalAngle), start[2]);
    if (sink.size() > 0) {
      gp_scalar segmentDist = (point - sink.back().start).norm();
      totalDistance += segmentDist;
    }
    if (!sink.push(Path(point, gp_vec3::UnitX(), totalDistance,
                        static_cast<gp_scalar>(0.0f)))) {
      return;
    }
  }
}

template <typename Sink>
inline void addSpiralTurn(Sink& sink, const gp_vec3& start, gp_scalar radius,
                          gp_scalar angleRadians, bool clockwise,
                          gp_scalar totalClimb, gp_scalar& totalDistance) {
  const gp_scalar step = static_cast<gp_scalar>(0.02f);

  gp_vec3 heading(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f),
                  static_cast<gp_scalar>(0.0f));
  if (sink.size() >= 2) {
    heading = (sink.back().start - sink[sink.size() - 2].start).normalized();
  }

  gp_vec3 headingXY(heading[0], heading[1], static_cast<gp_scalar>(0.0f));
  headingXY = headingXY.normalized();
  gp_vec3 rightPerpendicular(-headingXY[1], headingXY[0], static_cast<gp_scalar>(0.0f));
  gp_scalar sign = clockwise ? static_cast<gp_scalar>(1.0f) : static_cast<gp_scalar>(-1.0f);
  gp_vec3 center = start + rightPerpendicular * sign * radius;
  gp_scalar startAngle = std::atan2(start[1] - center[1], start[0] - center[0]);

  for (gp_scalar angle = step; angle <= angleRadians; angle += step) {
    gp_scalar totalAngle = startAngle + sign * angle;
    gp_scalar zOffset = (angle / angleRadians) * totalClimb;
    gp_vec3 point(center[0] + radius * std::cos(totalAngle),
                  center[1] + radius * std::sin(totalAngle),
                  start[2] + zOffset);
    if (sink.size() > 0) {
      gp_scalar segmentDist = (point - sink.back().start).norm();
      totalDistance += segmentDist;
    }
    if (!sink.push(Path(point, gp_vec3::UnitX(), totalDistance,
                        static_cast<gp_scalar>(0.0f)))) {
      return;
    }
  }
}

template <typename Sink>
inline void addHorizontalLoop(Sink& sink, const gp_vec3& loopOrigin,
                              gp_scalar loopRadius, bool clockwise,
                              gp_scalar& totalDistance) {
  const gp_scalar step = static_cast<gp_scalar>(0.02f);
  gp_scalar sign = clockwise ? static_cast<gp_scalar>(-1.0f) : static_cast<gp_scalar>(1.0f);

  for (gp_scalar turn = static_cast<gp_scalar>(0.0f);
       turn < static_cast<gp_scalar>(M_PI * 2.0); turn += step) {
    gp_vec3 circleCenter =
        loopOrigin + gp_vec3(static_cast<gp_scalar>(0.0f), sign * loopRadius,
                             static_cast<gp_scalar>(0.0f));
    gp_vec3 point =
        circleCenter + gp_vec3(-loopRadius * std::sin(turn),
                               -sign * loopRadius * std::cos(turn),
                               static_cast<gp_scalar>(0.0f));
    if (sink.size() > 0) {
      gp_scalar distance = (point - sink.back().start).norm();
      totalDistance += distance;
    }
    if (!sink.push(Path(point, gp_vec3::UnitX(), totalDistance,
                        static_cast<gp_scalar>(0.0f)))) {
      return;
    }
  }
}

template <typename Sink>
inline void addPitchDownLoop(Sink& sink, const gp_vec3& start,
                             const gp_vec3& heading, gp_scalar loopRadius,
                             gp_scalar& totalDistance) {
  const gp_scalar step = static_cast<gp_scalar>(0.02f);
  gp_vec3 headingNorm = heading.normalized();
  gp_vec3 center = start + gp_vec3(static_cast<gp_scalar>(0.0f),
                                   static_cast<gp_scalar>(0.0f), loopRadius);

  for (gp_scalar angle = step; angle <= static_cast<gp_scalar>(M_PI); angle += step) {
    gp_scalar horizontalOffset = loopRadius * std::sin(angle);
    gp_scalar verticalOffset = -loopRadius * std::cos(angle);
    gp_vec3 point = center + headingNorm * horizontalOffset +
                    gp_vec3(static_cast<gp_scalar>(0.0f),
                            static_cast<gp_scalar>(0.0f), verticalOffset);
    if (sink.size() > 0) {
      gp_scalar segmentDist = (point - sink.back().start).norm();
      totalDistance += segmentDist;
    }
    if (!sink.push(Path(point, gp_vec3::UnitX(), totalDistance,
                        static_cast<gp_scalar>(0.0f)))) {
      return;
    }
  }
}

template <typename Sink>
inline void appendSeededRandom(Sink& sink, unsigned int seed,
                               gp_scalar radius, gp_scalar height,
                               const gp_vec3& entryPoint,
                               gp_scalar maxOdometerM = kPathgenMaxPathLengthM) {
  std::mt19937 rng(seed);
  gp_vec3 controlPoints[NUM_SEGMENTS_PER_PATH];
  for (int i = 0; i < NUM_SEGMENTS_PER_PATH; ++i) {
    controlPoints[i] = localRandomPointInCylinder(
        rng, radius, height, static_cast<gp_scalar>(0.0f));
  }

  gp_scalar odometer = static_cast<gp_scalar>(0.0f);
  gp_scalar turnmeter = static_cast<gp_scalar>(0.0f);
  gp_vec3 lastPoint = gp_vec3::Zero();
  gp_vec3 lastDirection = gp_vec3::UnitX();
  bool first = true;

  for (int i = 1; i < NUM_SEGMENTS_PER_PATH - 3; ++i) {
    for (gp_scalar t = static_cast<gp_scalar>(0.0f);
         t <= static_cast<gp_scalar>(1.0f); t += static_cast<gp_scalar>(0.02f)) {
      gp_vec3 interpolatedPoint = cubicInterpolate(
          controlPoints[i - 1], controlPoints[i],
          controlPoints[i + 1], controlPoints[i + 2], t);
      if (!first) {
        gp_scalar newDistance = (interpolatedPoint - lastPoint).norm();
        gp_vec3 newDirection = (interpolatedPoint - lastPoint).normalized();
        gp_scalar dVector = lastDirection.dot(newDirection);
        gp_scalar cosA = dVector / (lastDirection.norm() * newDirection.norm());
        if (cosA < static_cast<gp_scalar>(-1.0f)) cosA = static_cast<gp_scalar>(-1.0f);
        if (cosA > static_cast<gp_scalar>(1.0f)) cosA = static_cast<gp_scalar>(1.0f);
        gp_scalar dAngle = std::acos(cosA);
        if (!sink.push(Path(interpolatedPoint, gp_vec3::UnitX(), odometer, turnmeter))) {
          return;
        }
        odometer += newDistance;
        turnmeter += dAngle;
        lastDirection = newDirection;
        if (odometer > maxOdometerM) {
          return;
        }
      } else {
        first = false;
        lastDirection = (interpolatedPoint - entryPoint).normalized();
      }
      lastPoint = interpolatedPoint;
    }
  }
}

// Single canonical AeroStandard 6-course generator (FR-007, FR-010).
// Preserves exact canonical (0, 0, 0) origin and all 6 existing course shapes.
template <typename Sink>
inline void generateAeroStandardPath(Sink& sink, int pathIndex,
                                     gp_scalar radius, gp_scalar height,
                                     unsigned int seedA, unsigned int seedB,
                                     bool slot3IsRandomA,
                                     gp_scalar maxOdometerM = kPathgenMaxPathLengthM) {
  gp_scalar totalDistance = static_cast<gp_scalar>(0.0f);
  AeroStandardPathType pathType = static_cast<AeroStandardPathType>(
      pathIndex % static_cast<int>(AeroStandardPathType::AERO_END_MARKER));
  gp_vec3 entryPoint(static_cast<gp_scalar>(0.0f),
                     static_cast<gp_scalar>(0.0f),
                     static_cast<gp_scalar>(0.0f));

  switch (pathType) {
    case AeroStandardPathType::StraightAndLevel: {
      addStraightSegment(sink, entryPoint,
                         gp_vec3(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(20.0f), totalDistance);
      if (sink.size() == 0) break;
      gp_vec3 turn1Start = sink.back().start;
      addHorizontalTurn(sink, turn1Start, static_cast<gp_scalar>(20.0f),
                        static_cast<gp_scalar>(M_PI), true, totalDistance);
      gp_vec3 northStart = sink.back().start;
      addStraightSegment(sink, northStart,
                         gp_vec3(static_cast<gp_scalar>(1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(40.0f), totalDistance);
      gp_vec3 turn2Start = sink.back().start;
      addHorizontalTurn(sink, turn2Start, static_cast<gp_scalar>(20.0f),
                        static_cast<gp_scalar>(M_PI), true, totalDistance);
      gp_vec3 returnStart = sink.back().start;
      addStraightSegment(sink, returnStart,
                         gp_vec3(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(20.0f), totalDistance);
      break;
    }

    case AeroStandardPathType::SpiralClimb: {
      addStraightSegment(sink, entryPoint,
                         gp_vec3(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(20.0f), totalDistance);
      if (sink.size() == 0) break;
      gp_vec3 spiralStart = sink.back().start;
      gp_scalar climbAmount = static_cast<gp_scalar>(-35.0f);
      addSpiralTurn(sink, spiralStart, static_cast<gp_scalar>(20.0f),
                    static_cast<gp_scalar>(540.0 * M_PI / 180.0), true,
                    climbAmount, totalDistance);
      gp_vec3 northStart = sink.back().start;
      addStraightSegment(sink, northStart,
                         gp_vec3(static_cast<gp_scalar>(1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(40.0f), totalDistance);
      break;
    }

    case AeroStandardPathType::HorizontalFigureEight: {
      const gp_scalar loopRadius = static_cast<gp_scalar>(20.0f);
      const gp_scalar leadDistance = static_cast<gp_scalar>(13.0f);
      addStraightSegment(sink, entryPoint,
                         gp_vec3(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         leadDistance, totalDistance);
      if (sink.size() == 0) break;
      gp_vec3 loopOrigin = sink.back().start;
      addHorizontalLoop(sink, loopOrigin, loopRadius, false, totalDistance);
      addHorizontalLoop(sink, loopOrigin, loopRadius, true, totalDistance);
      break;
    }

    case AeroStandardPathType::FortyFiveDegreeAngledLoop: {
      if (slot3IsRandomA) {
        appendSeededRandom(sink, seedA, radius, height, entryPoint, maxOdometerM);
        break;
      }
      const gp_scalar cos45 = std::sqrt(static_cast<gp_scalar>(2.0f)) / static_cast<gp_scalar>(2.0f);
      const gp_scalar sin45 = cos45;
      const gp_scalar loopRadius = static_cast<gp_scalar>(15.0f);
      const gp_scalar centerAlt = -loopRadius * cos45;
      const gp_scalar yOffset = loopRadius * sin45;

      for (gp_scalar turn = static_cast<gp_scalar>(0.0f);
           turn < static_cast<gp_scalar>(M_PI * 2.0);
           turn += static_cast<gp_scalar>(0.05f)) {
        gp_scalar angle = turn - static_cast<gp_scalar>(M_PI / 2.0);
        gp_scalar x_plane = -loopRadius * std::cos(angle);
        gp_scalar z_plane = loopRadius * std::sin(angle);
        gp_vec3 interpolatedPoint(x_plane, z_plane * sin45 + yOffset,
                                  centerAlt - z_plane * cos45);
        if (sink.size() > 0) {
          gp_scalar distance = (interpolatedPoint - sink.back().start).norm();
          totalDistance += distance;
        }
        if (!sink.push(Path(interpolatedPoint, gp_vec3::UnitX(), totalDistance,
                            static_cast<gp_scalar>(0.0f)))) {
          break;
        }
      }
      break;
    }

    case AeroStandardPathType::HighPerchSplitS: {
      addStraightSegment(sink, entryPoint,
                         gp_vec3(static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f)),
                         static_cast<gp_scalar>(20.0f), totalDistance);
      if (sink.size() == 0) break;
      gp_vec3 seg2Start = sink.back().start;
      gp_scalar climbAmount = static_cast<gp_scalar>(-15.0f);
      addSpiralTurn(sink, seg2Start, static_cast<gp_scalar>(20.0f),
                    static_cast<gp_scalar>(M_PI), true, climbAmount, totalDistance);
      gp_vec3 seg3Start = sink.back().start;
      gp_vec3 headingNorth(static_cast<gp_scalar>(1.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f));
      gp_scalar horizontalDist = static_cast<gp_scalar>(40.0f);
      gp_scalar verticalClimb = static_cast<gp_scalar>(-15.0f);
      gp_vec3 climbVector = headingNorth * horizontalDist +
                            gp_vec3(static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f), verticalClimb);
      gp_scalar climbDistance = climbVector.norm();
      addStraightSegment(sink, seg3Start, climbVector.normalized(), climbDistance, totalDistance);
      gp_vec3 seg4Start = sink.back().start;
      addHorizontalTurn(sink, seg4Start, static_cast<gp_scalar>(5.0f),
                        static_cast<gp_scalar>(150.0 * M_PI / 180.0), true, totalDistance);
      gp_scalar headingAngle = static_cast<gp_scalar>(150.0 * M_PI / 180.0);
      gp_vec3 headingSW(std::cos(headingAngle), std::sin(headingAngle), static_cast<gp_scalar>(0.0f));
      gp_vec3 seg5Start = sink.back().start;
      addStraightSegment(sink, seg5Start, headingSW, static_cast<gp_scalar>(30.0f), totalDistance);
      gp_vec3 seg6Start = sink.back().start;
      if (std::abs(headingSW[0]) > static_cast<gp_scalar>(0.001f)) {
        gp_scalar distToX20 = (static_cast<gp_scalar>(-20.0f) - seg6Start[0]) / headingSW[0];
        if (distToX20 > static_cast<gp_scalar>(0.0f)) {
          addStraightSegment(sink, seg6Start, headingSW, distToX20, totalDistance);
        }
      }
      gp_vec3 seg7Start = sink.back().start;
      addPitchDownLoop(sink, seg7Start, headingSW, static_cast<gp_scalar>(15.0f), totalDistance);
      gp_vec3 seg8Start = sink.back().start;
      gp_vec3 headingNE = -headingSW;
      if (std::abs(headingNE[0]) > static_cast<gp_scalar>(0.001f)) {
        gp_scalar distToX40 = (static_cast<gp_scalar>(40.0f) - seg8Start[0]) / headingNE[0];
        addStraightSegment(sink, seg8Start, headingNE.normalized(), std::abs(distToX40), totalDistance);
      }
      break;
    }

    case AeroStandardPathType::SeededRandomB: {
      appendSeededRandom(sink, seedB, radius, height, entryPoint, maxOdometerM);
      break;
    }

    default:
      break;
  }
}

}  // namespace pathgen
}  // namespace eval
}  // namespace autoc

#endif  // AUTOC_EVAL_PATHGEN_CORE_H
