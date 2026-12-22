#include <regex>
#include <getopt.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstdlib>
#include <cmath>
#include <iomanip>
#include <algorithm>

#include "renderer.h"
#include "autoc/util/config.h"
#include "autoc/util/s3_run_selector.h"  // s3GetDmpBlob (FR-P09 zstd-aware fetch)
#include "autoc/autoc.h"
#include "autoc/eval/aircraft_state.h"
#include "autoc/eval/beacon_config.h"      // 046 — kBeaconMountY single source (0.386 m)
#include "autoc/eval/camera_config.h"      // 046 — kCameraMountOffsetY/Z single source
#include "autoc/eval/fitness_computer.h"   // 037 P-O12 — honest score replay (same math as dmp_dump)
#include <vtkSphereSource.h>
#include <vtkCylinderSource.h>
#include <vtkRegularPolygonSource.h>
#include <vtkTriangle.h>
#include <vtkLookupTable.h>
#include <vtkFloatArray.h>
#include <vtkPointData.h>

#include <vtkTextActor.h>
#include <vtkTextProperty.h>
#include <vtkCamera.h>
#include <vtkVectorText.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkPolygon.h>

#include "autoc/nn/serialization.h"
#include "autoc/nn/nn_inputs.h"
#include "flight_log_format.h"  // 039 T032: -x binary flight-log support
#include <cstring>

#include <aws/core/Aws.h>
#include <aws/s3/S3Client.h>
#include <aws/s3/model/GetObjectRequest.h>
#include <aws/s3/model/ListObjectsV2Request.h>
#include <aws/core/auth/AWSCredentialsProvider.h>
#include <aws/core/client/ClientConfiguration.h>

using scalar = gp_scalar;
using vec3 = gp_vec3;
using quat = gp_quat;
using mat3 = Eigen::Matrix<gp_scalar, 3, 3>;

EvalResults evalResults;

// ===========================================================================
// 041 T024 — DERIVED per-series views of `evalResults.tickList`.
//
// The renderer is display-only and its VTK helpers want contiguous arrays it
// can hand straight to a poly-data builder, so the grouped record is unpacked
// ONCE at load rather than at every frame.
//
// These look like the parallel lists US1 just retired, and the difference is
// the one that matters: they have a SINGLE PRODUCER (rebuildDerivedViews below,
// which walks one tickList), so they cannot be built out of step with each
// other. The old lists were populated independently by the recorder, which is
// exactly how they acquired different start points.
//
// ⚠️ `statesByScenario` deliberately keeps the historical shape
// `initialState` + one entry per tick, so `states.size() == 1 + ticks.size()`
// and every existing index expression in this file — including the documented
// `cams[j] <-> states[j + 1]` relationship — keeps its meaning. Changing that
// here would silently reindex the playback scrubber, the camera HUD and the
// tape geometry all at once, for no display benefit.
std::vector<std::vector<AircraftState>> statesByScenario;
std::vector<std::vector<CopiedTargetSample>> targetsByScenario;  // per tick; tracker only
std::vector<std::vector<CameraViewSample>> camsByScenario;       // per tick; tracker only

// True when ANY tick actually carried tracker members. ⚠️ Do NOT infer this
// from `!camsByScenario.empty()`: the unpack pushes one (possibly empty) inner
// vector per scenario, so the OUTER vector is non-empty even in pathgen. That
// is the precise mis-classification the 033 producer-side mode gate existed to
// prevent — a pathgen dmp read as tracker mode, with the rabbit path silently
// not drawn. The gate is gone from the producer because grouping made it
// unnecessary there; the question has to be asked of the DATA here instead.
bool derivedHasTrackerData = false;

void rebuildDerivedViews() {
  statesByScenario.clear();
  targetsByScenario.clear();
  camsByScenario.clear();
  derivedHasTrackerData = false;
  statesByScenario.reserve(evalResults.tickList.size());
  targetsByScenario.reserve(evalResults.tickList.size());
  camsByScenario.reserve(evalResults.tickList.size());
  for (const auto& sc : evalResults.tickList) {
    std::vector<AircraftState> states;
    states.reserve(sc.ticks.size() + 1);
    states.push_back(sc.initialState);        // slot 0, as before
    std::vector<CopiedTargetSample> targets;
    std::vector<CameraViewSample> cams;
    for (const auto& tk : sc.ticks) {
      states.push_back(tk.state);
      if (tk.targetSample.has_value()) { targets.push_back(*tk.targetSample); derivedHasTrackerData = true; }
      if (tk.cameraView.has_value())   { cams.push_back(*tk.cameraView);       derivedHasTrackerData = true; }
    }
    statesByScenario.push_back(std::move(states));
    targetsByScenario.push_back(std::move(targets));
    camsByScenario.push_back(std::move(cams));
  }
}
std::string computedKeyName = "";
Renderer renderer;

// 046 — Target beacon mount positions sourced from autoc::eval::kBeaconMountY
// (measured ±0.386 m, 0.772 m span; replaces stale pre-040 ±0.45 m literal).
static const gp_vec3 kBeaconLeftMountBody  = gp_vec3(0.0f, -autoc::eval::kBeaconMountY, 0.0f);
static const gp_vec3 kBeaconRightMountBody = gp_vec3(0.0f, +autoc::eval::kBeaconMountY, 0.0f);

// Flight-trace render globals (populated from xiao log; legacy "blackbox*"
// naming retained because it's load-bearing throughout the rendering path.
// The INAV blackbox CSV playback mode was removed 2026-04-20 — T203.)
vtkSmartPointer<vtkAppendPolyData> blackboxTape;
std::vector<vec3> blackboxPoints;
std::vector<vec3> blackboxNormals;
std::vector<AircraftState> blackboxAircraftStates;
std::vector<AircraftState> fullBlackboxAircraftStates;  // full flight for span extraction
vec3 blackboxOrigin(0.0f, 0.0f, 0.0f);
scalar blackboxTimeOffset = 0.0f;

// Xiao-related global variables
std::string xiaoLogFile = "";
bool inXiaoOnlyMode = false;  // True when -x is used without simulation data

// Timestamped vec structure for craft-to-target vectors
struct TimestampedVec {
  vec3 vector;
  unsigned long timestampUs;  // Timestamp in microseconds

  TimestampedVec() : vector(0.0f, 0.0f, 0.0f), timestampUs(0) {}
  TimestampedVec(vec3 vec, unsigned long ts) : vector(vec), timestampUs(ts) {}
};

// SpanData structure for organizing xiao data by test span
struct SpanData {
  vec3 origin;
  std::vector<TimestampedVec> vecs;
  std::vector<vec3> rabbitPoints;       // Projected rabbit (from NN body-frame inverse projection, or M2 virtual target)
  std::vector<unsigned long> rabbitTimesMs;  // Rabbit timestamps in ms, relative to span start
  std::vector<vec3> directRabbitPoints;  // Direct rabbit / virtual target position (virtual NED + SIM_INITIAL_ALTITUDE)
  std::vector<quat> targetQuats;         // 047 v9: virtual target body->world quaternion (M2)
  std::vector<CameraViewSample> cameraViews;  // 047 v9: synthesized per-tick camera view (M2, 1:1 with rabbitTimesMs)
  std::vector<quat> chaseQuats;          // 047 v9: chase body->world quaternion per tick (M2, 1:1 with cameraViews)
  std::vector<bool> virtualHullContacts; // 047 v9: status_flags bit 25 per tick (M2)
  size_t startStateIdx;
  size_t endStateIdx;
  int pathIndex;  // Path index from Nav State (0-5), -1 if not set
  int32_t sourceScenarioIndex;  // 047 v9: M2 virtual target scenario ID (-1 in M1)
  bool isM2;

  SpanData() : origin(0.0f, 0.0f, 0.0f), startStateIdx(0), endStateIdx(0),
               pathIndex(-1), sourceScenarioIndex(-1), isM2(false) {}
};

std::vector<TimestampedVec> craftToTargetVectors;  // Vec field with timestamps (all spans combined)
std::vector<vec3> xiaoVirtualPositions;  // Virtual (pos) coordinates for individual test spans
std::vector<std::string> xiaoLines;  // Store xiao log lines for span analysis
std::vector<SpanData> xiaoSpanData;  // Rabbit and vec data organized by span
std::vector<size_t> navStateLineToStateIndex;  // Map Nav State line number to actual state index
// 039 T032: true when -x was given a binary flight log (flight_log_format.h)
// instead of the legacy text log; span extraction uses explicit records.
bool xiaoBinaryLog = false;
bool xiaoIsM2Log = false;  // 047: true when binary -x log carries M2 70-input layout

// Forward declarations
bool parseXiaoData(const std::string& xiaoLogPath);
bool parseXiaoDataBinary(const std::string& xiaoLogPath);
bool loadXiaoData();
void extractXiaoTestSpans();
void updateBlackboxForCurrentTest();
void printUsage(const char* progName);

std::shared_ptr<Aws::S3::S3Client> getS3Client() {
  return ConfigManager::getS3Client();
}

// Function to lay out the squares
// given i, and NUM_PATHS_PER_GEN, compute the offsets for this particular square
vec3 Renderer::renderingOffset(int i) {
  // Handle xiao-only mode or empty pathList - return origin offset
  if (evalResults.pathList.empty()) {
    return vec3(0.0f, 0.0f, 0.0f);
  }

  // Calculate the dimension of the larger square
  int sideLength = static_cast<int>(std::ceil(std::sqrt(static_cast<scalar>(evalResults.pathList.size()))));

  // Safety check to prevent division by zero
  if (sideLength == 0) {
    return vec3(0.0f, 0.0f, 0.0f);
  }

  int row = i / sideLength;
  int col = i % sideLength;

  // for now put them in a line
  scalar xOffset = static_cast<scalar>(col) * static_cast<scalar>(FIELD_SIZE + FIELD_GAP);
  scalar yOffset = static_cast<scalar>(row) * static_cast<scalar>(FIELD_SIZE + FIELD_GAP);

  return vec3(xOffset, yOffset, 0.0f);
}


vtkSmartPointer<vtkPolyData> Renderer::createPointSet(vec3 offset, const std::vector<vec3> points) {
  return createPointSet(offset, points, static_cast<scalar>(1.0f));
}

vtkSmartPointer<vtkPolyData> Renderer::createPointSet(vec3 offset, const std::vector<vec3> points, scalar timeProgress) {
  vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
  
  // Calculate how many points to include based on time progress
  size_t numPointsToShow = static_cast<size_t>(points.size() * timeProgress);
  if (numPointsToShow == 0 && timeProgress > static_cast<scalar>(0.0f)) numPointsToShow = 1; // Show at least one point if progress > 0
  if (numPointsToShow > points.size()) numPointsToShow = points.size();
  
  // Return empty polydata if no points to show
  if (numPointsToShow == 0 || points.empty()) {
    vtkSmartPointer<vtkPoints> emptyPoints = vtkSmartPointer<vtkPoints>::New();
    polyData->SetPoints(emptyPoints);
    return polyData;
  }
  
  vtkSmartPointer<vtkPoints> vtp = vtkSmartPointer<vtkPoints>::New();
  for (size_t i = 0; i < numPointsToShow; ++i) {
    vec3 rPoint = points[i] + offset;
    vtp->InsertNextPoint(rPoint[0], rPoint[1], rPoint[2]);
  }

  vtkSmartPointer<vtkPolyLine> lines = vtkSmartPointer<vtkPolyLine>::New();
  lines->GetPointIds()->SetNumberOfIds(numPointsToShow);
  for (size_t i = 0; i < numPointsToShow; ++i) {
    lines->GetPointIds()->SetId(i, i);
  }

  vtkSmartPointer<vtkCellArray> cells = vtkSmartPointer<vtkCellArray>::New();
  cells->InsertNextCell(lines);

  polyData->SetPoints(vtp);
  polyData->SetLines(cells);

  return polyData;
}

vtkSmartPointer<vtkPolyData> Renderer::createSegmentSet(vec3 offset, const std::vector<AircraftState> state, const std::vector<vec3> end) {
  return createSegmentSet(offset, state, end, static_cast<scalar>(1.0f));
}

vtkSmartPointer<vtkPolyData> Renderer::createSegmentSet(vec3 offset, const std::vector<AircraftState> state, const std::vector<vec3> end, scalar timeProgress) {
  vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
  
  // Calculate how many segments to show based on time progress
  size_t numStatesToShow = static_cast<size_t>(state.size() * timeProgress);
  if (numStatesToShow == 0 && timeProgress > static_cast<scalar>(0.0f)) numStatesToShow = 1;
  if (numStatesToShow > state.size()) numStatesToShow = state.size();
  
  // Return empty polydata if no states to show
  if (numStatesToShow == 0 || state.empty()) {
    vtkSmartPointer<vtkPoints> emptyPoints = vtkSmartPointer<vtkPoints>::New();
    polyData->SetPoints(emptyPoints);
    return polyData;
  }
  
  vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
  for (size_t i = 0; i < numStatesToShow; i++) {
    auto& s = state.at(i);
    vec3 rStart = vec3{ s.getPosition()[0], s.getPosition()[1], s.getPosition()[2] } + offset;
    // Use stored interpolated rabbit position (exact target NN was tracking)
    gp_vec3 rabbit = s.getRabbitPosition();
    vec3 rEnd = vec3{ rabbit[0], rabbit[1], rabbit[2] } + offset;
    points->InsertNextPoint(rStart[0], rStart[1], rStart[2]);
    points->InsertNextPoint(rEnd[0], rEnd[1], rEnd[2]);
  }

  vtkSmartPointer<vtkCellArray> lines = vtkSmartPointer<vtkCellArray>::New();
  for (int i = 0; i < points->GetNumberOfPoints(); i += 2) {
    vtkSmartPointer<vtkLine> line = vtkSmartPointer<vtkLine>::New();
    line->GetPointIds()->SetId(0, i);
    line->GetPointIds()->SetId(1, i + 1);
    lines->InsertNextCell(line);
  }

  polyData->SetPoints(points);
  polyData->SetLines(lines);

  return polyData;
}

// 030 M9b — Tracker-mode chase→target segments. Mirrors createSegmentSet
// but reads target craft position from CopiedTargetSample (M2 dmp v=2)
// instead of chase.getRabbitPosition() (which in pathgen is the
// path-following rabbit, in tracker is whatever TrackerStepper recorded
// — currently the trail rabbit, useful for fitness debugging but not
// the operator-asked "craft to target" visualization).
vtkSmartPointer<vtkPolyData> Renderer::createSegmentSetToTarget(vec3 offset,
    const std::vector<AircraftState>& state,
    const std::vector<CopiedTargetSample>& targets) {
  vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();

  // 047 fix: statesByScenario[i] prepends initialState at index 0, so
  // targets[j] corresponds to state[j + 1] (matching cams[j] <-> states[j + 1]).
  const size_t stateOffset = (state.size() > targets.size()) ? 1 : 0;
  const size_t availStates = (state.size() > stateOffset) ? (state.size() - stateOffset) : 0;
  size_t n = std::min(availStates, targets.size());
  if (n == 0) {
    vtkSmartPointer<vtkPoints> emptyPoints = vtkSmartPointer<vtkPoints>::New();
    polyData->SetPoints(emptyPoints);
    return polyData;
  }

  vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
  for (size_t i = 0; i < n; ++i) {
    const auto& s = state.at(i + stateOffset);
    vec3 chasePos = vec3{ s.getPosition()[0], s.getPosition()[1], s.getPosition()[2] } + offset;
    const gp_vec3& tgt = targets.at(i).position;
    vec3 targetPos = vec3{ tgt[0], tgt[1], tgt[2] } + offset;
    points->InsertNextPoint(chasePos[0], chasePos[1], chasePos[2]);
    points->InsertNextPoint(targetPos[0], targetPos[1], targetPos[2]);
  }

  vtkSmartPointer<vtkCellArray> lines = vtkSmartPointer<vtkCellArray>::New();
  for (int i = 0; i < points->GetNumberOfPoints(); i += 2) {
    vtkSmartPointer<vtkLine> line = vtkSmartPointer<vtkLine>::New();
    line->GetPointIds()->SetId(0, i);
    line->GetPointIds()->SetId(1, i + 1);
    lines->InsertNextCell(line);
  }

  polyData->SetPoints(points);
  polyData->SetLines(lines);
  return polyData;
}

/*
 ** actual data is rendered as a tape with a top and bottom
 */
vtkSmartPointer<vtkPolyData> Renderer::createTapeSet(vec3 offset, const std::vector<vec3> points,
  const std::vector<vec3> normals) {
  return createTapeSet(offset, points, normals, static_cast<scalar>(1.0f));
}

vtkSmartPointer<vtkPolyData> Renderer::createTapeSet(vec3 offset, const std::vector<vec3> points,
  const std::vector<vec3> normals, scalar timeProgress) {
  vtkSmartPointer<vtkPoints> vtp = vtkSmartPointer<vtkPoints>::New();
  vtkSmartPointer<vtkCellArray> lines = vtkSmartPointer<vtkCellArray>::New();
  vtkSmartPointer<vtkFloatArray> orientations = vtkSmartPointer<vtkFloatArray>::New();
  orientations->SetNumberOfComponents(3);
  orientations->SetName("Orientations");

  // Calculate how many points to show based on time progress
  size_t numPointsToShow = static_cast<size_t>(points.size() * timeProgress);
  if (numPointsToShow == 0 && timeProgress > static_cast<scalar>(0.0f)) numPointsToShow = 1;
  if (numPointsToShow > points.size()) numPointsToShow = points.size();
  
  // Need at least 2 points for ribbon filter to work properly
  if (numPointsToShow < 2 && points.size() >= 2) {
    if (timeProgress > 0.5) numPointsToShow = 2;
    else if (numPointsToShow < 1) numPointsToShow = 0;
  }

  if (numPointsToShow == 0) {
    // Return empty polydata
    vtkSmartPointer<vtkPolyData> emptyPolyData = vtkSmartPointer<vtkPolyData>::New();
    return emptyPolyData;
  }

  // Filter out coincident points (VTK RibbonFilter fails on them)
  std::vector<size_t> validIndices;
  validIndices.reserve(numPointsToShow);
  constexpr double MIN_DISTANCE_SQ = 1e-8;  // ~0.1mm threshold

  for (size_t i = 0; i < numPointsToShow; ++i) {
    if (validIndices.empty()) {
      validIndices.push_back(i);
    } else {
      size_t lastIdx = validIndices.back();
      vec3 delta = points[i] - points[lastIdx];
      double distSq = delta[0]*delta[0] + delta[1]*delta[1] + delta[2]*delta[2];
      if (distSq > MIN_DISTANCE_SQ) {
        validIndices.push_back(i);
      }
    }
  }

  size_t numValidPoints = validIndices.size();

  // Need at least 2 non-coincident points for ribbon
  if (numValidPoints < 2) {
    vtkSmartPointer<vtkPolyData> emptyPolyData = vtkSmartPointer<vtkPolyData>::New();
    return emptyPolyData;
  }

  vtkSmartPointer<vtkPolyLine> polyLine = vtkSmartPointer<vtkPolyLine>::New();
  polyLine->GetPointIds()->SetNumberOfIds(numValidPoints);

  for (size_t i = 0; i < numValidPoints; ++i) {
    size_t srcIdx = validIndices[i];
    vec3 point = points[srcIdx] + offset;
    vtp->InsertNextPoint(point[0], point[1], point[2]);
    polyLine->GetPointIds()->SetId(i, i);

    // Use the path's orientation as the normal for the ribbon
    orientations->InsertNextTuple(normals[srcIdx].data());
  }

  lines->InsertNextCell(polyLine);

  vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(vtp);
  polyData->SetLines(lines);
  polyData->GetPointData()->SetNormals(orientations);

  // Create ribbon from filtered points
  vtkSmartPointer<vtkRibbonFilter> ribbonFilter = vtkSmartPointer<vtkRibbonFilter>::New();
  ribbonFilter->SetInputData(polyData);
  ribbonFilter->SetWidth(0.5);
  ribbonFilter->Update();
  return ribbonFilter->GetOutput();
}

/*
 * Fetch + deserialize one generation's dmp (no VTK calls, safe before initialize()).
 */
bool Renderer::loadGenerationData(int newGen, std::string& loadedKeyName) {
  // 035 FR-P09 — dmps are zstd-compressed (gen<N>.dmp.zst); s3GetDmpBlob
  // inflates by key suffix. Prefer the compressed key, fall back to the
  // legacy uncompressed .dmp for pre-035 runs.
  const std::string& s3Bucket = ConfigManager::getConfig().s3Bucket;
  const std::string keyBase = computedKeyName + "gen" + std::to_string(newGen);
  std::string keyName = keyBase + ".dmp.zst";
  std::string retrievedData;
  try {
    auto s3 = getS3Client();
    if (!s3) {
      std::cerr << "Error retrieving object " << keyName
                << ": no S3 client available" << std::endl;
      return false;
    }
    retrievedData = autoc::s3GetDmpBlob(*s3, s3Bucket, keyName);
  } catch (const autoc::DmpCacheMissError& zstMiss) {
    keyName = keyBase + ".dmp";  // check if legacy uncompressed is cached locally
    try {
      auto s3 = getS3Client();
      if (!s3) {
        std::cerr << "Error retrieving object " << keyBase
                  << ".dmp[.zst]: " << zstMiss.what() << std::endl;
        return false;
      }
      retrievedData = autoc::s3GetDmpBlob(*s3, s3Bucket, keyName);
    } catch (const std::exception&) {
      std::cerr << "Error retrieving object " << keyBase
                << ".dmp[.zst]: " << zstMiss.what() << std::endl;
      return false;
    }
  } catch (const std::exception&) {
    keyName = keyBase + ".dmp";  // legacy uncompressed
    try {
      auto s3 = getS3Client();
      if (!s3) {
        std::cerr << "Error retrieving object " << keyBase
                  << ".dmp[.zst]: no S3 client available" << std::endl;
        return false;
      }
      retrievedData = autoc::s3GetDmpBlob(*s3, s3Bucket, keyName);
    } catch (const std::exception& e) {
      std::cerr << "Error retrieving object " << keyBase
                << ".dmp[.zst] from S3: " << e.what() << std::endl;
      return false;
    }
  }
  std::cerr << "Fetched " << keyName << std::endl;
  {
    // Deserialize into a local object first so a failed interactive load never
    // leaves global evalResults partially overwritten.
    try {
      EvalResults loaded;
      std::istringstream iss(retrievedData, std::ios::binary);
      cereal::BinaryInputArchive ia(iss);
      ia(loaded);

      // Virtual→display offset: paths, rabbit positions, AND aircraft positions
      // all arrive in virtual coordinates (Z≈0). Shift all to display sim altitude
      // (SIM_INITIAL_ALTITUDE) for visualization.
      for (auto& singlePath : loaded.pathList) {
        for (auto& segment : singlePath) {
          segment.start[2] += SIM_INITIAL_ALTITUDE;
        }
      }
      // 041 T024 — shift the SOURCE records; the derived views are rebuilt
      // from them below, so the offset is applied exactly once.
      for (auto& sc : loaded.tickList) {
        std::vector<AircraftState*> toShift;
        toShift.push_back(&sc.initialState);
        for (auto& tk : sc.ticks) toShift.push_back(&tk.state);
        for (auto* sp : toShift) {
          AircraftState& state = *sp;
          gp_vec3 pos = state.getPosition();
          pos[2] += SIM_INITIAL_ALTITUDE;
          state.setPosition(pos);

          gp_vec3 rp = state.getRabbitPosition();
          rp[2] += SIM_INITIAL_ALTITUDE;
          state.setRabbitPosition(rp);
        }
      }

      evalResults = std::move(loaded);

      // 041 T024 — unpack the grouped record into the display views, AFTER the
      // altitude shift so the shift is applied exactly once, and BEFORE the
      // target/camera shifts below which operate on those views.
      rebuildDerivedViews();

      // 030 M9a — Tracker-mode dmp version dispatch (T052, FR-015a).
      const bool tracker_data_present = derivedHasTrackerData;
      this->isTrackerMode_ = tracker_data_present;

      if (tracker_data_present) {
        // Apply virtual→display Z offset to target trajectory positions
        // (parallel to aircraftStateList above). targetTrajectoryList[i][k]
        // is a copy of the source-craft pose at scenario i tick k; M9b's
        // target-craft VTK actor reads these positions and needs them in
        // the same display-altitude frame as the chase-craft actor.
        // trail_rabbit_position is also virtual-frame; shift to match.
        for (auto& targetList : targetsByScenario) {
          for (auto& target : targetList) {
            target.position[2] += SIM_INITIAL_ALTITUDE;
            target.trail_rabbit_position[2] += SIM_INITIAL_ALTITUDE;
          }
        }
        // Camera world pose in cameraViewList[][].camera_pose_world_pos
        // is the chase-craft camera mount position — also virtual-frame.
        for (auto& cvList : camsByScenario) {
          for (auto& cv : cvList) {
            cv.camera_pose_world_pos[2] += SIM_INITIAL_ALTITUDE;
          }
        }
        std::cerr << "[RENDERER] tracker-mode dmp loaded: "
                  << camsByScenario.size() << " scenarios, "
                  << "first scenario " << camsByScenario[0].size()
                  << " ticks (per-tick cameraView + targetSample populated)."
                  << std::endl;
      } else {
        std::cerr << "[RENDERER] pathgen-mode dmp loaded: "
                  << statesByScenario.size() << " scenarios "
                  << "(no per-tick cameraView — pathgen render path)."
                  << std::endl;
      }
    }
    catch (const std::exception& e) {
      std::cerr << "Error during deserialization: " << e.what() << std::endl;
      return false;
    }
  }
  loadedKeyName = keyName;
  return true;
}

void Renderer::populateGenerationScene(int newGen, const std::string& keyName) {
  // 030 M9b color routing 2026-05-08: in tracker mode, actor2
  // (chase tape from aircraftStateList) is the NEW M2 chase being
  // trained — give it the new magenta/lime color. targetActor
  // (source recording = M1 chase replayed) keeps the historical
  // orange/cyan. In pathgen mode, restore actor2's orange/cyan
  // since aircraftStateList there IS the M1 chase. Mode-flip is
  // safe at load time — Render() picks up the property change.
  if (actor2 && actor2->GetProperty()) {
    if (this->isTrackerMode_) {
      actor2->GetProperty()->SetColor(1.0, 0.0, 1.0);  // Magenta front
      if (actor2->GetBackfaceProperty()) {
        actor2->GetBackfaceProperty()->SetColor(0.0, 1.0, 0.5);  // Lime back
      }
    } else {
      actor2->GetProperty()->SetColor(1.0, 0.7, 0.0);  // Orange front (M1 default)
      if (actor2->GetBackfaceProperty()) {
        actor2->GetBackfaceProperty()->SetColor(0.0, 1.0, 1.0);  // Cyan back (M1 default)
      }
    }
  }

  // Clear the existing data
  this->paths->RemoveAllInputs();
  // 030 M9b — Empty fallback for `paths`. In tracker mode the per-scenario
  // populate skips paths (red rabbit path hidden), so without this empty
  // input the vtkAppendPolyData would have 0 connections and fail with
  // "Input port 0 ... has 0 connections but is not optional".
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->paths->AddInputData(e); }
  this->directRabbitData->RemoveAllInputs();
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->directRabbitData->AddInputData(e); }
  this->actuals->RemoveAllInputs();
  this->targetActuals->RemoveAllInputs();  // 030 M9b
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetActuals->AddInputData(e); }
  this->targetBeaconsLeft->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsLeft->AddInputData(e); }
  this->targetBeaconsRight->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsRight->AddInputData(e); }
  this->chaseCameraFov->RemoveAllInputs();  // 030 M9b.3
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->chaseCameraFov->AddInputData(e); }
  this->segmentGaps->RemoveAllInputs();
  this->planeData->RemoveAllInputs();
  // ⚠️ arenaCylinders / arenaRings are deliberately NOT cleared here.
  // updateArenaCylinder() owns their whole lifecycle — it clears AND refills, in
  // one place. Clearing them here left them with ZERO connections for the rest
  // of the rebuild (the geometry moved out of the per-arena loop when the
  // cylinder became focus-only), and vtkAppendPolyData errors on an input port
  // with no connections rather than treating it as empty:
  //   "Input port 0 of algorithm vtkAppendPolyData has 0 connections but is
  //    not optional."
  // Two owners for one filter is the bug; there is now one.
  this->blackboxTapes->RemoveAllInputs();
  this->blackboxHighlightTapes->RemoveAllInputs();
  this->xiaoVecArrows->RemoveAllInputs();

  // Always ensure these have at least empty data to prevent VTK pipeline errors
  vtkNew<vtkPolyData> emptyHighlightData;
  vtkNew<vtkPoints> emptyHighlightPoints;
  emptyHighlightData->SetPoints(emptyHighlightPoints);
  this->blackboxHighlightTapes->AddInputData(emptyHighlightData);

  vtkNew<vtkPolyData> emptyVecData;
  vtkNew<vtkPoints> emptyVecPoints;
  emptyVecData->SetPoints(emptyVecPoints);
  this->xiaoVecArrows->AddInputData(emptyVecData);


  vtkRenderer* activeRenderer = renderWindow->GetRenderers()->GetFirstRenderer();
  for (auto& label : arenaLabelActors) {
    if (activeRenderer) {
      activeRenderer->RemoveActor(label);
    }
  }
  arenaLabelActors.clear();

  std::cout << "Arena summary (" << evalResults.pathList.size() << " entries)" << std::endl;
  bool hasPerPathMetadata = evalResults.scenarioList.size() == evalResults.pathList.size();
  for (int i = 0; i < evalResults.pathList.size(); ++i) {
    ScenarioMetadata meta = evalResults.scenario;
    if (hasPerPathMetadata) {
      meta = evalResults.scenarioList[i];
    } else {
      meta.pathVariantIndex = i;
      // 033 cleanup: windSeed back-fill removed (field gone). The per-
      // scenario scenarioSeed roundtrips via scenarioList[i] when
      // hasPerPathMetadata; pre-perPathMetadata dmps would have all
      // scenarios sharing evalResults.scenario.scenarioSeed which is
      // already correct via the parent meta assignment above.
    }

    vec3 finalPos = vec3::Zero();
    if (i < statesByScenario.size() && !statesByScenario[i].empty()) {
      finalPos = statesByScenario[i].back().getPosition();
    } else if (i < evalResults.pathList.size() && !evalResults.pathList[i].empty()) {
      finalPos = evalResults.pathList[i].back().start;
    }

    std::cout << "  Arena " << i
              << " pathIdx=" << meta.pathVariantIndex
              << " windIdx=" << meta.windVariantIndex
              << " scenarioSeed=0x" << std::hex << std::setw(16)
              << std::setfill('0') << meta.scenarioSeed
              << std::dec << std::setfill(' ')
              << " finalXYZ=" << finalPos.transpose() << std::endl;
  }

  int maxArenas = evalResults.pathList.size();
  for (int i = 0; i < maxArenas; i++) {
    vec3 offset = renderingOffset(i);

    std::vector<vec3> p = pathToVector(evalResults.pathList[i]);
    std::vector<vec3> a = stateToVector(statesByScenario[i]);

    // 030 M9b — Tracker mode hides the red rabbit path entirely. The
    // pathList lives in the v=2 dmp for renderer-pipeline backwards
    // compat (M8 schema contract), but in tracker mode the chase
    // doesn't follow that path semantically — the magenta target tape
    // IS the source-of-truth reference. Operator routing 2026-05-08:
    // hide rather than show as decoration to keep larger random-path
    // scenarios visually clean.
    if (!p.empty() && !this->isTrackerMode_) {
      this->paths->AddInputData(createPointSet(offset, p));
    }
    if (!a.empty()) {
      this->actuals->AddInputData(createTapeSet(offset, a, stateToOrientation(statesByScenario[i])));
    }
    // 030 M9b — Target-craft tape + chase→target error bars, populated
    // from targetTrajectoryList when isTrackerMode_. Empty for pathgen-
    // mode dmps. Same per-scenario `offset` so target tape lands in the
    // same arena cell as chase tape.
    const bool tracker_scenario_has_target =
        this->isTrackerMode_
        && i < static_cast<int>(targetsByScenario.size())
        && !targetsByScenario[i].empty();
    if (tracker_scenario_has_target) {
      const auto& targetSamples = targetsByScenario[i];
      std::vector<vec3> targetPositions = targetSamplesToVector(targetSamples);
      std::vector<vec3> targetOrientations = targetSamplesToOrientation(targetSamples);
      this->targetActuals->AddInputData(
          createTapeSet(offset, targetPositions, targetOrientations));
      // 030 M9b.2 — Beacon trail glyphs (red port + green starboard).
      std::vector<vec3> beaconLeftWorld = targetSamplesToBeaconPositions(targetSamples, kBeaconLeftMountBody);
      std::vector<vec3> beaconRightWorld = targetSamplesToBeaconPositions(targetSamples, kBeaconRightMountBody);
      this->targetBeaconsLeft->AddInputData(createPointSet(offset, beaconLeftWorld));
      this->targetBeaconsRight->AddInputData(createPointSet(offset, beaconRightWorld));
      // (No trail-rabbit marker: the target tape + wingtip-beacon glyphs already
      // mark the target location + the far end of the chase→target error bars.
      // The chase glyph turning red ≈10 ft behind — driven by the now-correct
      // tracker ×mult in replayScore — is the trailing-position cue.)
      // 030 M9b.3 / 047 — Exact equidistant+vignette FOV cap at latest visible tick.
      // For static load this is the final tick of the scenario; animation
      // updates per-frame (see updatePlaybackAnimation).
      if (i < static_cast<int>(camsByScenario.size())
          && !camsByScenario[i].empty()) {
        const size_t camIdx = camsByScenario[i].size() - 1;
        const auto& latestCam = camsByScenario[i][camIdx];
        gp_quat chaseQVal;
        const gp_quat* chaseQ = nullptr;
        const size_t stateIdx = camIdx + 1;
        if (stateIdx < statesByScenario[i].size()) {
          chaseQVal = statesByScenario[i][stateIdx].getOrientation();
          chaseQ = &chaseQVal;
        }
        this->chaseCameraFov->AddInputData(
            createFovPyramidLines(offset, latestCam, static_cast<gp_scalar>(10.0f), chaseQ));
      }
      // Tracker mode: blue error bars chase→target (NOT chase→rabbit)
      // per operator request 2026-05-08 — visualizes the actual
      // tracking error rather than the trail-rabbit fitness construct.
      if (!a.empty()) {
        this->segmentGaps->AddInputData(
            createSegmentSetToTarget(offset, statesByScenario[i], targetSamples));
      }
    } else if (!a.empty() && !p.empty()) {
      // Pathgen mode (or tracker-without-target-fallback): legacy
      // chase→rabbit path-error visualization.
      this->segmentGaps->AddInputData(createSegmentSet(offset, statesByScenario[i], p));
    }

    // Create a plane source at z = 0
    vtkNew<vtkPlaneSource> planeSource;

    scalar width = static_cast<scalar>(FIELD_SIZE);
    scalar height = static_cast<scalar>(FIELD_SIZE);
    int resolution = static_cast<int>(FIELD_SIZE / 10.0f);
    planeSource->SetOrigin(offset[0] - width / 2.0f, offset[1] - height / 2.0f, 0.0);
    planeSource->SetPoint1(offset[0] + width / 2.0f, offset[1] - height / 2.0f, 0.0);
    planeSource->SetPoint2(offset[0] - width / 2.0f, offset[1] + height / 2.0f, 0.0);
    planeSource->SetXResolution(resolution);
    planeSource->SetYResolution(resolution);
    planeSource->Update();

    // Create cell data.
    vtkNew<vtkUnsignedCharArray> cellData;
    cellData->SetNumberOfComponents(4);
    cellData->SetNumberOfTuples(planeSource->GetOutput()->GetNumberOfCells());

    // 043 — tint the arena floor by how the scenario ENDED, so a wall of
    // arenas reads at a glance. Two colours only, because there are only two
    // things to tell apart:
    //   YELLOW = CrashReason::Eval — arena egress (OOB: too low / high / far).
    //            The soft bound; the aircraft flew out of the training box.
    //   RED    = every other crash terminator (HullStrike, Sim, Boot) — the
    //            aircraft hit something or the run failed outright.
    // Normal ends (RabbitComplete, TimeLimit, None) keep the plain
    // white/black checker, so an untinted arena means "flew it clean".
    //
    // ⚠️ Captured HERE, outside the cell loop, because that loop shadows `i`
    // with its own cell index — the scenario index is only correct up here.
    unsigned char lightRGB[4] = { 255, 255, 255, 100 };
    unsigned char darkRGB[4]  = {   0,   0,   0, 100 };
    if (i < static_cast<int>(evalResults.crashReasonList.size())) {
      const CrashReason endedAs = evalResults.crashReasonList[i];
      if (isCrash(endedAs)) {
        const bool oob = (endedAs == CrashReason::Eval);
        // Light squares carry the hue; dark squares get a muted version of it
        // so the checker pattern still reads instead of going flat.
        lightRGB[0] = 255; lightRGB[1] = oob ? 215 :  40; lightRGB[2] = oob ? 0 : 40;
        darkRGB[0]  =  95; darkRGB[1]  = oob ?  75 :   0; darkRGB[2]  = 0;
      }
    }

    // checkerboard
    for (int c = 0; c < planeSource->GetOutput()->GetNumberOfCells(); c++) {
      cellData->InsertTypedTuple(c, (c % 2 ^ (c / 10) % 2) ? lightRGB : darkRGB);
    }
    planeSource->GetOutput()->GetCellData()->SetScalars(cellData);
    planeSource->Update();
    planeData->AddInputConnection(planeSource->GetOutputPort());

    ScenarioMetadata meta = evalResults.scenario;
    if (evalResults.scenarioList.size() == evalResults.pathList.size()) {
      meta = evalResults.scenarioList[i];
    } else {
      meta.pathVariantIndex = i;
    }

    std::ostringstream labelStream;
    labelStream << "Arena " << i;
    if (meta.pathVariantIndex >= 0) {
      labelStream << "  Path " << meta.pathVariantIndex;
    }
    labelStream << "  Wind " << meta.windVariantIndex;
    // 033: scenarioSeed replaces windSeed in label (top 8 hex digits for
    // visual brevity; full value in console "Arena summary" output above).
    labelStream << "\nSeed 0x" << std::hex << std::setw(8)
                << std::setfill('0')
                << static_cast<uint32_t>(meta.scenarioSeed >> 32)
                << std::dec << std::setfill(' ');

    scalar labelScale = static_cast<scalar>(6.0f * 0.5f);
    scalar textOffsetX = static_cast<scalar>(45.0f);
    scalar textOffsetY = static_cast<scalar>(-45.0f);
    scalar anchorX = offset[0] + textOffsetX;
    scalar anchorY = offset[1] + textOffsetY;
    scalar anchorZ = offset[2] + static_cast<scalar>(0.1f);

    vtkNew<vtkVectorText> textSource;
    textSource->SetText(labelStream.str().c_str());
    textSource->Update();
    const auto* bounds = textSource->GetOutput()->GetBounds();

    vtkNew<vtkTransform> textTransform;
    textTransform->PostMultiply();
    textTransform->Translate(-bounds[0], -bounds[3], -bounds[4]);
    textTransform->Scale(labelScale, -labelScale, labelScale);
    textTransform->RotateZ(90.0);
    textTransform->Translate(anchorX, anchorY, anchorZ);

    vtkNew<vtkTransformPolyDataFilter> transformFilter;
    transformFilter->SetTransform(textTransform);
    transformFilter->SetInputConnection(textSource->GetOutputPort());

    vtkNew<vtkPolyDataMapper> textMapper;
    textMapper->SetInputConnection(transformFilter->GetOutputPort());

    vtkSmartPointer<vtkActor> labelActor = vtkSmartPointer<vtkActor>::New();
    labelActor->SetMapper(textMapper);
    labelActor->GetProperty()->SetColor(0.9, 0.9, 0.9);
    labelActor->GetProperty()->SetOpacity(0.5);
    labelActor->GetProperty()->SetLighting(false);

    if (activeRenderer) {
      activeRenderer->AddActor(labelActor);
    }
    arenaLabelActors.push_back(labelActor);

    // Add blackbox data to first arena only
    if (i == 0 && !blackboxAircraftStates.empty()) {
      // Center blackbox data in the arena by adding the arena offset
      // The blackbox data is already origin-centered, so we add the arena offset to position it properly
      vec3 blackboxOffset = offset;
      
      // Use the same rendering pipeline as the blue/yellow tape
      std::vector<vec3> a = stateToVector(blackboxAircraftStates);
      
      // Only create tape if we have enough points
      if (a.size() >= 2) {
        if (inXiaoMode && !testSpans.empty() && !showingFullFlight) {
          // Create regular tape for current test span only
          this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, a, stateToOrientation(blackboxAircraftStates)));
          // Reset opacity to full brightness for single span display
          blackboxActor->GetProperty()->SetOpacity(1.0);
          blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
        } else if (inXiaoMode && showingFullFlight && !testSpans.empty()) {
          // Show full flight with highlighted test spans
          createHighlightedFlightTapes(blackboxOffset);
        } else {
          // Regular blackbox rendering (no test spans or not in decode mode)
          this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, a, stateToOrientation(blackboxAircraftStates)));
          // Reset opacity to full brightness for regular display
          blackboxActor->GetProperty()->SetOpacity(1.0);
          blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
        }
      }

      // Render vec arrows (craft-to-target vectors) for decode mode only (not xiao-only mode)
      // In -x mode, blue error bars are sufficient; purple arrows are for -d mode overlay
      if (inXiaoMode && !inXiaoOnlyMode && !craftToTargetVectors.empty() && !blackboxAircraftStates.empty()) {
        size_t arrowCount = 0;
        size_t skippedCount = 0;

        for (const auto& timestampedVec : craftToTargetVectors) {
          vec3 vecDir = timestampedVec.vector;
          if (vecDir.norm() > 0.01f) {
            // Find closest aircraft state by timestamp to get position
            scalar vecTime = static_cast<scalar>(timestampedVec.timestampUs);
            scalar closestTimeDiff = std::numeric_limits<scalar>::max();
            vec3 craftPos = blackboxAircraftStates[0].getPosition();

            for (const auto& state : blackboxAircraftStates) {
              scalar stateTime = static_cast<scalar>(state.getSimTimeMsec());
              scalar timeDiff = std::abs(stateTime - vecTime);
              if (timeDiff < closestTimeDiff) {
                closestTimeDiff = timeDiff;
                craftPos = state.getPosition();
              }
            }

            craftPos = craftPos + blackboxOffset;
            scalar vecLength = vecDir.norm();

            vtkNew<vtkArrowSource> arrowSource;
            arrowSource->SetTipResolution(8);
            arrowSource->SetShaftResolution(8);
            arrowSource->SetShaftRadius(0.1);    // Match blue line thickness (0.1 radius)
            arrowSource->SetTipRadius(0.2);      // Proportional tip thickness
            arrowSource->SetTipLength(0.12);     // Stubbier tip
            arrowSource->Update();

            vtkNew<vtkTransform> transform;
            transform->Translate(craftPos[0], craftPos[1], craftPos[2]);

            vec3 vecNorm = vecDir / vecLength;
            vec3 defaultDir(1.0, 0.0, 0.0);
            vec3 rotAxis = defaultDir.cross(vecNorm);
            scalar rotAxisLen = rotAxis.norm();
            if (rotAxisLen > 0.001f) {
              rotAxis = rotAxis / rotAxisLen;
              scalar dotProd = std::max(-1.0f, std::min(1.0f, defaultDir.dot(vecNorm)));
              scalar angle = std::acos(dotProd) * 180.0f / M_PI;
              transform->RotateWXYZ(angle, rotAxis[0], rotAxis[1], rotAxis[2]);
            }
            // Scale only in X direction (length) to keep shaft/tip thickness absolute
            transform->Scale(vecLength, 1.0, 1.0);

            vtkNew<vtkTransformPolyDataFilter> transformFilter;
            transformFilter->SetInputConnection(arrowSource->GetOutputPort());
            transformFilter->SetTransform(transform);
            transformFilter->Update();

            this->xiaoVecArrows->AddInputData(transformFilter->GetOutput());
            arrowCount++;
          } else {
            skippedCount++;
          }
        }
      }
    }
  }

  this->planeData->Update();
  // Rebuild to whatever focus/playback state now holds — this both refills the
  // filters and Update()s them, so the rebuild cannot end with a stale or empty
  // arena.
  updateArenaCylinder();
  this->paths->Update();
  this->actuals->Update();
  this->targetActuals->Update();  // 030 M9b
  this->targetBeaconsLeft->Update();   // 030 M9b.2
  this->targetBeaconsRight->Update();  // 030 M9b.2
  this->chaseCameraFov->Update();      // 030 M9b.3
  this->segmentGaps->Update();

  // Only update blackbox tapes if there's blackbox data
  if (!blackboxAircraftStates.empty()) {
    this->blackboxTapes->Update();
    this->blackboxHighlightTapes->Update();
  }

  // Update xiao-specific actors
  if (inXiaoMode) {
    if (this->xiaoVecArrows->GetNumberOfInputConnections(0) > 0) {
      this->xiaoVecArrows->Update();
    }
  }

  // Update the window title
  std::string title = keyName + " - " + std::to_string(10000 - newGen);
  renderWindow->SetWindowName(title.c_str());

  // Extract fitness from GP data and update text displays
  gp_fitness fitness = extractFitnessFromGP(evalResults.gp);
  updateTextDisplay(newGen, fitness);

  // Render the updated scene
  focusMode = false;
  // 041 P2-3 — loading a generation drops focus, so the arena cylinder goes
  // with it. Ordered BEFORE the render so the frame that appears is already
  // correct rather than showing a stale cylinder for one frame.
  updateArenaCylinder();
  renderWindow->Render();
}

/*
 * re-render the generation number asked for
 */
bool Renderer::updateGenerationDisplay(int newGen) {
  std::string loadedKeyName;
  if (!loadGenerationData(newGen, loadedKeyName)) {
    return false;
  }
  populateGenerationScene(newGen, loadedKeyName);
  return true;
}

/*
 * Explicitly tear down VTK / OpenGL resources inside main() so global static
 * destruction (~Renderer during __cxa_finalize) never touches a live
 * vtkRenderWindow / OpenGL / X11 context after driver teardown begins.
 */
void Renderer::shutdown() {
  if (isPlaybackActive && renderWindowInteractor && animationTimerId != 0) {
    renderWindowInteractor->DestroyTimer(animationTimerId);
    animationTimerId = 0;
    isPlaybackActive = false;
  }
  if (orientationWidget) {
    orientationWidget->SetEnabled(0);
    orientationWidget->SetInteractor(nullptr);
    orientationWidget = nullptr;
  }
  if (renderWindowInteractor) {
    renderWindowInteractor->RemoveAllObservers();
  }
  if (renderWindow) {
    renderWindow->RemoveAllObservers();
    renderWindow->Finalize();
  }

  arenaLabelActors.clear();
  velocityActor = nullptr;
  attitudeOutlineActor = nullptr;
  attitudeGroundActor = nullptr;
  attitudeSkyActor = nullptr;
  controlSourceActor = nullptr;
  throttleFillActor = nullptr;
  controlStickActor = nullptr;
  controlOutlineActor = nullptr;
  stopwatchTimeActor = nullptr;
  stopwatchActor = nullptr;
  chaseStreakLut = nullptr;
  chasePlanePolyData = nullptr;
  chasePlaneActor = nullptr;
  multValueActor = nullptr;
  scoreValueActor = nullptr;
  testValueActor = nullptr;
  testTextActor = nullptr;
  fitnessValueActor = nullptr;
  fitnessTextActor = nullptr;
  generationValueActor = nullptr;
  generationTextActor = nullptr;
  cameraPOVStatusActor = nullptr;
  cameraPOVBeaconRightDot = nullptr;
  cameraPOVBeaconLeftDot = nullptr;
  cameraPOVPanelOutline = nullptr;
  chaseCameraFovActor = nullptr;
  targetBeaconRightActor = nullptr;
  targetBeaconLeftActor = nullptr;
  targetActor = nullptr;
  xiaoVecActor = nullptr;
  blackboxHighlightActor = nullptr;
  blackboxActor = nullptr;
  actor3 = nullptr;
  actor2 = nullptr;
  directRabbitActor = nullptr;
  actor1 = nullptr;
  chaseCameraFov = nullptr;
  targetBeaconsRight = nullptr;
  targetBeaconsLeft = nullptr;
  targetActuals = nullptr;
  directRabbitData = nullptr;
  xiaoVecArrows = nullptr;
  blackboxHighlightTapes = nullptr;
  blackboxTapes = nullptr;
  arenaRingActor = nullptr;
  arenaActor = nullptr;
  arenaRings = nullptr;
  arenaCylinders = nullptr;
  planeData = nullptr;
  segmentGaps = nullptr;
  actuals = nullptr;
  paths = nullptr;
  renderWindowInteractor = nullptr;
  renderWindow = nullptr;
  blackboxTape = nullptr;
}

// Custom command classes
class NextModelCommand : public vtkCommand {
public:
  static NextModelCommand* New() {
    return new NextModelCommand();
  }
  vtkTypeMacro(NextModelCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Load next results..." << std::endl;
      renderer_->hideStopwatch();
      if (renderer_->updateGenerationDisplay(renderer_->genNumber - 1)) {
        renderer_->genNumber--;
      }
    }
  }

protected:
  NextModelCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class PreviousModelCommand : public vtkCommand {
public:
  static PreviousModelCommand* New() {
    return new PreviousModelCommand();
  }
  vtkTypeMacro(PreviousModelCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Load previous results..." << std::endl;
      renderer_->hideStopwatch();
      if (renderer_->updateGenerationDisplay(renderer_->genNumber + 1)) {
        renderer_->genNumber++;
      }
    }
  }

protected:
  PreviousModelCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class ExitCommand : public vtkCommand
{
public:
  static ExitCommand* New() { return new ExitCommand; }
  virtual void Execute(vtkObject*, unsigned long, void*)
  {
    std::cout << "Exit requested. Stopping interactor." << std::endl;
    // Stop any active playback animation before exiting to prevent crashes
    if (this->RendererPtr && this->RendererPtr->isPlaybackActive) {
      this->RendererPtr->togglePlaybackAnimation(); // This will stop the animation
    }
    if (this->Interactor)
      this->Interactor->TerminateApp();
  }
  vtkRenderWindowInteractor* Interactor;
  ::Renderer* RendererPtr;
};

class WindowResizeCommand : public vtkCommand {
public:
  static WindowResizeCommand* New() {
    return new WindowResizeCommand();
  }
  vtkTypeMacro(WindowResizeCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      // Update text display with current values when window is resized
      renderer_->updateTextDisplay(renderer_->currentGeneration, renderer_->currentFitness);
      // Update stopwatch position when window is resized
      renderer_->updateStopwatchPosition();
    }
  }

protected:
  WindowResizeCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class NewestModelCommand : public vtkCommand {
public:
  static NewestModelCommand* New() {
    return new NewestModelCommand();
  }
  vtkTypeMacro(NewestModelCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Jump to newest generation..." << std::endl;
      // Find the newest generation by getting the lowest generation number (highest actual generation)
      renderer_->jumpToNewestGeneration();
    }
  }

protected:
  NewestModelCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class OldestModelCommand : public vtkCommand {
public:
  static OldestModelCommand* New() {
    return new OldestModelCommand();
  }
  vtkTypeMacro(OldestModelCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Jump to oldest generation..." << std::endl;
      // Jump to generation 1 (stored as gen9999.dmp)
      renderer_->jumpToOldestGeneration();
    }
  }

protected:
  OldestModelCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class NextTestCommand : public vtkCommand {
public:
  static NextTestCommand* New() {
    return new NextTestCommand();
  }
  vtkTypeMacro(NextTestCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Next test..." << std::endl;
      renderer_->nextTest();
    }
  }

protected:
  NextTestCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class PreviousTestCommand : public vtkCommand {
public:
  static PreviousTestCommand* New() {
    return new PreviousTestCommand();
  }
  vtkTypeMacro(PreviousTestCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Previous test..." << std::endl;
      renderer_->previousTest();
    }
  }

protected:
  PreviousTestCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class AllFlightCommand : public vtkCommand {
public:
  static AllFlightCommand* New() {
    return new AllFlightCommand();
  }
  vtkTypeMacro(AllFlightCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Show all flight..." << std::endl;
      renderer_->showAllFlight();
    }
  }

protected:
  AllFlightCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};

class PlaybackCommand : public vtkCommand {
public:
  static PlaybackCommand* New() {
    return new PlaybackCommand();
  }
  vtkTypeMacro(PlaybackCommand, vtkCommand);

  void SetRenderer(Renderer* renderer) { renderer_ = renderer; }

  void Execute(vtkObject* caller, unsigned long eventId, void* callData) override {
    if (renderer_) {
      std::cout << "Toggle playback animation..." << std::endl;
      renderer_->togglePlaybackAnimation();
    }
  }

protected:
  PlaybackCommand() : renderer_(nullptr) {}

private:
  Renderer* renderer_;
};


void Renderer::initialize() {
  // Create a renderer and render window interactor
  vtkNew<vtkRenderer> renderer;
  renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
  renderWindow->AddRenderer(renderer);
  renderWindow->SetSize(1080, 900);

  renderWindowInteractor = vtkSmartPointer<vtkRenderWindowInteractor>::New();

  // Set the interactor style to extended trackball camera
  vtkNew<CustomInteractorStyle> interactorStyle;
  interactorStyle->SetRenderer(this);
  renderWindowInteractor->SetInteractorStyle(interactorStyle);
  renderWindowInteractor->SetRenderWindow(renderWindow);

  // Create command objects for the callbacks
  vtkNew<NextModelCommand> nextModelCommand;
  nextModelCommand->SetRenderer(this);
  vtkNew<PreviousModelCommand> previousModelCommand;
  previousModelCommand->SetRenderer(this);
  vtkNew<NewestModelCommand> newestModelCommand;
  newestModelCommand->SetRenderer(this);
  vtkNew<OldestModelCommand> oldestModelCommand;
  oldestModelCommand->SetRenderer(this);
  vtkNew<NextTestCommand> nextTestCommand;
  nextTestCommand->SetRenderer(this);
  vtkNew<PreviousTestCommand> previousTestCommand;
  previousTestCommand->SetRenderer(this);
  vtkNew<AllFlightCommand> allFlightCommand;
  allFlightCommand->SetRenderer(this);
  vtkNew<PlaybackCommand> playbackCommand;
  playbackCommand->SetRenderer(this);

  // Add observers for the custom events
  interactorStyle->AddObserver(NextModelEvent, nextModelCommand);
  interactorStyle->AddObserver(PreviousModelEvent, previousModelCommand);
  interactorStyle->AddObserver(NewestModelEvent, newestModelCommand);
  interactorStyle->AddObserver(OldestModelEvent, oldestModelCommand);
  interactorStyle->AddObserver(NextTestEvent, nextTestCommand);
  interactorStyle->AddObserver(PreviousTestEvent, previousTestCommand);
  interactorStyle->AddObserver(AllFlightEvent, allFlightCommand);
  interactorStyle->AddObserver(PlaybackEvent, playbackCommand);

  // Add window resize observer
  vtkNew<WindowResizeCommand> resizeCommand;
  resizeCommand->SetRenderer(this);
  renderWindow->AddObserver(vtkCommand::WindowResizeEvent, resizeCommand);

  // Configure the camera
  vtkNew<vtkCamera> camera;
  // 041 P2-3 — anchored to SIM_INITIAL_ALTITUDE instead of hardcoded metres.
  // Same relative framing as before (focal point 10 m above the virtual origin,
  // camera 8 m below that looking up, 50 m back), but it now follows the world
  // frame. The literals -2/-10 were written when the origin rendered at 25 m
  // AGL; 041 moved it to 55 m and the opening view aimed 30 m under the action.
  // ⚠️ The TODO below is still open in the HORIZONTAL sense — this centres on
  // the frame's altitude, not on the arena tile grid. That is what 'f' is for.
  camera->SetPosition(-50, 0, SIM_INITIAL_ALTITUDE - 2);   // behind the action
  camera->SetFocalPoint(0, 0, SIM_INITIAL_ALTITUDE - 10);  // TODO center this on arenas (x/y)
  camera->SetViewUp(0, 0, -1);           // Set the view up vector
  camera->SetViewAngle(60);             // Set the field of view (FOV) in degrees

  // Apply the camera settings to the renderer
  renderer->SetActiveCamera(camera);
  renderer->ResetCameraClippingRange(); // Adjust clipping range based on the scene

  // Create the orientation marker widget
  vtkNew<vtkAxesActor> axes;
  orientationWidget = vtkSmartPointer<vtkOrientationMarkerWidget>::New();
  orientationWidget->SetOutlineColor(0.9300, 0.5700, 0.1300);
  orientationWidget->SetOrientationMarker(axes);
  orientationWidget->SetInteractor(renderWindowInteractor);
  orientationWidget->SetViewport(0.0, 0.0, 0.2, 0.2);
  orientationWidget->SetEnabled(1);
  orientationWidget->InteractiveOn();

  vtkNew<vtkNamedColors> colors;

  actor1 = vtkSmartPointer<vtkActor>::New();
  actor1->GetProperty()->SetColor(colors->GetColor3d("Red").GetData());
  actor1->GetProperty()->SetPointSize(4);

  actor2 = vtkSmartPointer<vtkActor>::New();
  actor2->GetProperty()->SetColor(colors->GetColor3d("Yellow").GetData());
  actor2->GetProperty()->SetPointSize(4);

  actor3 = vtkSmartPointer<vtkActor>::New();
  actor3->GetProperty()->SetColor(colors->GetColor3d("Blue").GetData());
  actor3->GetProperty()->SetPointSize(2);

  renderer->SetBackground(colors->GetColor3d("Black").GetData());

  // Create empty append poly data filters
  paths = vtkSmartPointer<vtkAppendPolyData>::New();
  actuals = vtkSmartPointer<vtkAppendPolyData>::New();
  segmentGaps = vtkSmartPointer<vtkAppendPolyData>::New();
  planeData = vtkSmartPointer<vtkAppendPolyData>::New();
  arenaCylinders = vtkSmartPointer<vtkAppendPolyData>::New();
  arenaRings = vtkSmartPointer<vtkAppendPolyData>::New();
  blackboxTapes = vtkSmartPointer<vtkAppendPolyData>::New();
  blackboxHighlightTapes = vtkSmartPointer<vtkAppendPolyData>::New();
  xiaoVecArrows = vtkSmartPointer<vtkAppendPolyData>::New();
  directRabbitData = vtkSmartPointer<vtkAppendPolyData>::New();
  targetActuals = vtkSmartPointer<vtkAppendPolyData>::New();  // 030 M9b
  targetBeaconsLeft = vtkSmartPointer<vtkAppendPolyData>::New();   // 030 M9b.2
  targetBeaconsRight = vtkSmartPointer<vtkAppendPolyData>::New();  // 030 M9b.2
  chaseCameraFov = vtkSmartPointer<vtkAppendPolyData>::New();      // 030 M9b.3

  // Temporary until first update
  vtkNew<vtkPolyData> emptyPolyData;
  vtkNew<vtkPoints> emptyPoints;
  emptyPolyData->SetPoints(emptyPoints);

  // Add the empty polydata to elements
  paths->AddInputData(emptyPolyData);
  actuals->AddInputData(emptyPolyData);
  segmentGaps->AddInputData(emptyPolyData);
  planeData->AddInputData(emptyPolyData);
  arenaCylinders->AddInputData(emptyPolyData);
  arenaRings->AddInputData(emptyPolyData);
  blackboxTapes->AddInputData(emptyPolyData);
  blackboxHighlightTapes->AddInputData(emptyPolyData);
  xiaoVecArrows->AddInputData(emptyPolyData);
  directRabbitData->AddInputData(emptyPolyData);
  targetActuals->AddInputData(emptyPolyData);  // 030 M9b
  targetBeaconsLeft->AddInputData(emptyPolyData);   // 030 M9b.2
  targetBeaconsRight->AddInputData(emptyPolyData);  // 030 M9b.2
  chaseCameraFov->AddInputData(emptyPolyData);      // 030 M9b.3

  // Update planeData to ensure it has an input port
  planeData->Update();

  // Create an actor for the plane
  vtkNew<vtkPolyDataMapper> planeMapper;
  planeMapper->SetInputConnection(planeData->GetOutputPort());
  vtkNew<vtkActor> planeActor;
  planeActor->SetMapper(planeMapper);

  // 041 P2-3 — the containment cylinder. Mostly transparent so it frames the
  // flight without hiding it; drawn as a surface with its edges picked out, so
  // the floor and ceiling RINGS read clearly (those are the bounds that
  // actually terminate a scenario) even where the wall is nearly invisible.
  //
  // ⚠️ Backface culling OFF and lighting OFF deliberately: from inside the
  // cylinder — which is where the camera almost always is — a lit, culled
  // surface disappears entirely, and an arena you cannot see is worse than no
  // arena at all.
  arenaCylinders->Update();
  arenaRings->Update();
  vtkNew<vtkPolyDataMapper> arenaMapper;
  arenaMapper->SetInputConnection(arenaCylinders->GetOutputPort());
  arenaActor = vtkSmartPointer<vtkActor>::New();
  arenaActor->SetMapper(arenaMapper);
  arenaActor->GetProperty()->SetColor(0.35, 0.75, 1.0);   // cool blue — not a flight colour
  arenaActor->GetProperty()->SetOpacity(0.06);            // the wall: barely there
  arenaActor->GetProperty()->SetLighting(false);
  arenaActor->GetProperty()->BackfaceCullingOff();
  arenaActor->PickableOff();
  arenaActor->SetVisibility(false);   // shown only while focused AND playing

  // The floor/ceiling outlines get their OWN actor because they need a
  // completely different opacity from the wall — one actor cannot carry both,
  // and at the wall's 0.06 the rings were exactly what did not read.
  vtkNew<vtkPolyDataMapper> arenaRingMapper;
  arenaRingMapper->SetInputConnection(arenaRings->GetOutputPort());
  arenaRingActor = vtkSmartPointer<vtkActor>::New();
  arenaRingActor->SetMapper(arenaRingMapper);
  arenaRingActor->GetProperty()->SetColor(0.45, 0.85, 1.0);
  arenaRingActor->GetProperty()->SetOpacity(0.85);        // solid, so the bounds read
  arenaRingActor->GetProperty()->SetLighting(false);
  arenaRingActor->PickableOff();
  arenaRingActor->SetVisibility(false);

  // Update mappers
  vtkNew<vtkPolyDataMapper> mapper1;
  vtkNew<vtkTubeFilter> tubeFilter1;
  tubeFilter1->SetInputConnection(paths->GetOutputPort());
  tubeFilter1->SetRadius(0.2);
  tubeFilter1->SetNumberOfSides(10);
  mapper1->SetInputConnection(tubeFilter1->GetOutputPort());

  // Direct rabbit: magenta spheres 1.25x red pipe radius (ground truth cross-check)
  vtkNew<vtkSphereSource> directRabbitSphere;
  directRabbitSphere->SetRadius(0.28);  // 1.4x red pipe radius (0.2)
  directRabbitSphere->SetPhiResolution(8);
  directRabbitSphere->SetThetaResolution(8);
  vtkNew<vtkGlyph3D> directRabbitGlyphs;
  directRabbitGlyphs->SetInputConnection(directRabbitData->GetOutputPort());
  directRabbitGlyphs->SetSourceConnection(directRabbitSphere->GetOutputPort());
  vtkNew<vtkPolyDataMapper> directRabbitMapper;
  directRabbitMapper->SetInputConnection(directRabbitGlyphs->GetOutputPort());
  directRabbitActor = vtkSmartPointer<vtkActor>::New();
  directRabbitActor->SetMapper(directRabbitMapper);
  directRabbitActor->GetProperty()->SetColor(1.0, 0.4, 0.7);  // Magenta/pink
  directRabbitActor->GetProperty()->SetOpacity(0.8);

  vtkNew<vtkPolyDataMapper> mapper2;
  mapper2->SetInputConnection(actuals->GetOutputPort());

  vtkNew<vtkPolyDataMapper> mapper3;
  vtkNew<vtkTubeFilter> tubeFilter3;
  tubeFilter3->SetInputConnection(segmentGaps->GetOutputPort());
  tubeFilter3->SetRadius(0.1);
  tubeFilter3->SetNumberOfSides(10);
  mapper3->SetInputConnection(tubeFilter3->GetOutputPort());

  // Create blackbox actor (dimmed for full flight display)
  blackboxActor = vtkSmartPointer<vtkActor>::New();
  vtkNew<vtkPolyDataMapper> blackboxMapper;
  blackboxMapper->SetInputConnection(blackboxTapes->GetOutputPort());
  blackboxActor->SetMapper(blackboxMapper);
  
  // Set properties for the blackbox tape (top/bottom coloring)
  vtkProperty* blackboxProperty = blackboxActor->GetProperty();
  blackboxProperty->SetColor(1.0, 0.5, 0.0);  // Orange for top face (canopy)
  blackboxProperty->SetLighting(true);
  blackboxProperty->SetInterpolation(VTK_FLAT);
  blackboxProperty->SetBackfaceCulling(false);
  blackboxProperty->SetFrontfaceCulling(false);
  blackboxProperty->SetAmbient(0.1);
  blackboxProperty->SetDiffuse(0.8);
  blackboxProperty->SetSpecular(0.1);
  blackboxProperty->SetSpecularPower(10);
  blackboxProperty->SetOpacity(1.0);

  // Create a new property for the back face (bottom)
  vtkNew<vtkProperty> blackboxBackProperty;
  blackboxBackProperty->SetColor(0.0, 1.0, 0.0);  // Green for bottom face (belly)
  blackboxBackProperty->SetAmbient(0.1);
  blackboxBackProperty->SetDiffuse(0.8);
  blackboxBackProperty->SetSpecular(0.1);
  blackboxBackProperty->SetSpecularPower(10);
  blackboxBackProperty->SetOpacity(1.0);
  
  // Set the back face property
  blackboxActor->SetBackfaceProperty(blackboxBackProperty);
  
  // Create blackbox highlight actor (bright for test spans)
  blackboxHighlightActor = vtkSmartPointer<vtkActor>::New();
  vtkNew<vtkPolyDataMapper> blackboxHighlightMapper;
  blackboxHighlightMapper->SetInputConnection(blackboxHighlightTapes->GetOutputPort());
  blackboxHighlightActor->SetMapper(blackboxHighlightMapper);
  
  // Set properties for highlighted test spans (brighter)
  vtkProperty* highlightProperty = blackboxHighlightActor->GetProperty();
  highlightProperty->SetColor(1.0, 0.6, 0.0);  // Bright orange for top face (canopy)
  highlightProperty->SetLighting(true);
  highlightProperty->SetInterpolation(VTK_FLAT);
  highlightProperty->SetBackfaceCulling(false);
  highlightProperty->SetFrontfaceCulling(false);
  highlightProperty->SetAmbient(0.2);
  highlightProperty->SetDiffuse(1.0);
  highlightProperty->SetSpecular(0.2);
  highlightProperty->SetSpecularPower(20);
  highlightProperty->SetOpacity(1.0);

  // Create a new property for the back face (bottom) of highlights
  vtkNew<vtkProperty> highlightBackProperty;
  highlightBackProperty->SetColor(0.0, 1.0, 0.0);  // Bright green for bottom face (belly)
  highlightBackProperty->SetAmbient(0.2);
  highlightBackProperty->SetDiffuse(1.0);
  highlightBackProperty->SetSpecular(0.2);
  highlightBackProperty->SetSpecularPower(20);
  highlightBackProperty->SetOpacity(1.0);
  
  // Set the back face property for highlights
  blackboxHighlightActor->SetBackfaceProperty(highlightBackProperty);

  // Create xiao vec arrow actor for visualizing craft-to-target vectors
  xiaoVecActor = vtkSmartPointer<vtkActor>::New();
  vtkNew<vtkPolyDataMapper> xiaoVecMapper;
  xiaoVecMapper->SetInputConnection(xiaoVecArrows->GetOutputPort());
  xiaoVecActor->SetMapper(xiaoVecMapper);
  xiaoVecActor->GetProperty()->SetColor(0.5, 0.0, 0.8);  // Purple arrows
  xiaoVecActor->GetProperty()->SetLineWidth(1.0);

  // Update actors
  actor1->SetMapper(mapper1);
  actor2->SetMapper(mapper2);
  actor3->SetMapper(mapper3);

  // Set properties for the tape (actor2)
  vtkProperty* property = actor2->GetProperty();

  // Enable two-sided surface rendering
  property->SetLighting(true);
  property->SetInterpolation(VTK_FLAT);
  property->SetBackfaceCulling(false);
  property->SetFrontfaceCulling(false);

  // Set different colors for front and back faces
  property->SetColor(1.0, 0.7, 0.0);  // Orange for front face (top)
  property->SetAmbient(0.1);
  property->SetDiffuse(0.8);
  property->SetSpecular(0.1);
  property->SetSpecularPower(10);

  // Set opacity to 1 (fully opaque)
  property->SetOpacity(1.0);

  // Create a new property for the back face
  vtkNew<vtkProperty> backProperty;
  backProperty->SetColor(0.0, 1.0, 1.0);  // Blue for back face (bottom)
  backProperty->SetAmbient(0.1);
  backProperty->SetDiffuse(0.8);
  backProperty->SetSpecular(0.1);
  backProperty->SetSpecularPower(10);
  backProperty->SetOpacity(1.0);

  // Set the back face property
  actor2->SetBackfaceProperty(backProperty);

  // 030 M9b — Target-craft tape actor. Distinct purple/violet color
  // scheme so chase (orange front / cyan back) and target read as
  // clearly different ribbons in the 3rd-person view. Empty input
  // for pathgen-mode dmps ⇒ nothing renders, no perf cost.
  vtkNew<vtkPolyDataMapper> targetMapper;
  targetMapper->SetInputConnection(targetActuals->GetOutputPort());
  targetActor = vtkSmartPointer<vtkActor>::New();
  targetActor->SetMapper(targetMapper);
  vtkProperty* targetProp = targetActor->GetProperty();
  targetProp->SetLighting(true);
  targetProp->SetInterpolation(VTK_FLAT);
  targetProp->SetBackfaceCulling(false);
  targetProp->SetFrontfaceCulling(false);
  // 030 M9b color routing 2026-05-08: target tape inherits orange/cyan
  // (was chase tape's color in M1 mode) because the M2 source IS an
  // M1 chase recording playing in role of rabbit — visual identity
  // stays consistent with "this is an M1-chase trajectory" across
  // modes. The new M2 chase craft (the controller under test) gets
  // the magenta/lime color, applied to actor2 in updateGenerationDisplay
  // when isTrackerMode_=true. M1 mode actor2 stays orange/cyan.
  targetProp->SetColor(1.0, 0.7, 0.0);   // Orange front face (top) — was actor2's M1 color
  targetProp->SetAmbient(0.1);
  targetProp->SetDiffuse(0.8);
  targetProp->SetSpecular(0.1);
  targetProp->SetSpecularPower(10);
  targetProp->SetOpacity(1.0);
  vtkNew<vtkProperty> targetBackProperty;
  targetBackProperty->SetColor(0.0, 1.0, 1.0);  // Cyan back face (bottom) — was actor2's M1 back color
  targetBackProperty->SetAmbient(0.1);
  targetBackProperty->SetDiffuse(0.8);
  targetBackProperty->SetSpecular(0.1);
  targetBackProperty->SetSpecularPower(10);
  targetBackProperty->SetOpacity(1.0);
  targetActor->SetBackfaceProperty(targetBackProperty);

  // 030 M9b.2 — Beacon glyph trail. Small spheres at each tick's
  // beacon world position; navigation-light convention (RED port,
  // GREEN starboard). Trail visualizes target craft body roll —
  // wingtip beacons trace the bank angle of every turn, giving
  // orientation context that the tape ribbon alone doesn't show.
  vtkNew<vtkSphereSource> beaconSphere;
  beaconSphere->SetRadius(0.15);  // Small dotted-trail aesthetic
  beaconSphere->SetPhiResolution(8);
  beaconSphere->SetThetaResolution(8);

  vtkNew<vtkGlyph3D> beaconLeftGlyphs;
  beaconLeftGlyphs->SetInputConnection(targetBeaconsLeft->GetOutputPort());
  beaconLeftGlyphs->SetSourceConnection(beaconSphere->GetOutputPort());
  vtkNew<vtkPolyDataMapper> beaconLeftMapper;
  beaconLeftMapper->SetInputConnection(beaconLeftGlyphs->GetOutputPort());
  targetBeaconLeftActor = vtkSmartPointer<vtkActor>::New();
  targetBeaconLeftActor->SetMapper(beaconLeftMapper);
  targetBeaconLeftActor->GetProperty()->SetColor(1.0, 0.0, 0.0);  // Red — port
  targetBeaconLeftActor->GetProperty()->SetOpacity(0.9);

  vtkNew<vtkGlyph3D> beaconRightGlyphs;
  beaconRightGlyphs->SetInputConnection(targetBeaconsRight->GetOutputPort());
  beaconRightGlyphs->SetSourceConnection(beaconSphere->GetOutputPort());
  vtkNew<vtkPolyDataMapper> beaconRightMapper;
  beaconRightMapper->SetInputConnection(beaconRightGlyphs->GetOutputPort());
  targetBeaconRightActor = vtkSmartPointer<vtkActor>::New();
  targetBeaconRightActor->SetMapper(beaconRightMapper);
  targetBeaconRightActor->GetProperty()->SetColor(0.0, 1.0, 0.0);  // Green — starboard
  targetBeaconRightActor->GetProperty()->SetOpacity(0.9);

  // 030 M9b.3 — Chase camera FOV pyramid wireframe. Yellow lines,
  // semi-transparent. Single pyramid per scenario follows the latest
  // visible chase camera tick — visualizes "is target in chase FOV?"
  vtkNew<vtkPolyDataMapper> fovMapper;
  fovMapper->SetInputConnection(chaseCameraFov->GetOutputPort());
  chaseCameraFovActor = vtkSmartPointer<vtkActor>::New();
  chaseCameraFovActor->SetMapper(fovMapper);
  chaseCameraFovActor->GetProperty()->SetColor(1.0, 1.0, 0.0);  // Yellow
  chaseCameraFovActor->GetProperty()->SetOpacity(0.45);
  chaseCameraFovActor->GetProperty()->SetLineWidth(1.2);

  renderer->AddActor(planeActor);
  renderer->AddActor(arenaActor);      // 041 P2-3 — containment cylinder (wall)
  renderer->AddActor(arenaRingActor);  // 041 P2-3 — floor/ceiling outlines
  renderer->AddActor(actor1);  // Red path line (projected rabbit)
  renderer->AddActor(directRabbitActor);  // Magenta path (direct rabbit ground truth)
  renderer->AddActor(actor2);  // Yellow flight tape
  renderer->AddActor(targetActor);  // 030 M9b — magenta/lime target-craft tape (tracker mode only)
  renderer->AddActor(targetBeaconLeftActor);   // 030 M9b.2 — red beacon trail (port)
  renderer->AddActor(targetBeaconRightActor);  // 030 M9b.2 — green beacon trail (starboard)
  renderer->AddActor(chaseCameraFovActor);     // 030 M9b.3 — yellow FOV pyramid

  // 030 M9b detail-toggle 2026-05-08: hide the three debug-aid overlays
  // by default. Operator presses 'd' to show during troubleshooting
  // (toggleTrackerDetail flips these via SetVisibility 0/1).
  targetBeaconLeftActor->SetVisibility(this->trackerDetailVisible_ ? 1 : 0);
  targetBeaconRightActor->SetVisibility(this->trackerDetailVisible_ ? 1 : 0);
  chaseCameraFovActor->SetVisibility(this->trackerDetailVisible_ ? 1 : 0);
  renderer->AddActor(actor3);  // Blue delta lines

  // 037 P-O12 — chase paper-airplane glyph (streak-colored attitude marker).
  createChasePlaneGlyph();
  renderer->AddActor(chasePlaneActor);

  // Only add blackbox actors if there's blackbox data
  if (!blackboxAircraftStates.empty()) {
    renderer->AddActor(blackboxActor);
    renderer->AddActor(blackboxHighlightActor);
    // Add xiao-specific actors if in xiao mode
    if (inXiaoMode) {
      renderer->AddActor(xiaoVecActor);
    }
  }

  // Create text actors for generation and fitness display
  generationTextActor = vtkSmartPointer<vtkTextActor>::New();
  generationTextActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  generationTextActor->GetTextProperty()->SetVerticalJustificationToBottom();
  generationTextActor->GetTextProperty()->SetJustificationToRight();
  generationTextActor->SetInput("Generation:");
  renderer->AddActor2D(generationTextActor);

  generationValueActor = vtkSmartPointer<vtkTextActor>::New();
  generationValueActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  generationValueActor->GetTextProperty()->SetVerticalJustificationToBottom();
  generationValueActor->GetTextProperty()->SetJustificationToLeft();
  generationValueActor->SetInput("0");
  renderer->AddActor2D(generationValueActor);

  fitnessTextActor = vtkSmartPointer<vtkTextActor>::New();
  fitnessTextActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  fitnessTextActor->GetTextProperty()->SetVerticalJustificationToBottom();
  fitnessTextActor->GetTextProperty()->SetJustificationToRight();
  fitnessTextActor->SetInput("Fitness:");
  renderer->AddActor2D(fitnessTextActor);

  fitnessValueActor = vtkSmartPointer<vtkTextActor>::New();
  fitnessValueActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  fitnessValueActor->GetTextProperty()->SetVerticalJustificationToBottom();
  fitnessValueActor->GetTextProperty()->SetJustificationToLeft();
  fitnessValueActor->SetInput("0.000");
  renderer->AddActor2D(fitnessValueActor);

  testTextActor = vtkSmartPointer<vtkTextActor>::New();
  testTextActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  testTextActor->GetTextProperty()->SetVerticalJustificationToBottom();
  testTextActor->GetTextProperty()->SetJustificationToRight();
  testTextActor->SetInput("Test:");
  renderer->AddActor2D(testTextActor);

  testValueActor = vtkSmartPointer<vtkTextActor>::New();
  testValueActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0); // White text
  testValueActor->GetTextProperty()->SetVerticalJustificationToBottom();
  testValueActor->GetTextProperty()->SetJustificationToLeft();
  testValueActor->SetInput("-");
  renderer->AddActor2D(testValueActor);

  // 037 P-O12 — playback score HUD: total score (top) + ×multiplier (bottom),
  // positioned left of the control stick each frame in updateControlsOverlay.
  // Hidden until playback; multiplier tinted gray→red to match the chase glyph.
  scoreValueActor = vtkSmartPointer<vtkTextActor>::New();
  scoreValueActor->GetTextProperty()->SetFontSize(20);
  scoreValueActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0);
  scoreValueActor->GetTextProperty()->SetJustificationToRight();
  scoreValueActor->GetTextProperty()->SetVerticalJustificationToCentered();
  scoreValueActor->SetInput("0");
  scoreValueActor->VisibilityOff();
  renderer->AddActor2D(scoreValueActor);

  multValueActor = vtkSmartPointer<vtkTextActor>::New();
  multValueActor->GetTextProperty()->SetFontSize(20);
  multValueActor->GetTextProperty()->SetColor(0.6, 0.6, 0.6);  // gray = no streak
  multValueActor->GetTextProperty()->SetJustificationToRight();
  multValueActor->GetTextProperty()->SetVerticalJustificationToCentered();
  multValueActor->SetInput("x1.0");
  multValueActor->VisibilityOff();
  renderer->AddActor2D(multValueActor);

  // Set initial text display
  updateTextDisplay(0, 0.0);

  // Enable anti-aliasing (multi-sampling)
  renderWindow->SetMultiSamples(4); // Use 4x MSAA

  // Enable depth peeling for proper transparency rendering
  renderWindow->SetAlphaBitPlanes(1);
  renderWindow->SetMultiSamples(0);
  renderer->SetUseDepthPeeling(1);
  renderer->SetMaximumNumberOfPeels(100);  // Maximum number of depth peels
  renderer->SetOcclusionRatio(0.1);        // Occlusion ratio

  // Create stopwatch (initially hidden)
  createStopwatch();
  // Create control HUD (initially hidden)
  createControlsOverlay();
  createCameraPOVMiniPanel();  // 030 M9b — camera-POV mini-screen actors

  // render
  renderWindow->Render();

  // exit command
  vtkNew<ExitCommand> exitCommand;
  exitCommand->Interactor = renderWindowInteractor;
  exitCommand->RendererPtr = this;
  renderWindowInteractor->AddObserver(vtkCommand::ExitEvent, exitCommand);
  
  // Timer callback for animation
  vtkNew<vtkCallbackCommand> timerCallback;
  timerCallback->SetCallback([](vtkObject* caller, unsigned long eid, void* clientdata, void* calldata) {
    Renderer* renderer = static_cast<Renderer*>(clientdata);
    // Double-check that animation is still active and timer ID is valid
    if (renderer && renderer->isPlaybackActive && renderer->animationTimerId != 0) {
      // Additional safety check - only proceed if we have a valid renderWindowInteractor
      if (renderer->renderWindowInteractor) {
        renderer->updatePlaybackAnimation();
      }
    }
  });
  timerCallback->SetClientData(this);
  renderWindowInteractor->AddObserver(vtkCommand::TimerEvent, timerCallback);
}

std::vector<vec3> Renderer::pathToVector(std::vector<Path> path) {
  std::vector<vec3> points;
  for (const auto& p : path) {
    points.push_back(p.start);
  }
  return points;
}

std::vector<vec3> Renderer::stateToVector(std::vector<AircraftState> state) {
  std::vector<vec3> points;
  for (const auto& s : state) {
    points.push_back(s.getPosition());
  }
  return points;
}

std::vector<vec3> Renderer::targetSamplesToVector(const std::vector<CopiedTargetSample>& samples) {
  std::vector<vec3> points;
  points.reserve(samples.size());
  for (const auto& s : samples) {
    points.push_back(s.position);
  }
  return points;
}

std::vector<vec3> Renderer::targetSamplesToOrientation(const std::vector<CopiedTargetSample>& samples) {
  std::vector<vec3> points;
  points.reserve(samples.size());
  for (const auto& s : samples) {
    // Mirror stateToOrientation — body -Z is the world-up direction
    // for ribbon orientation. Source dmps use the same 180°-yaw
    // convention as chase, so this works for both.
    points.push_back(s.orientation * -vec3::UnitZ());
  }
  return points;
}

std::vector<vec3> Renderer::targetSamplesToBeaconPositions(
    const std::vector<CopiedTargetSample>& samples,
    const vec3& beacon_mount_body) {
  std::vector<vec3> positions;
  positions.reserve(samples.size());
  for (const auto& s : samples) {
    // World pos = target_pos + target_quat × beacon_body_mount.
    // Eigen quaternion-vector multiply rotates the vector through the
    // quat; this is the same operation as stateToOrientation but
    // applied to a wingtip offset rather than UnitZ.
    positions.push_back(s.position + s.orientation * beacon_mount_body);
  }
  return positions;
}

vtkSmartPointer<vtkPolyData> Renderer::createFovPyramidLines(vec3 offset,
    const CameraViewSample& cam,
    gp_scalar length,
    const gp_quat* chaseOrientWorld) {
  vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
  vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
  vtkSmartPointer<vtkCellArray> lines = vtkSmartPointer<vtkCellArray>::New();

  // Camera-frame basis: +x forward, +y right, +z down (NED body, M5
  // convention). Exact inverse of projectBeacon() in camera_projection.cc:
  //   theta <= max_half_rad, |theta*cos(phi)| <= half_h_rad, |theta*sin(phi)| <= half_v_rad.
  // Drawn on a constant-radius `length` (10 m) spherical cap so wide fisheyes
  // (e.g. 1.26 mm 73.5° circular vignette × ±54.8° V) render with exact true
  // angles in the corners and no tan(theta) distortion.
  constexpr gp_scalar kPi = static_cast<gp_scalar>(3.14159265358979323846);
  constexpr gp_scalar kDegToRad = kPi / static_cast<gp_scalar>(180);
  constexpr gp_scalar kMaxSafeRad = static_cast<gp_scalar>(89.0) * kDegToRad;

  const gp_scalar half_h_rad = std::max(static_cast<gp_scalar>(0.5) * kDegToRad,
      static_cast<gp_scalar>(cam.camera_fov_h_deg) * static_cast<gp_scalar>(0.5) * kDegToRad);
  const gp_scalar half_v_rad = std::max(static_cast<gp_scalar>(0.5) * kDegToRad,
      static_cast<gp_scalar>(cam.camera_fov_v_deg) * static_cast<gp_scalar>(0.5) * kDegToRad);
  gp_scalar max_half_rad = kMaxSafeRad;
  if (ConfigManager::isInitialized()) {
    max_half_rad = std::min(
        max_half_rad,
        static_cast<gp_scalar>(ConfigManager::getConfig().cameraMaxHalfAngleDeg) * kDegToRad);
  }

  // Exact polar acceptance radius theta_max(phi) around camera +x axis.
  auto thetaBoundary = [&](gp_scalar phi) -> gp_scalar {
    gp_scalar th = max_half_rad;
    const gp_scalar ca = std::abs(std::cos(phi));
    const gp_scalar sa = std::abs(std::sin(phi));
    if (ca > static_cast<gp_scalar>(1e-9)) th = std::min(th, half_h_rad / ca);
    if (sa > static_cast<gp_scalar>(1e-9)) th = std::min(th, half_v_rad / sa);
    return std::min(th, kMaxSafeRad);
  };

  auto polarToCam = [&](gp_scalar th, gp_scalar phi) -> gp_vec3 {
    const gp_scalar st = std::sin(th);
    return gp_vec3(std::cos(th), st * std::cos(phi), st * std::sin(phi)) * length;
  };

  auto bearingToCam = [&](gp_scalar bx, gp_scalar by) -> gp_vec3 {
    const gp_scalar th = std::sqrt(bx * bx + by * by);
    if (th < static_cast<gp_scalar>(1e-9)) {
      return gp_vec3(length, static_cast<gp_scalar>(0), static_cast<gp_scalar>(0));
    }
    const gp_scalar sn = std::sin(th) / th;
    return gp_vec3(std::cos(th), sn * bx, sn * by) * length;
  };

  // Rotate to world frame via varied camera quat, translate to camera world pos,
  // then add per-arena offset for the renderer's tile layout.
  auto toWorld = [&](const gp_vec3& cam_local) -> vec3 {
    gp_vec3 world = cam.camera_pose_world_orient * cam_local
                  + cam.camera_pose_world_pos;
    return vec3{ world[0] + offset[0], world[1] + offset[1], world[2] + offset[2] };
  };

  auto addPt = [&](const vec3& p) -> vtkIdType {
    return points->InsertNextPoint(p[0], p[1], p[2]);
  };
  auto addLine = [&](vtkIdType a, vtkIdType b) {
    vtkSmartPointer<vtkLine> ln = vtkSmartPointer<vtkLine>::New();
    ln->GetPointIds()->SetId(0, a);
    ln->GetPointIds()->SetId(1, b);
    lines->InsertNextCell(ln);
  };

  const vec3 apex = vec3{ cam.camera_pose_world_pos[0] + offset[0],
                          cam.camera_pose_world_pos[1] + offset[1],
                          cam.camera_pose_world_pos[2] + offset[2] };
  const vtkIdType idApex = addPt(apex);

  // Collect exact analytical corner azimuths in Quadrant I, then mirror to all 4 quadrants.
  std::vector<gp_scalar> q1Corners;
  const gp_scalar diag_rad = std::sqrt(half_h_rad * half_h_rad + half_v_rad * half_v_rad);
  if (diag_rad <= max_half_rad + static_cast<gp_scalar>(1e-6)) {
    q1Corners.push_back(std::atan2(half_v_rad, half_h_rad));
  } else {
    if (half_v_rad < max_half_rad) {
      q1Corners.push_back(std::asin(half_v_rad / max_half_rad));
    }
    if (half_h_rad < max_half_rad) {
      q1Corners.push_back(std::acos(half_h_rad / max_half_rad));
    }
    if (q1Corners.empty()) {
      q1Corners.push_back(kPi * static_cast<gp_scalar>(0.25));  // pure circle
    }
  }

  std::vector<gp_scalar> cornerPhis;
  for (gp_scalar q : q1Corners) {
    cornerPhis.push_back(q);
    cornerPhis.push_back(kPi - q);
    cornerPhis.push_back(kPi + q);
    cornerPhis.push_back(static_cast<gp_scalar>(2) * kPi - q);
  }

  // Build sorted rim azimuth samples: 72 uniform (5° steps) + cardinals + exact corners.
  constexpr int kRimSteps = 72;
  std::vector<gp_scalar> rimPhis;
  rimPhis.reserve(kRimSteps + cornerPhis.size() + 4);
  for (int i = 0; i < kRimSteps; ++i) {
    rimPhis.push_back(static_cast<gp_scalar>(2) * kPi *
                      static_cast<gp_scalar>(i) / static_cast<gp_scalar>(kRimSteps));
  }
  for (gp_scalar cp : cornerPhis) rimPhis.push_back(cp);
  std::sort(rimPhis.begin(), rimPhis.end());
  std::vector<gp_scalar> uniqPhis;
  uniqPhis.reserve(rimPhis.size());
  for (gp_scalar p : rimPhis) {
    if (p >= static_cast<gp_scalar>(2) * kPi - static_cast<gp_scalar>(1e-4)) continue;
    if (uniqPhis.empty() || std::abs(p - uniqPhis.back()) > static_cast<gp_scalar>(1e-4)) {
      uniqPhis.push_back(p);
    }
  }

  // 1. Closed outer rim loop on the `length`-m spherical cap.
  std::vector<vtkIdType> rimIds;
  rimIds.reserve(uniqPhis.size());
  for (gp_scalar phi : uniqPhis) {
    rimIds.push_back(addPt(toWorld(polarToCam(thetaBoundary(phi), phi))));
  }
  for (size_t i = 0; i < rimIds.size(); ++i) {
    addLine(rimIds[i], rimIds[(i + 1) % rimIds.size()]);
  }

  // 2. Radial ribs from camera aperture to 4 cardinals (R, D, L, U) + exact corners.
  const gp_scalar kCardinals[4] = {
    static_cast<gp_scalar>(0),
    static_cast<gp_scalar>(0.5) * kPi,
    kPi,
    static_cast<gp_scalar>(1.5) * kPi
  };
  for (gp_scalar phi : kCardinals) {
    const vtkIdType idRim = addPt(toWorld(polarToCam(thetaBoundary(phi), phi)));
    addLine(idApex, idRim);
  }
  for (gp_scalar phi : cornerPhis) {
    const vtkIdType idRim = addPt(toWorld(polarToCam(thetaBoundary(phi), phi)));
    addLine(idApex, idRim);
  }

  // 3. Optical boresight ray (+x) + small center crosshair on the spherical cap
  //    so per-scenario boresight yaw/pitch variation is immediately visible.
  const vtkIdType idCenter = addPt(toWorld(gp_vec3(length, static_cast<gp_scalar>(0), static_cast<gp_scalar>(0))));
  addLine(idApex, idCenter);
  const gp_scalar kCrossHalf = static_cast<gp_scalar>(0.04) * length;
  addLine(addPt(toWorld(gp_vec3(length, -kCrossHalf, static_cast<gp_scalar>(0)))),
          addPt(toWorld(gp_vec3(length, +kCrossHalf, static_cast<gp_scalar>(0)))));
  addLine(addPt(toWorld(gp_vec3(length, static_cast<gp_scalar>(0), -kCrossHalf))),
          addPt(toWorld(gp_vec3(length, static_cast<gp_scalar>(0), +kCrossHalf))));

  // 4. Up-vector "T" flag on the top-center rim (phi = -pi/2, camera -z)
  //    so camera roll variation + chase bank remain clear at a glance.
  const gp_scalar topPhi = -static_cast<gp_scalar>(0.5) * kPi;
  const gp_scalar topTh  = thetaBoundary(topPhi);
  const gp_vec3 flagBase_cam = polarToCam(topTh, topPhi);
  // Tangent upward unit vector on the sphere at top center (-sin(th), 0, -cos(th))
  const gp_vec3 upTan_cam(-std::sin(topTh), static_cast<gp_scalar>(0), -std::cos(topTh));
  const gp_scalar flagLen = static_cast<gp_scalar>(0.14) * length;
  const gp_scalar barHalf = static_cast<gp_scalar>(0.07) * length;
  const gp_vec3 flagTip_cam = flagBase_cam + upTan_cam * flagLen;
  const gp_vec3 barL_cam = flagTip_cam + gp_vec3(static_cast<gp_scalar>(0), -barHalf, static_cast<gp_scalar>(0));
  const gp_vec3 barR_cam = flagTip_cam + gp_vec3(static_cast<gp_scalar>(0), +barHalf, static_cast<gp_scalar>(0));
  addLine(addPt(toWorld(flagBase_cam)), addPt(toWorld(flagTip_cam)));
  addLine(addPt(toWorld(barL_cam)),     addPt(toWorld(barR_cam)));

  // 5. 3D Airframe obstruction silhouette + sparse hatch on the spherical cap
  //    (mirrors updateCameraPOVMiniPanel's mountQ-rotated airframe test).
  if (chaseOrientWorld != nullptr) {
    autoc::eval::AirframeObstruction airframe = autoc::eval::hb1AirframeObstruction();
    gp_vec3 mount = autoc::eval::CameraConfig{}.mount_offset_body;
    if (ConfigManager::isInitialized()) {
      const auto& cfg = ConfigManager::getConfig();
      airframe.enabled = (cfg.airframeObstructionEnabled != 0);
      airframe.wing_min = gp_vec3(static_cast<gp_scalar>(cfg.airframeWingMinX),
                                  static_cast<gp_scalar>(cfg.airframeWingMinY),
                                  static_cast<gp_scalar>(cfg.airframeWingMinZ));
      airframe.wing_max = gp_vec3(static_cast<gp_scalar>(cfg.airframeWingMaxX),
                                  static_cast<gp_scalar>(cfg.airframeWingMaxY),
                                  static_cast<gp_scalar>(cfg.airframeWingMaxZ));
      airframe.nose_min = gp_vec3(static_cast<gp_scalar>(cfg.airframeNoseMinX),
                                  static_cast<gp_scalar>(cfg.airframeNoseMinY),
                                  static_cast<gp_scalar>(cfg.airframeNoseMinZ));
      airframe.nose_max = gp_vec3(static_cast<gp_scalar>(cfg.airframeNoseMaxX),
                                  static_cast<gp_scalar>(cfg.airframeNoseMaxY),
                                  static_cast<gp_scalar>(cfg.airframeNoseMaxZ));
      airframe.prop_plane_x = static_cast<gp_scalar>(cfg.airframePropPlaneX);
      airframe.prop_axis_y = static_cast<gp_scalar>(cfg.airframePropAxisY);
      airframe.prop_axis_z = static_cast<gp_scalar>(cfg.airframePropAxisZ);
      airframe.prop_radius = static_cast<gp_scalar>(cfg.airframePropRadius);
      airframe.prop_attenuation = static_cast<gp_scalar>(cfg.airframePropAttenuation);
      mount = gp_vec3(static_cast<gp_scalar>(cfg.cameraMountOffsetX),
                      static_cast<gp_scalar>(cfg.cameraMountOffsetY),
                      static_cast<gp_scalar>(cfg.cameraMountOffsetZ));
    }

    if (airframe.enabled) {
      const gp_quat mountQ = (chaseOrientWorld->inverse() * cam.camera_pose_world_orient).normalized();
      constexpr int kNx = 32;
      constexpr int kNy = 20;
      const gp_scalar dx = (static_cast<gp_scalar>(2) * half_h_rad) / static_cast<gp_scalar>(kNx);
      const gp_scalar dy = (static_cast<gp_scalar>(2) * half_v_rad) / static_cast<gp_scalar>(kNy);
      bool inFov[kNy][kNx];
      bool blocked[kNy][kNx];
      for (int iy = 0; iy < kNy; ++iy) {
        const gp_scalar by = -half_v_rad + (static_cast<gp_scalar>(iy) + static_cast<gp_scalar>(0.5)) * dy;
        for (int ix = 0; ix < kNx; ++ix) {
          const gp_scalar bx = -half_h_rad + (static_cast<gp_scalar>(ix) + static_cast<gp_scalar>(0.5)) * dx;
          const gp_scalar th = std::sqrt(bx * bx + by * by);
          if (th > max_half_rad) {
            inFov[iy][ix] = false;
            blocked[iy][ix] = false;
            continue;
          }
          inFov[iy][ix] = true;
          const gp_vec3 d_cam = bearingToCam(bx, by) / length;
          const gp_vec3 d_body = mountQ * d_cam;
          const auto r = autoc::eval::testObstruction(mount, mount + d_body * length, airframe);
          blocked[iy][ix] = r.blocked;
        }
      }

      // Draw crisp boundary segments between blocked and clear cells + sparse slash inside blocked cells.
      auto clampBearing = [&](gp_scalar& bx, gp_scalar& by) {
        const gp_scalar th = std::sqrt(bx * bx + by * by);
        if (th > max_half_rad && th > static_cast<gp_scalar>(1e-9)) {
          const gp_scalar s = max_half_rad / th;
          bx *= s;
          by *= s;
        }
      };
      for (int iy = 0; iy < kNy; ++iy) {
        const gp_scalar by = -half_v_rad + (static_cast<gp_scalar>(iy) + static_cast<gp_scalar>(0.5)) * dy;
        for (int ix = 0; ix < kNx; ++ix) {
          if (!inFov[iy][ix]) continue;
          const gp_scalar bx = -half_h_rad + (static_cast<gp_scalar>(ix) + static_cast<gp_scalar>(0.5)) * dx;
          if (ix + 1 < kNx && inFov[iy][ix + 1] && blocked[iy][ix] != blocked[iy][ix + 1]) {
            gp_scalar x0 = bx + static_cast<gp_scalar>(0.5) * dx, y0 = by - static_cast<gp_scalar>(0.5) * dy;
            gp_scalar x1 = x0,                                   y1 = by + static_cast<gp_scalar>(0.5) * dy;
            clampBearing(x0, y0);
            clampBearing(x1, y1);
            addLine(addPt(toWorld(bearingToCam(x0, y0))), addPt(toWorld(bearingToCam(x1, y1))));
          }
          if (iy + 1 < kNy && inFov[iy + 1][ix] && blocked[iy][ix] != blocked[iy + 1][ix]) {
            gp_scalar x0 = bx - static_cast<gp_scalar>(0.5) * dx, y0 = by + static_cast<gp_scalar>(0.5) * dy;
            gp_scalar x1 = bx + static_cast<gp_scalar>(0.5) * dx, y1 = y0;
            clampBearing(x0, y0);
            clampBearing(x1, y1);
            addLine(addPt(toWorld(bearingToCam(x0, y0))), addPt(toWorld(bearingToCam(x1, y1))));
          }
          if (blocked[iy][ix] && ((ix + iy) % 2 == 0)) {
            gp_scalar x0 = bx - static_cast<gp_scalar>(0.35) * dx, y0 = by - static_cast<gp_scalar>(0.35) * dy;
            gp_scalar x1 = bx + static_cast<gp_scalar>(0.35) * dx, y1 = by + static_cast<gp_scalar>(0.35) * dy;
            clampBearing(x0, y0);
            clampBearing(x1, y1);
            addLine(addPt(toWorld(bearingToCam(x0, y0))), addPt(toWorld(bearingToCam(x1, y1))));
          }
        }
      }
    }
  }

  polyData->SetPoints(points);
  polyData->SetLines(lines);
  return polyData;
}

std::vector<vec3> Renderer::stateToOrientation(std::vector<AircraftState> state) {
  std::vector<vec3> points;
  for (const auto& s : state) {
    // Use the aircraft body Z-axis (up direction) for ribbon orientation
    points.push_back(s.getOrientation() * -vec3::UnitZ());
  }
  return points;
}

gp_fitness Renderer::extractFitnessFromGP(const std::vector<char>& gpData) {
  if (gpData.empty()) {
    return 0.0;
  }

  // Extract fitness from NN genome (NN01 binary format)
  if (!nn_detect_format(reinterpret_cast<const uint8_t*>(gpData.data()), gpData.size())) {
    std::cerr << "Error: archive does not contain NN data (no NN01 magic bytes)" << std::endl;
    return 0.0;
  }
  NNGenome genome;
  if (nn_deserialize(reinterpret_cast<const uint8_t*>(gpData.data()), gpData.size(), genome)) {
    return static_cast<gp_fitness>(genome.fitness);
  }
  std::cerr << "Error extracting fitness from NN genome" << std::endl;
  return 0.0;
}

void Renderer::updateTextDisplay(int generation, gp_fitness fitness) {
  // Store current values for resize updates
  currentGeneration = generation;
  currentFitness = fitness;
  
  // Get window size for responsive positioning
  int* size = renderWindow->GetSize();
  int windowWidth = size[0];
  int windowHeight = size[1];
  
  // Calculate font size based on window size (min 8, max 20)
  int fontSize = std::max(8, std::min(20, static_cast<int>(windowHeight * 0.02)));
  
  // Position calculations: bottom-right of text at 95% width and 95% height
  int anchorX = static_cast<int>(windowWidth * 0.95);
  // In VTK, Y=0 is at bottom, so 95% height means 5% from bottom
  int anchorY = static_cast<int>(windowHeight * 0.05); // 5% from bottom = lower right
  
  // Calculate line spacing
  int lineSpacing = fontSize + 6;
  
  // Position text so bottom-right corner is at anchor point
  // In VTK coordinates: test is lowest, fitness is middle, generation is highest
  int testY = anchorY;
  int fitnessY = anchorY + lineSpacing;
  int generationY = anchorY + (2 * lineSpacing);
  
  // Labels and values positioned relative to anchor
  int labelX = anchorX - 80; // Labels positioned left of anchor for right-justification
  int valueX = anchorX - 75; // Values start slightly right of labels
  
  // Update font sizes for all text actors
  generationTextActor->GetTextProperty()->SetFontSize(fontSize);
  generationValueActor->GetTextProperty()->SetFontSize(fontSize);
  fitnessTextActor->GetTextProperty()->SetFontSize(fontSize);
  fitnessValueActor->GetTextProperty()->SetFontSize(fontSize);
  testTextActor->GetTextProperty()->SetFontSize(fontSize);
  testValueActor->GetTextProperty()->SetFontSize(fontSize);
  
  // Update positions - labels right-justified, values left-justified
  generationTextActor->SetPosition(labelX, generationY);
  generationValueActor->SetPosition(valueX, generationY);
  fitnessTextActor->SetPosition(labelX, fitnessY);
  fitnessValueActor->SetPosition(valueX, fitnessY);
  testTextActor->SetPosition(labelX, testY);
  testValueActor->SetPosition(valueX, testY);
  
  // In xiao-only mode, hide generation and fitness (not applicable)
  if (inXiaoOnlyMode) {
    generationTextActor->SetVisibility(0);
    generationValueActor->SetVisibility(0);
    fitnessTextActor->SetVisibility(0);
    fitnessValueActor->SetVisibility(0);
  } else {
    // Update text content - use same formula as title bar (10000 - generation)
    int realGeneration = 10000 - generation;
    generationValueActor->SetInput(std::to_string(realGeneration).c_str());

    std::ostringstream fitnessStream;
    fitnessStream << std::fixed << std::setprecision(3) << fitness;
    fitnessValueActor->SetInput(fitnessStream.str().c_str());

    generationTextActor->SetVisibility(1);
    generationValueActor->SetVisibility(1);
    fitnessTextActor->SetVisibility(1);
    fitnessValueActor->SetVisibility(1);
  }

  // Update test display based on decode mode or xiao mode and current state
  if (inXiaoMode && !testSpans.empty()) {
    // Make test actors visible
    testTextActor->SetVisibility(1);
    testValueActor->SetVisibility(1);

    if (showingFullFlight) {
      testValueActor->SetInput("All");
    } else if (currentTestIndex >= 0 && currentTestIndex < testSpans.size()) {
      testValueActor->SetInput(std::to_string(currentTestIndex + 1).c_str());
    } else {
      testValueActor->SetInput("-");
    }
  } else {
    // Hide test actors when not in decode/xiao mode or no test spans
    testTextActor->SetVisibility(0);
    testValueActor->SetVisibility(0);
  }
}

// Extract the generation number from the key
int extractGenNumber(const std::string& input) {
  std::regex pattern("autoc-.*\\/gen(\\d+)\\.dmp");
  std::smatch matches;

  if (std::regex_search(input, matches, pattern) && matches.size() > 1) {
    return std::stoi(matches[1].str());
  }

  return -1;
}

// main method
int main(int argc, char** argv) {
  // Parse command line arguments
  enum { kOptAllowS3Fetch = 1000 };
  static struct option long_options[] = {
    {"keyname", required_argument, 0, 'k'},
    {"xiaofile", required_argument, 0, 'x'},
    {"config", required_argument, 0, 'i'},
    {"allow-s3-fetch", no_argument, 0, kOptAllowS3Fetch},
    {"help", no_argument, 0, 'h'},
    {0, 0, 0, 0}
  };

  std::string configFile = "autoc.ini";
  bool configExplicitlyProvided = false;
  int option_index = 0;
  int c;

  while ((c = getopt_long(argc, argv, "k:x:i:h", long_options, &option_index)) != -1) {
    switch (c) {
      case 'k':
        computedKeyName = optarg;
        break;
      case 'x':
        xiaoLogFile = optarg;
        break;
      case 'i':
        configFile = optarg;
        configExplicitlyProvided = true;
        break;
      case kOptAllowS3Fetch:
        autoc::setDmpCacheAllowS3Fetch(true);
        break;
      case 'h':
        printUsage(argv[0]);
        return 0;
      case '?':
        printUsage(argv[0]);
        return 1;
      default:
        break;
    }
  }

  // Handle positional arguments for backward compatibility
  if (computedKeyName.empty() && optind < argc) {
    computedKeyName = argv[optind];
  }
  
  std::string keyName = "";
  
  // Initialize configuration
  ConfigManager::initialize(configFile);

  // RAII guards guarantee:
  //  1) All VTK / OpenGL resources are finalized and released before main()
  //     returns (never during __cxa_finalize static destruction).
  //  2) All Aws::S3::S3Client instances are destroyed before Aws::ShutdownAPI
  //     runs on EVERY exit path (cache miss, error, or normal quit).
  struct AwsSdkGuard {
    Aws::SDKOptions options;
    bool initialized = false;
    void init() {
      if (!initialized) {
        Aws::InitAPI(options);
        initialized = true;
      }
    }
    ~AwsSdkGuard() {
      if (initialized) {
        Aws::ShutdownAPI(options);
        initialized = false;
      }
    }
  } awsGuard;

  struct RendererShutdownGuard {
    ~RendererShutdownGuard() { renderer.shutdown(); }
  } rendererGuard;

  try {
    // Load xiao log data if specified
    if (!xiaoLogFile.empty()) {
      // Set xiao-only mode (no simulation data needed)
      inXiaoOnlyMode = true;

      if (!loadXiaoData()) {
        std::cerr << "Failed to load xiao log data" << std::endl;
        return EXIT_FAILURE;
      }
      if (xiaoIsM2Log) {
        const auto& cfg = ConfigManager::getConfig();
        if (!configExplicitlyProvided || cfg.mode != "tracker") {
          std::cerr << "ERROR: M2 binary flight log '" << xiaoLogFile
                    << "' requires an explicit tracker config (-i <tracker.ini> with Mode = tracker)\n"
                    << "       so camera intrinsics, circular FOV vignette, mount offset, and airframe\n"
                    << "       obstruction match the flight firmware (got '" << configFile
                    << "', Mode=" << cfg.mode << ").\n"
                    << "       Example: " << argv[0] << " -i autoc-tracker.ini -x " << xiaoLogFile
                    << std::endl;
          return EXIT_FAILURE;
        }
        renderer.isTrackerMode_ = true;
        std::cout << "[RENDERER] M2 xiao flight mode: camera "
                  << cfg.cameraPixelsH << "x" << cfg.cameraPixelsV
                  << " @ " << cfg.cameraDegPerPixel << " deg/px"
                  << " (FOV " << (cfg.cameraPixelsH * cfg.cameraDegPerPixel)
                  << "x" << (cfg.cameraPixelsV * cfg.cameraDegPerPixel)
                  << " deg, maxHalf=" << cfg.cameraMaxHalfAngleDeg
                  << " deg, obstruction=" << cfg.airframeObstructionEnabled
                  << ") from " << configFile << std::endl;
      }
      if (!blackboxAircraftStates.empty()) {
        std::cout << "Xiao log data loaded: " << blackboxAircraftStates.size() << " states" << std::endl;
        renderer.inXiaoMode = true;
        extractXiaoTestSpans();

        if (!renderer.testSpans.empty()) {
          std::cout << "Found " << renderer.testSpans.size() << " test spans" << std::endl;
          renderer.currentTestIndex = 0;
          renderer.showingFullFlight = false;
          // Filter xiao data to show first test span immediately
          updateBlackboxForCurrentTest();
          std::cout << "Showing test 1: " << blackboxAircraftStates.size() << " states" << std::endl;
        } else {
          std::cout << "No autoc=Y test spans found, showing full flight" << std::endl;
          renderer.showingFullFlight = true;
        }
      }
    }

    // Skip S3 operations in xiao-only mode
    if (inXiaoOnlyMode) {
      // Initialize renderer without S3 data
      renderer.initialize();

      // Update text display (hides generation/fitness, shows test span)
      renderer.updateTextDisplay(0, 0.0f);

      // Render the initial scene with xiao data
      renderer.renderFullScene();

      // Print xiao-specific controls
      std::cout << "\nXiao Flight Mode Controls:" << std::endl;
      std::cout << "  t / r        Next / previous test span" << std::endl;
      std::cout << "  a            Show all flight" << std::endl;
      std::cout << "  SPACE        Play / pause  (040 T065a: was start/stop)" << std::endl;
      std::cout << "  . / ,        Step forward / back one tick" << std::endl;
      std::cout << "  > / <        Step +/- 10 ticks" << std::endl;
      std::cout << "  Home / End   Jump to start / end" << std::endl;
      std::cout << "  F            Rapid-finish" << std::endl;
      std::cout << "  f            Focus mode" << std::endl;
      if (renderer.isTrackerMode_) {
        std::cout << "  d            Toggle tracker detail overlays (3D FOV dome + wingtip beacons)" << std::endl;
        std::cout << "  [ / ]        Previous / next perception or hull-contact event" << std::endl;
      }
      std::cout << "  q            Quit" << std::endl;

      // Start the interactor
      renderer.renderWindowInteractor->Start();
      return 0;
    }

    // AWS setup (sim/S3 mode only — declared inside try so s3_client is
    // destroyed before awsGuard runs Aws::ShutdownAPI).
    awsGuard.init();
    std::shared_ptr<Aws::S3::S3Client> s3_client = getS3Client();
    if (!s3_client) {
      std::cerr << "renderer: FATAL — no S3 client available (check ini profile/creds)" << std::endl;
      return EXIT_FAILURE;
    }

    // Normalize optional -k prefix to trailing slash (matches nnextractor).
    if (!computedKeyName.empty() && computedKeyName.back() != '/') {
      computedKeyName += '/';
    }

    // should we look up the latest run?
    if (computedKeyName.empty()) {
      Aws::S3::Model::ListObjectsV2Request listFolders;
      listFolders.SetBucket(ConfigManager::getConfig().s3Bucket);
      listFolders.SetPrefix("autoc-");
      listFolders.SetDelimiter("/");

      bool isTruncated = false;
      do {
        auto outcome = s3_client->ListObjectsV2(listFolders);
        if (outcome.IsSuccess()) {
          const auto& result = outcome.GetResult();

          for (const auto& commonPrefix : result.GetCommonPrefixes()) {
            computedKeyName = commonPrefix.GetPrefix();
            break;
          }

          isTruncated = result.GetIsTruncated();
          if (isTruncated) {
            listFolders.SetContinuationToken(result.GetNextContinuationToken());
          }
        }
        else {
          std::cerr << "Error listing objects: " << outcome.GetError().GetMessage() << std::endl;
          break;
        }
      } while (isTruncated);
    }

    // ok for this run, look for the last generation
    Aws::S3::Model::ListObjectsV2Request listItem;
    listItem.SetBucket(ConfigManager::getConfig().s3Bucket);
    listItem.SetPrefix(computedKeyName + "gen");
    bool isTruncated = false;
    do {
      auto outcome = s3_client->ListObjectsV2(listItem);
      if (outcome.IsSuccess()) {
        // S3 returns objects in lexicographical order (gen9900, gen9901, gen9902...)
        // Due to reverse numbering (10000-gen), the FIRST object is the LATEST generation
        for (const auto& object : outcome.GetResult().GetContents()) {
          keyName = object.GetKey();
          break; // Take the first (latest) generation
        }

        // Check if the response is truncated
        isTruncated = outcome.GetResult().GetIsTruncated();
        if (isTruncated) {
          // Set the continuation token for the next request
          listItem.SetContinuationToken(outcome.GetResult().GetNextContinuationToken());
        }
      }
      else {
        std::cerr << "Error listing objects: " << outcome.GetError().GetMessage() << std::endl;
        break;
      }
    } while (isTruncated);

    // Fetch + deserialize initial generation BEFORE initializing VTK/OpenGL so a
    // local cache miss or schema error exits cleanly with code 1 without ever
    // creating a render window / GL context (and without needing DISPLAY).
    renderer.genNumber = extractGenNumber(keyName);
    if (keyName.empty() || renderer.genNumber < 0) {
      std::cerr << "renderer: FATAL — no generation dmp found under s3://"
                << ConfigManager::getConfig().s3Bucket << "/" << computedKeyName
                << std::endl;
      return EXIT_FAILURE;
    }

    std::string loadedKeyName;
    if (!renderer.loadGenerationData(renderer.genNumber, loadedKeyName)) {
      std::cerr << "renderer: FATAL — could not load generation "
                << renderer.genNumber
                << " (key " << keyName << "). Nothing to display; see the error above."
                << std::endl;
      return EXIT_FAILURE;
    }

    // Initial dmp loaded cleanly — now create the VTK window and render.
    renderer.initialize();
    renderer.populateGenerationScene(renderer.genNumber, loadedKeyName);
  } catch (const autoc::DmpCacheMissError& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  } catch (const std::exception& e) {
    std::cerr << "renderer: FATAL — " << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  
  // Print keyboard controls.
  // 040 T065a — kept in sync with CustomInteractorStyle::OnChar in renderer.h.
  // NOTE the one displaced binding: SPACE is now PLAY/PAUSE (the conventional
  // meaning); rapid-finish moved to F.
  std::cout << "\nKeyboard Controls:" << std::endl;
  std::cout << "  GENERATION" << std::endl;
  std::cout << "    n / p        Next / previous generation" << std::endl;
  std::cout << "    N / P        Newest / oldest generation" << std::endl;
  std::cout << "  PLAYBACK TRANSPORT" << std::endl;
  std::cout << "    SPACE        Play / pause  (was start/stop -- see F)" << std::endl;
  std::cout << "    . / ,        Step forward / back ONE tick" << std::endl;
  std::cout << "    > / <        Step +/- 10 ticks" << std::endl;
  std::cout << "    Home / End   Jump to start / end" << std::endl;
  std::cout << "    ] / [        Jump to next / previous PERCEPTION EVENT" << std::endl;
  std::cout << "                 (lock-state change: acquire, confirm, dropout," << std::endl;
  std::cout << "                  relock, coast expiry -- or a hull strike)" << std::endl;
  std::cout << "    F            Rapid-finish: stop and show the whole scene" << std::endl;
  std::cout << "  VIEW" << std::endl;
  std::cout << "    f            Focus camera on current arena" << std::endl;
  std::cout << "    Arrow keys   Move focus between arenas" << std::endl;
  std::cout << "    d            Toggle tracker detail overlays" << std::endl;
  std::cout << "                 (FOV pyramid + wingtip beacon trails)" << std::endl;
  std::cout << "    q / e        Quit  (both are VTK built-ins)" << std::endl;
  std::cout << "\n  Stepping is what makes the acquisition model readable: a warm"
            << std::endl;
  std::cout << "  relock is 154 ms (3 ticks) and a cold acquire 308 ms (6), so at"
            << std::endl;
  std::cout << "  realtime both are just \"it blinked\". The HUD clock shows"
            << std::endl;
  std::cout << "  <seconds> t<tick>, with || while paused." << std::endl;
  if (renderer.inXiaoMode && !renderer.testSpans.empty()) {
    std::cout << "  t - Next test segment" << std::endl;
    std::cout << "  r - Previous test segment" << std::endl;
    std::cout << "  a - Show all flight (with test highlights)" << std::endl;
  }
  std::cout << "  q - Quit" << std::endl;

  // kick it off
  renderer.renderWindowInteractor->Start();

  return 0;
}

// INAV blackbox CSV playback path removed 2026-04-20 (T203). See
// sensor_self_check_lib.py for historical flight analysis; use xiao log
// (-x) for in-repo visualization.

// Method to update blackbox rendering based on current test selection
void updateBlackboxForCurrentTest() {
  extern Renderer renderer;

  if (!renderer.inXiaoMode || fullBlackboxAircraftStates.empty()) {
    return;
  }
  
  // Always update the blackbox data, even if renderer isn't fully initialized yet
  // The safety check for renderWindow is only needed for text display updates
  
  if (renderer.showingFullFlight) {
    // All-flight mode: data was already set up by showAllFlight() with translated positions
    // Just return to preserve the position translations
    return;
  }

  if (renderer.testSpans.empty()) {
    // No test spans - use all data
    blackboxAircraftStates = fullBlackboxAircraftStates;
    // Keep all vec data
    // (craftToTargetVectors already has all data)
  } else if (renderer.currentTestIndex >= 0 && renderer.currentTestIndex < renderer.testSpans.size()) {
    // Show only the selected test span
    const TestSpan& span = renderer.testSpans[renderer.currentTestIndex];

    // Update vec data for current span
    craftToTargetVectors = span.vecPoints;
    blackboxAircraftStates.clear();

    size_t startIdx = std::min(span.startIndex, fullBlackboxAircraftStates.size());
    size_t endIdx = std::min(span.endIndex + 1, fullBlackboxAircraftStates.size());

    // Ensure we have valid indices
    if (startIdx < endIdx && startIdx < fullBlackboxAircraftStates.size()) {
      // For xiao mode, use virtual positions (pos field) directly without additional offsetting
      // For decode mode, calculate offset to align test start with path origin
      bool useVirtualPositions = renderer.inXiaoMode && !xiaoVirtualPositions.empty() &&
                                  xiaoVirtualPositions.size() == fullBlackboxAircraftStates.size();

      vec3 positionOffset(0.0f, 0.0f, 0.0f);
      if (!useVirtualPositions) {
        // Decode mode: calculate offset to align test start with path origin
        vec3 testStartPosition = fullBlackboxAircraftStates[startIdx].getPosition();
        vec3 pathOrigin(0.0f, 0.0f, 0.0f); // Path origin is at (0,0,0) for horizontal position

        positionOffset[0] = pathOrigin[0] - testStartPosition[0]; // North offset
        positionOffset[1] = pathOrigin[1] - testStartPosition[1]; // East offset
        positionOffset[2] = SIM_INITIAL_ALTITUDE - testStartPosition[2]; // Offset Z to SIM_INITIAL_ALTITUDE
      }

      // Get the first state's timestamp to normalize all span timestamps to start from 0 (time since arm)
      unsigned long spanBaseTime = fullBlackboxAircraftStates[startIdx].getSimTimeMsec();

      for (size_t i = startIdx; i < endIdx; i++) {
        AircraftState offsetState = fullBlackboxAircraftStates[i];

        if (useVirtualPositions) {
          // Xiao mode: use virtual position (pos field is origin-relative)
          // Apply Z offset to align with simulation path convention (SIM_INITIAL_ALTITUDE = -25m)
          vec3 virtualPos = xiaoVirtualPositions[i];
          virtualPos[2] = virtualPos[2] + SIM_INITIAL_ALTITUDE;  // Offset Z to match path altitude
          offsetState.setPosition(virtualPos);
        } else {
          // Decode mode: apply calculated offset
          vec3 originalPosition = offsetState.getPosition();
          vec3 offsetPosition = originalPosition + positionOffset;
          offsetState.setPosition(offsetPosition);
        }

        // Normalize timestamp to start from 0 (time since arm/span start)
        unsigned long normalizedTime = offsetState.getSimTimeMsec() - spanBaseTime;
        offsetState.setSimTimeMsec(normalizedTime);

        // Keep original attitude (yaw, pitch, roll) - no attitude offset needed
        blackboxAircraftStates.push_back(offsetState);
      }
      
      std::cout << "Showing test " << (renderer.currentTestIndex + 1) << ": " 
                << blackboxAircraftStates.size() << " states (indices " 
                << startIdx << "-" << (endIdx-1) << ") with position offset ("
                << positionOffset[0] << ", " << positionOffset[1] << ", " << positionOffset[2] << ")" << std::endl;
    } else {
      std::cerr << "Invalid test span indices: " << startIdx << "-" << endIdx << std::endl;
      // Fallback to full flight
      blackboxAircraftStates = fullBlackboxAircraftStates;
      renderer.showingFullFlight = true;
    }
  }
  
  // Update text display (only if renderer is initialized)
  if (renderer.renderWindow) {
    renderer.updateTextDisplay(renderer.currentGeneration, renderer.currentFitness);
  }
}


// Parse xiao log file
bool parseXiaoData(const std::string& xiaoLogPath) {
  std::ifstream file(xiaoLogPath);
  if (!file.is_open()) {
    std::cerr << "Failed to open xiao log file: " << xiaoLogPath << std::endl;
    return false;
  }

  blackboxPoints.clear();
  blackboxNormals.clear();
  blackboxAircraftStates.clear();
  fullBlackboxAircraftStates.clear();
  xiaoLines.clear();
  craftToTargetVectors.clear();
  xiaoVirtualPositions.clear();
  navStateLineToStateIndex.clear();

  // Regex patterns for xiao log parsing
  // Format: #<seqnum> <xiao_ms> <inav_ms> <level> Nav State/NN Control/Nav Control/NN ...
  std::regex timestampRe(R"(^#\d+\s+(\d+)\s+(\d+)\s+\w)");  // Capture xiao_ms (2nd) and inav_ms (3rd)
  std::regex controlEnableRe(R"(NN Control: Switch enabled - origin NED=\[([-0-9\.]+),\s*([-0-9\.]+),\s*([-0-9\.]+)\])");
  std::regex controlDisableRe(R"(Nav Control:.*(disabled|Autoc disabled|path complete))");
  std::regex stateRe(R"(Nav State:.*pos_raw=\[([-0-9\.]+),([-0-9\.]+),([-0-9\.]+)\].*pos=\[([-0-9\.]+),([-0-9\.]+),([-0-9\.]+)\].*vel=\[([-0-9\.]+),([-0-9\.]+),([-0-9\.]+)\].*quat=\[([-0-9\.]+),([-0-9\.]+),([-0-9\.]+),([-0-9\.]+)\])");
  std::regex autocFlagRe(R"(autoc=(Y|N))");
  std::regex pathRe(R"(path=(\d+))");  // Capture path index from Nav State line
  // NN line (023+ direction-cosine topology, typed groups):
  //   NN: idx=N tX=[6f] tY=[6f] tZ=[6f] d=[6f] cr=f q=[4f] as=f g=[3f] out=[3f] rc=[i,i,i]
  // Captures: 1=idx, 2=tX, 3=tY, 4=tZ, 5=d, 6=cr, 7=q, 8=as, 9=g, 10=out, 11-13=rc
  // Format produced by xiao/src/msplink.cpp msplinkUpdate().
  std::regex nnRe(R"(NN: idx=(\d+) tX=\[([^\]]+)\] tY=\[([^\]]+)\] tZ=\[([^\]]+)\] d=\[([^\]]+)\] cr=([-0-9.eE+]+) q=\[([^\]]+)\] as=([-0-9.eE+]+) g=\[([^\]]+)\] out=\[([^\]]+)\] rc=\[(\d+),(\d+),(\d+)\])");
  std::regex rabbitRe(R"(rabbit=\[([-0-9\.]+),([-0-9\.]+),([-0-9\.]+)\])");

  std::string line;
  bool inSpan = false;
  unsigned long spanStartTimeMs = 0;
  unsigned long flightStartTimeMs = 0;  // First Nav State time for full flight timing
  bool flightStartSet = false;
  vec3 currentOrigin(0.0f, 0.0f, 0.0f);
  std::vector<TimestampedVec> currentVecPoints;
  std::smatch matches;

  // Track latest Nav State position/quat for reconstructing rabbit from NN inputs
  vec3 latestPos(0.0f, 0.0f, 0.0f);
  quat latestQuat(1.0f, 0.0f, 0.0f, 0.0f);

  // Clear and prepare to collect span data
  xiaoSpanData.clear();
  SpanData currentSpanData;

  // Map to store vec vectors per state index for later rendering
  std::map<size_t, vec3> stateVecMap;

  size_t currentStateIdx = 0;
  std::map<unsigned long, vec3> timestampVecMap;  // Map timestamp to vec for later association
  std::map<unsigned long, scalar> timestampRelVelMap;  // Map timestamp to relvel

  // Store RC commands by timestamp
  struct RCCommand {
    scalar roll;    // microseconds 1000-2000
    scalar pitch;   // microseconds 1000-2000
    scalar throttle; // microseconds 1000-2000
  };
  std::map<unsigned long, RCCommand> timestampRCMap;

  // FIRST PASS: Collect all RC commands
  while (std::getline(file, line)) {
    xiaoLines.push_back(line);

    // Extract INAV timestamp
    unsigned long inavMs = 0;
    std::smatch tsMatch;
    if (std::regex_search(line, tsMatch, timestampRe)) {
      inavMs = std::stoul(tsMatch[2].str());
    }

    // Parse NN line for RC commands (replaces old GP Output)
    if (std::regex_search(line, matches, nnRe)) {
      RCCommand rc;
      rc.roll = std::stof(matches[11].str());
      rc.pitch = std::stof(matches[12].str());
      rc.throttle = std::stof(matches[13].str());
      timestampRCMap[inavMs] = rc;
    }
  }

  // SECOND PASS: Process all state data with RC commands available
  for (const std::string& line : xiaoLines) {

    // Extract timestamps from line
    unsigned long xiaoMs = 0;
    unsigned long inavMs = 0;
    std::smatch tsMatch;
    if (std::regex_search(line, tsMatch, timestampRe)) {
      xiaoMs = std::stoul(tsMatch[1].str());
      inavMs = std::stoul(tsMatch[2].str());
    }

    // Check for control enable (span start)
    if (std::regex_search(line, matches, controlEnableRe)) {
      // Save previous span before starting new one
      if (inSpan && !currentSpanData.vecs.empty()) {
        currentSpanData.endStateIdx = currentStateIdx > 0 ? currentStateIdx - 1 : 0;
        xiaoSpanData.push_back(currentSpanData);
      }

      scalar origin_n = std::stof(matches[1].str());
      scalar origin_e = std::stof(matches[2].str());
      scalar origin_d = std::stof(matches[3].str());
      currentOrigin = vec3(origin_n, origin_e, origin_d);
      inSpan = true;
      spanStartTimeMs = xiaoMs;  // Record span start time (still use xiao for relative time)
      // Start new span tracking
      currentSpanData.origin = currentOrigin;
      currentSpanData.vecs.clear();
      currentSpanData.rabbitPoints.clear();
      currentSpanData.rabbitTimesMs.clear();
      currentSpanData.directRabbitPoints.clear();
      currentSpanData.startStateIdx = currentStateIdx;
      currentSpanData.pathIndex = -1;  // Reset path index for new span
      continue;
    }

    // Check for control disable (span end) — only process if currently in a span
    // Guard against double-match: xiao logs "Switch disabled" then "Autoc disabled"
    // on consecutive lines, both matching controlDisableRe
    if (inSpan && std::regex_search(line, matches, controlDisableRe)) {
      inSpan = false;
      // Save span data
      currentSpanData.endStateIdx = currentStateIdx - 1;
      if (!currentSpanData.vecs.empty()) {
        xiaoSpanData.push_back(currentSpanData);
      }
      continue;
    }

    // Parse NN line - reconstruct rabbit position from body-frame direction cosines + distance
    if (inSpan && std::regex_search(line, matches, nnRe)) {
      // Fill NNInputs from the typed capture groups (tX, tY, tZ, d, cr, q, as, g).
      // Using typed fields (not flat indexing) makes this site a real consumer of
      // include/autoc/nn/nn_inputs.h — future renames/reorders fail at compile
      // time rather than silently producing wrong reconstructions.
      auto parseFloatList = [](const std::string& s, float* dst, int n) {
        std::istringstream iss(s);
        std::string tok;
        int i = 0;
        while (i < n && std::getline(iss, tok, ',')) {
          dst[i++] = std::stof(tok);
        }
        return i == n;
      };

      NNInputs nn{};
      bool okInputs =
          parseFloatList(matches[2].str(), nn.target_x, 6) &&
          parseFloatList(matches[3].str(), nn.target_y, 6) &&
          parseFloatList(matches[4].str(), nn.target_z, 6) &&
          parseFloatList(matches[5].str(), nn.dist,     6);
      if (okInputs) {
        nn.closing_rate = std::stof(matches[6].str());
        float qwxyz[4] = {0,0,0,0};
        parseFloatList(matches[7].str(), qwxyz, 4);
        // 041 P2-1 — craft state moved into the shared CraftCommonInputs
        // sub-struct, so it is `nn.common.*` in both modes now.
        nn.common.quat_w = qwxyz[0]; nn.common.quat_x = qwxyz[1];
        nn.common.quat_y = qwxyz[2]; nn.common.quat_z = qwxyz[3];
        nn.common.airspeed = std::stof(matches[8].str());
        float gpqr[3] = {0,0,0};
        parseFloatList(matches[9].str(), gpqr, 3);
        nn.common.gyro_p = gpqr[0]; nn.common.gyro_q = gpqr[1]; nn.common.gyro_r = gpqr[2];

        // 045 F-14: NN slots carry post-scale NN units (AIRSPEED = m/s / kCruiseSpeed_mps,
        // DIST = m / kTargetDistScale_m, CLOSING_RATE = m/s / kClosingRateScale_mps).
        // Populate dRelVel from AIRSPEED * kCruiseSpeed_mps rather than |closing_rate|.
        const scalar airspeedMps = xiaoAirspeedToMps(nn.common.airspeed);
        const scalar closingRateMps = xiaoClosingRateToMps(nn.closing_rate);
        (void)closingRateMps;
        if (airspeedMps > static_cast<scalar>(0.01f)) {
          timestampRelVelMap[inavMs] = airspeedMps;
        }

        // First-principles reconstruction, matching src/nn/evaluator.cc:
        //   craftToTarget_world = rabbit_world - aircraft_world           (NED, metres)
        //   target_local_body   = orientation.inverse() * craftToTarget   (body-frame FRD)
        //   dir_body            = target_local_body / ||target_local_body||
        // Invert: dir_body * dist → body-frame vector, rotate body→world with
        // orientation (q_body_to_world), add aircraft position.
        //
        // Body frame: aerospace FRD (+X fwd, +Y right wing, +Z down).
        // World frame: NED (+X North, +Y East, +Z Down).
        // "Now" slot is history index 5 (HIST_PAST = {5,4,3,2,1,0} in evaluator.cc, 029 US1 past-only).
        constexpr int NOW = 5;
        scalar tx   = nn.target_x[NOW];
        scalar ty   = nn.target_y[NOW];
        scalar tz   = nn.target_z[NOW];
        scalar dist = xiaoDistToMeters(nn.dist[NOW]);
        scalar qw = nn.common.quat_w, qx = nn.common.quat_x,
               qy = nn.common.quat_y, qz = nn.common.quat_z;

        if (dist > 0.01f) {
          // Body-frame craft→target vector (direction cosine * distance).
          scalar tl_x = tx * dist;
          scalar tl_y = ty * dist;
          scalar tl_z = tz * dist;

          // Rotate body→world: v' = q * v * q_conj (Rodrigues expansion).
          scalar cx = 2.0f * (qy * tl_z - qz * tl_y);
          scalar cy = 2.0f * (qz * tl_x - qx * tl_z);
          scalar cz = 2.0f * (qx * tl_y - qy * tl_x);
          scalar wx = tl_x + qw * cx + (qy * cz - qz * cy);
          scalar wy = tl_y + qw * cy + (qz * cx - qx * cz);
          scalar wz = tl_z + qw * cz + (qx * cy - qy * cx);

          // craftToTarget in world frame = (wx, wy, wz)
          // rabbit_world = aircraft_virtual_pos + craftToTarget
          // Use latestPos (virtual/relative pos from last Nav State)
          vec3 rabbitPos(latestPos[0] + wx, latestPos[1] + wy, latestPos[2] + wz);
          rabbitPos[2] = rabbitPos[2] + SIM_INITIAL_ALTITUDE;
          currentSpanData.rabbitPoints.push_back(rabbitPos);
          // Track rabbit timestamp relative to span start — matches the
          // normalization that AircraftState::getSimTimeMsec gets in
          // updateBlackboxForCurrentTest (line ~1645). Used for
          // time-based state↔rabbit pairing in the blue-delta-line
          // rendering, which is robust to the 0.01m coincident-point
          // state filter at line ~1955.
          currentSpanData.rabbitTimesMs.push_back(
              static_cast<unsigned long>(xiaoMs - spanStartTimeMs));

          // Vec direction for error arrows
          vec3 vecDir(wx, wy, wz);
          unsigned long relativeTimeUs = (xiaoMs - spanStartTimeMs) * 1000;
          TimestampedVec timestampedVec(vecDir, relativeTimeUs);
          currentVecPoints.push_back(timestampedVec);
          currentSpanData.vecs.push_back(timestampedVec);
          timestampVecMap[inavMs] = vecDir;
        }
      }

      // Parse direct rabbit position if present (rabbit=[x,y,z] appended to NN line)
      std::smatch rabbitMatch;
      if (std::regex_search(line, rabbitMatch, rabbitRe)) {
        scalar rx = std::stof(rabbitMatch[1].str());
        scalar ry = std::stof(rabbitMatch[2].str());
        scalar rz = std::stof(rabbitMatch[3].str());
        vec3 directRabbit(rx, ry, rz);
        directRabbit[2] = directRabbit[2] + SIM_INITIAL_ALTITUDE;
        currentSpanData.directRabbitPoints.push_back(directRabbit);
      }
    }


    // Parse Nav State (position and attitude) - for ALL lines to capture full flight
    if (std::regex_search(line, matches, stateRe)) {
      // Track flight start time for full flight timing
      if (!flightStartSet) {
        flightStartTimeMs = xiaoMs;
        flightStartSet = true;
      }

      // Check autoc flag
      std::smatch autocMatch;
      std::string autocFlag = "N";
      if (std::regex_search(line, autocMatch, autocFlagRe)) {
        autocFlag = autocMatch[1].str();
      }

      // Capture path index if present and not yet set for this span
      std::smatch pathMatch;
      if (inSpan && currentSpanData.pathIndex < 0 && std::regex_search(line, pathMatch, pathRe)) {
        currentSpanData.pathIndex = std::stoi(pathMatch[1].str());
      }

      // Extract positions
      scalar pos_raw_n = std::stof(matches[1].str());
      scalar pos_raw_e = std::stof(matches[2].str());
      scalar pos_raw_d = std::stof(matches[3].str());
      scalar pos_n = std::stof(matches[4].str());
      scalar pos_e = std::stof(matches[5].str());
      scalar pos_d = std::stof(matches[6].str());

      // Extract velocities
      scalar vel_n = std::stof(matches[7].str());
      scalar vel_e = std::stof(matches[8].str());
      scalar vel_d = std::stof(matches[9].str());

      // Extract quaternion (earth->body in xiao logs)
      scalar qw = std::stof(matches[10].str());
      scalar qx = std::stof(matches[11].str());
      scalar qy = std::stof(matches[12].str());
      scalar qz = std::stof(matches[13].str());

      quat earthToBody(qw, qx, qy, qz);
      earthToBody.normalize();

      // Use pos_raw (raw NED coordinates) for 'a' all flight display
      // Store pos (virtual coordinates) separately for individual test span display
      // In xiao logs, D is already in meters with negative = up, same as VTK convention
      vec3 position(pos_raw_n, pos_raw_e, pos_raw_d);  // Raw position (for 'a' all mode)
      vec3 virtualPosition(pos_n, pos_e, pos_d);        // Virtual position (for individual span mode)

      // Track latest virtual position for rabbit reconstruction from NN inputs
      latestPos = virtualPosition;

      // Filter out coincident points, but track mapping for span extraction
      bool addState = blackboxPoints.empty() || (position - blackboxPoints.back()).norm() > static_cast<scalar>(0.01f);

      // Record mapping from Nav State line number to actual state index
      // If filtered out, use SIZE_MAX to indicate no state was created
      navStateLineToStateIndex.push_back(addState ? fullBlackboxAircraftStates.size() : SIZE_MAX);

      if (addState) {
        blackboxPoints.push_back(position);
        xiaoVirtualPositions.push_back(virtualPosition);

        // Calculate velocity vector
        vec3 velocity_vector(vel_n, vel_e, vel_d);

        // Use relVel from NN line if available, otherwise compute from velocity vector
        scalar speed = velocity_vector.norm();
        if (timestampRelVelMap.find(inavMs) != timestampRelVelMap.end()) {
          speed = timestampRelVelMap[inavMs];
        }

        // Calculate absolute time in microseconds (relative to flight start)
        // Always use flightStartTimeMs so fullBlackboxAircraftStates has continuous timeline
        // Single-span mode normalization is handled by updateBlackboxForCurrentTest()
        unsigned long absoluteTimeUs = (xiaoMs - flightStartTimeMs) * 1000;  // Convert ms to us

        // Get RC commands from INAV timestamp if available
        scalar pitchCmd = 0.0f;
        scalar rollCmd = 0.0f;
        scalar throttleCmd = 0.0f;

        if (timestampRCMap.find(inavMs) != timestampRCMap.end()) {
          const RCCommand& rc = timestampRCMap[inavMs];
          // 045 F-14: Convert from microseconds (1000-2000) to normalized (-1 to +1).
          // Xiao encodes pitch inverted (1500 - pitch*500), so pitch is negated on decode.
          rollCmd = xiaoRcToRollCmd(rc.roll);
          pitchCmd = xiaoRcToPitchCmd(rc.pitch);
          throttleCmd = xiaoRcToThrottleCmd(rc.throttle);
        }

        // Create AircraftState with absolute timestamp and RC commands
        AircraftState state(
          static_cast<int>(blackboxAircraftStates.size()),
          speed,
          velocity_vector,
          earthToBody,
          position,
          pitchCmd,
          rollCmd,
          throttleCmd,
          absoluteTimeUs
        );

        // Store vec vector for this state if available (match by INAV timestamp)
        if (timestampVecMap.find(inavMs) != timestampVecMap.end()) {
          stateVecMap[blackboxAircraftStates.size()] = timestampVecMap[inavMs];
        }

        blackboxAircraftStates.push_back(state);
        fullBlackboxAircraftStates.push_back(state);
        currentStateIdx++;  // Track state count for xiaoSpanData indices
      }
    }
  }

  file.close();

  // Save any unclosed span at end of file
  if (inSpan && !currentSpanData.vecs.empty()) {
    currentSpanData.endStateIdx = currentStateIdx > 0 ? currentStateIdx - 1 : 0;
    xiaoSpanData.push_back(currentSpanData);
  }

  // Store vec vectors globally for rendering
  craftToTargetVectors = currentVecPoints;

  // Count non-zero vec entries for debugging
  size_t nonZeroVecs = 0;
  for (const auto& v : craftToTargetVectors) {
    if (v.vector.norm() > 0.01f) nonZeroVecs++;
  }

  std::cout << "Parsed xiao log: " << blackboxAircraftStates.size() << " states, "
            << craftToTargetVectors.size() << " total vecs, "
            << nonZeroVecs << " non-zero vecs, "
            << xiaoSpanData.size() << " spans" << std::endl;


  return !blackboxAircraftStates.empty();
}

// 039 T032 — binary flight-log parse (-x with a downloaded flight_NNN.bin,
// 039 US3 / 047 T007 — parse binary flight log (v6..v9, BOTH M1 49-in and M2 70-in).
// Self-describing reader: parses FileHeader prefix to determine num_inputs /
// num_outputs / format_version and reads the scale table from the file, so
// M1 and M2 v9 logs decode seamlessly without external S3 lookups.
bool parseXiaoDataBinary(const std::string& xiaoLogPath) {
  std::ifstream file(xiaoLogPath, std::ios::binary);
  if (!file.is_open()) {
    std::cerr << "Failed to open xiao flight log: " << xiaoLogPath << std::endl;
    return false;
  }
  std::vector<uint8_t> blob((std::istreambuf_iterator<char>(file)),
                            std::istreambuf_iterator<char>());
  file.close();

  blackboxPoints.clear();
  blackboxNormals.clear();
  blackboxAircraftStates.clear();
  fullBlackboxAircraftStates.clear();
  xiaoLines.clear();
  craftToTargetVectors.clear();
  xiaoVirtualPositions.clear();
  navStateLineToStateIndex.clear();
  xiaoSpanData.clear();

  using namespace flightlog;

  bool haveHeader = false;
  uint8_t fmtVer = 0;
  uint16_t numInputs = 0;
  uint16_t numOutputs = 0;
  bool isM2Log = false;
  xiaoIsM2Log = false;
  std::vector<float> scales;
  int posBase = 0;
  int velBase = 0;
  int rabbitBase = 0;

  bool inSpan = false;
  unsigned long spanStartTimeMs = 0;
  unsigned long flightStartTimeMs = 0;
  bool flightStartSet = false;
  vec3 currentOrigin(0.0f, 0.0f, 0.0f);
  SpanData currentSpanData;
  std::vector<TimestampedVec> allVecPoints;
  size_t currentStateIdx = 0;
  size_t tickCount = 0;

  auto closeSpan = [&]() {
    if (inSpan) {
      currentSpanData.endStateIdx = currentStateIdx > 0 ? currentStateIdx - 1 : 0;
      if (!currentSpanData.vecs.empty() || !currentSpanData.directRabbitPoints.empty()) {
        xiaoSpanData.push_back(currentSpanData);
      }
      inSpan = false;
    }
  };

  auto readLE = [&](size_t off, void* dst, size_t n) -> bool {
    if (off + n > blob.size()) return false;
    memcpy(dst, blob.data() + off, n);
    return true;
  };

  size_t pos = 0;
  while (pos < blob.size()) {
    while (pos < blob.size() && blob[pos] == kPad) pos++;
    if (pos >= blob.size()) break;
    const uint8_t type = blob[pos];

    if (type == kFileHeader) {
      // Fixed v6..v9 prefix: type(1) + magic(4) + ver(1) + num_in(2) + num_out(2) + lay_ver(2) + lay_sig(8) = 20 B
      constexpr size_t kPrefixBytes = 20;
      if (pos + kPrefixBytes > blob.size()) {
        std::cerr << "flight log: truncated FileHeader prefix at offset " << pos << std::endl;
        return false;
      }
      uint32_t magic = 0;
      uint16_t layVer = 0;
      uint64_t laySig = 0;
      readLE(pos + 1, &magic, 4);
      fmtVer = blob[pos + 5];
      readLE(pos + 6, &numInputs, 2);
      readLE(pos + 8, &numOutputs, 2);
      readLE(pos + 10, &layVer, 2);
      readLE(pos + 12, &laySig, 8);

      if (magic != kMagic) {
        std::cerr << "flight log: bad magic — not a flight log" << std::endl;
        return false;
      }
      if (fmtVer < kMinSupportedVersion || fmtVer > kFormatVersion) {
        std::cerr << "flight log: format_version " << (int)fmtVer
                  << " unsupported (renderer reads v" << (int)kMinSupportedVersion
                  << "-v" << (int)kFormatVersion << ")" << std::endl;
        return false;
      }
      if (numOutputs != 3 || layVer != kNNHistoryLayoutVersion) {
        std::cerr << "flight log: unsupported outputs=" << numOutputs
                  << " or layout_version=" << layVer << std::endl;
        return false;
      }
      if (numInputs == NN_INPUT_COUNT && laySig == kNNInputLayoutSignature) {
        isM2Log = false;
      } else if (numInputs == TRACKER_NN_INPUT_COUNT && laySig == kTrackerInputLayoutSignature) {
        isM2Log = true;
      } else {
        std::cerr << "flight log: input layout mismatch (num_inputs=" << numInputs
                  << " sig=0x" << std::hex << laySig << std::dec << ")" << std::endl;
        return false;
      }
      xiaoIsM2Log = isM2Log;

      const int numScaled = static_cast<int>(numInputs) + static_cast<int>(numOutputs) + 10;
      const size_t namesOff = pos + kPrefixBytes;
      const size_t namesBytes = static_cast<size_t>(numInputs) * kNNSlotNameLen;
      // After names: firmware_id(8) + weight_id(8) + program(96) + tick_ms(2) + cone(24) = 138 B
      const size_t scalesOff = namesOff + namesBytes + 8 + 8 + 96 + 2 + 24;
      const size_t scalesBytes = static_cast<size_t>(numScaled) * sizeof(float);
      const size_t totalHeaderBytes = (scalesOff - pos) + scalesBytes + 4;
      if (pos + totalHeaderBytes > blob.size()) {
        std::cerr << "flight log: truncated FileHeader body at offset " << pos << std::endl;
        return false;
      }

      // Verify name-table FNV-1a signature matches laySig
      uint64_t calcSig = 0xcbf29ce484222325ull;
      for (uint16_t i = 0; i < numInputs; ++i) {
        const char* nm = reinterpret_cast<const char*>(blob.data() + namesOff + i * kNNSlotNameLen);
        for (size_t k = 0; k < kNNSlotNameLen && nm[k] != '\0'; ++k) {
          calcSig ^= static_cast<uint8_t>(nm[k]);
          calcSig *= 0x100000001b3ull;
        }
        calcSig *= 0x100000001b3ull;
      }
      const uint32_t lv32 = layVer;
      for (int b = 0; b < 4; ++b) {
        calcSig ^= static_cast<uint8_t>((lv32 >> (8 * b)) & 0xFFu);
        calcSig *= 0x100000001b3ull;
      }
      if (calcSig != laySig) {
        std::cerr << "flight log: header name-table signature mismatch" << std::endl;
        return false;
      }

      scales.resize(numScaled);
      readLE(scalesOff, scales.data(), scalesBytes);
      uint32_t fileCrc = 0;
      readLE(scalesOff + scalesBytes, &fileCrc, 4);
      if (crc32(scales.data(), scalesBytes) != fileCrc) {
        std::cerr << "flight log: scale_table_crc mismatch — refusing to decode" << std::endl;
        return false;
      }
      for (float sc : scales) {
        if (!(sc > 0.0f)) {
          std::cerr << "flight log: incomplete scale table (zero entry)" << std::endl;
          return false;
        }
      }
      posBase = static_cast<int>(numInputs) + static_cast<int>(numOutputs);
      velBase = posBase + 3;
      rabbitBase = velBase + 3;
      haveHeader = true;
      pos += totalHeaderBytes;
      continue;
    }

    if (!haveHeader) {
      std::cerr << "flight log: record type " << (int)type << " before FileHeader" << std::endl;
      return false;
    }

    if (type == kEngageHeader) {
      closeSpan();
      const size_t sz = (fmtVer <= 7) ? sizeof(EngageHeaderV7)
                       : (fmtVer == 8) ? sizeof(EngageHeaderV8)
                                       : sizeof(EngageHeader);
      if (pos + sz > blob.size()) {
        std::cerr << "flight log: truncated EngageHeader at offset " << pos << std::endl;
        return false;
      }
      currentSpanData = SpanData();
      currentSpanData.isM2 = isM2Log;
      if (fmtVer <= 7) {
        EngageHeaderV7 eh{};
        readLE(pos, &eh, sizeof(eh));
        currentOrigin = vec3(eh.origin_ned[0], eh.origin_ned[1], eh.origin_ned[2]);
        spanStartTimeMs = eh.engage_timestamp_ms;
        currentSpanData.pathIndex = eh.path_index;
      } else if (fmtVer == 8) {
        EngageHeaderV8 eh{};
        readLE(pos, &eh, sizeof(eh));
        currentOrigin = vec3(eh.origin_ned[0], eh.origin_ned[1], eh.origin_ned[2]);
        spanStartTimeMs = eh.engage_timestamp_ms;
        currentSpanData.pathIndex = eh.path_index;
      } else {
        EngageHeader eh{};
        readLE(pos, &eh, sizeof(eh));
        currentOrigin = vec3(eh.origin_ned[0], eh.origin_ned[1], eh.origin_ned[2]);
        spanStartTimeMs = eh.engage_timestamp_ms;
        currentSpanData.pathIndex = eh.path_index;
        currentSpanData.sourceScenarioIndex = eh.source_scenario_index;
      }
      currentSpanData.origin = currentOrigin;
      currentSpanData.startStateIdx = currentStateIdx;
      inSpan = true;
      pos += sz;
      continue;
    }

    if (type == kTick) {
      // Dynamic TickRecord layout:
      //   type(1) + ts(4) + counter(2) + inputs(2*numInputs) + outputs(2*numOutputs)
      //   + pos(6) + vel(6) + rabbit(6) + reset(1) + path(1) + rc_sent(6) + valid(1) + step_score(2)
      //   [+ v7: inav_ts_us(4) + status_flags(4)]
      //   [+ v9: target_quat(8)]
      const size_t baseSz = 1 + 4 + 2 + 2u * numInputs + 2u * numOutputs + 18 + 1 + 1 + 6 + 1 + 2;
      const size_t tickSz = baseSz + (fmtVer >= 7 ? 8u : 0u) + (fmtVer >= 9 ? 8u : 0u);
      if (pos + tickSz > blob.size()) {
        std::cerr << "flight log: truncated TickRecord at offset " << pos << std::endl;
        return false;
      }
      tickCount++;

      size_t p = pos + 1;
      uint32_t tickTimestampMs = 0;
      readLE(p, &tickTimestampMs, 4); p += 4;
      p += 2;  // tick_counter

      std::vector<float> in(numInputs);
      for (uint16_t i = 0; i < numInputs; ++i) {
        int16_t raw = 0;
        readLE(p, &raw, 2); p += 2;
        in[i] = decodeScaled(raw, scales[i]);
      }
      p += 2u * numOutputs;  // outputs (not needed for 3D trace)

      float posv[3], velv[3], rabbitv[3];
      for (int i = 0; i < 3; ++i) {
        int16_t raw = 0; readLE(p, &raw, 2); p += 2;
        posv[i] = decodeScaled(raw, scales[posBase + i]);
      }
      for (int i = 0; i < 3; ++i) {
        int16_t raw = 0; readLE(p, &raw, 2); p += 2;
        velv[i] = decodeScaled(raw, scales[velBase + i]);
      }
      for (int i = 0; i < 3; ++i) {
        int16_t raw = 0; readLE(p, &raw, 2); p += 2;
        rabbitv[i] = decodeScaled(raw, scales[rabbitBase + i]);
      }
      p += 2;  // recurrent_reset + path_index
      uint16_t rcSent[3] = {1500, 1500, 1500};
      readLE(p, rcSent, 6); p += 6;
      p += 3;  // state_valid + step_score
      uint32_t tickStatusFlags = 0;
      if (fmtVer >= 7) {
        p += 4;  // inav_timestamp_us
        readLE(p, &tickStatusFlags, 4); p += 4;
      }

      quat targetQuat(1.0f, 0.0f, 0.0f, 0.0f);
      if (fmtVer >= 9) {
        int16_t tqRaw[4] = {32767, 0, 0, 0};
        readLE(p, tqRaw, 8); p += 8;
        targetQuat = quat(decodeScaled(tqRaw[0], kScaleUnit),
                          decodeScaled(tqRaw[1], kScaleUnit),
                          decodeScaled(tqRaw[2], kScaleUnit),
                          decodeScaled(tqRaw[3], kScaleUnit));
        if (targetQuat.norm() > 0.0f) targetQuat.normalize();
      }
      pos += tickSz;

      if (!flightStartSet) {
        flightStartTimeMs = tickTimestampMs;
        flightStartSet = true;
      }

      vec3 virtualPosition(posv[0], posv[1], posv[2]);
      vec3 position = virtualPosition + currentOrigin;  // raw NED
      vec3 velocity_vector(velv[0], velv[1], velv[2]);

      const int qWIdx = isM2Log ? static_cast<int>(TrackerInput::QUAT_W) : static_cast<int>(PathgenInput::QUAT_W);
      const int airspeedIdx = isM2Log ? static_cast<int>(TrackerInput::AIRSPEED) : static_cast<int>(PathgenInput::AIRSPEED);
      quat earthToBody(in[qWIdx], in[qWIdx + 1], in[qWIdx + 2], in[qWIdx + 3]);
      if (earthToBody.norm() > 0.0f) earthToBody.normalize();

      if (inSpan) {
        vec3 directRabbit(rabbitv[0], rabbitv[1], rabbitv[2]);
        directRabbit[2] = directRabbit[2] + SIM_INITIAL_ALTITUDE;
        currentSpanData.directRabbitPoints.push_back(directRabbit);
        currentSpanData.targetQuats.push_back(targetQuat);

        if (isM2Log) {
          // 047 T007: self-contained M2 virtual-target trace from TickRecord.rabbit + target_quat
          currentSpanData.rabbitPoints.push_back(directRabbit);
          currentSpanData.rabbitTimesMs.push_back(
              static_cast<unsigned long>(tickTimestampMs - spanStartTimeMs));
          vec3 world = vec3(rabbitv[0], rabbitv[1], rabbitv[2]) - virtualPosition;
          TimestampedVec tv(world, (unsigned long)(tickTimestampMs - spanStartTimeMs) * 1000UL);
          currentSpanData.vecs.push_back(tv);
          allVecPoints.push_back(tv);

          // Synthesize per-tick CameraViewSample from logged NN beacon inputs +
          // active tracker camera config (xiaoblesense_m2_sim runs PERFECT mode
          // with identity mount_orientation_body).
          CameraViewSample cv{};
          const auto& cfg = ConfigManager::getConfig();
          const vec3 mountOffset(static_cast<scalar>(cfg.cameraMountOffsetX),
                                 static_cast<scalar>(cfg.cameraMountOffsetY),
                                 static_cast<scalar>(cfg.cameraMountOffsetZ));
          vec3 chasePosShifted = virtualPosition;
          chasePosShifted[2] += SIM_INITIAL_ALTITUDE;
          cv.camera_pose_world_pos = chasePosShifted + earthToBody * mountOffset;
          cv.camera_pose_world_orient = earthToBody;
          cv.camera_fov_h_deg = static_cast<float>(cfg.cameraPixelsH * cfg.cameraDegPerPixel);
          cv.camera_fov_v_deg = static_cast<float>(cfg.cameraPixelsV * cfg.cameraDegPerPixel);

          cv.beacon_left.bearing_x_rad = in[static_cast<int>(TrackerInput::BEACON_L_X_NOW)];
          cv.beacon_left.bearing_y_rad = in[static_cast<int>(TrackerInput::BEACON_L_Y_NOW)];
          cv.beacon_left.cep = in[static_cast<int>(TrackerInput::BEACON_L_CEP_NOW)];
          cv.beacon_left.lock_state =
              (cv.beacon_left.cep < autoc::eval::kCepSentinelThreshold) ? 2 : 0;
          cv.beacon_left.raw_margin = 0.0f;

          cv.beacon_right.bearing_x_rad = in[static_cast<int>(TrackerInput::BEACON_R_X_NOW)];
          cv.beacon_right.bearing_y_rad = in[static_cast<int>(TrackerInput::BEACON_R_Y_NOW)];
          cv.beacon_right.cep = in[static_cast<int>(TrackerInput::BEACON_R_CEP_NOW)];
          cv.beacon_right.lock_state =
              (cv.beacon_right.cep < autoc::eval::kCepSentinelThreshold) ? 2 : 0;
          cv.beacon_right.raw_margin = 0.0f;

          currentSpanData.cameraViews.push_back(cv);
          currentSpanData.chaseQuats.push_back(earthToBody);
          currentSpanData.virtualHullContacts.push_back(
              (tickStatusFlags & kStatusVirtualHullContact) != 0);
        } else {
          scalar tx = in[static_cast<int>(PathgenInput::TARGET_X_NOW)];
          scalar ty = in[static_cast<int>(PathgenInput::TARGET_Y_NOW)];
          scalar tz = in[static_cast<int>(PathgenInput::TARGET_Z_NOW)];
          scalar dist = xiaoDistToMeters(in[static_cast<int>(PathgenInput::DIST_NOW)]);
          if (dist > 0.01f) {
            vec3 body(tx * dist, ty * dist, tz * dist);
            vec3 world = earthToBody * body;
            vec3 rabbitPos = virtualPosition + world;
            rabbitPos[2] = rabbitPos[2] + SIM_INITIAL_ALTITUDE;
            currentSpanData.rabbitPoints.push_back(rabbitPos);
            currentSpanData.rabbitTimesMs.push_back(
                static_cast<unsigned long>(tickTimestampMs - spanStartTimeMs));
            TimestampedVec tv(world,
                              (unsigned long)(tickTimestampMs - spanStartTimeMs) * 1000UL);
            currentSpanData.vecs.push_back(tv);
            allVecPoints.push_back(tv);
          }
        }
      }

      bool addState = blackboxPoints.empty() ||
                      (position - blackboxPoints.back()).norm() > static_cast<scalar>(0.01f);
      navStateLineToStateIndex.push_back(addState ? fullBlackboxAircraftStates.size()
                                                  : SIZE_MAX);
      if (addState) {
        blackboxPoints.push_back(position);
        xiaoVirtualPositions.push_back(virtualPosition);

        scalar speed = xiaoAirspeedToMps(in[airspeedIdx]);
        if (speed < 0.01f) speed = velocity_vector.norm();

        scalar rollCmd = xiaoRcToRollCmd(rcSent[0]);
        scalar pitchCmd = xiaoRcToPitchCmd(rcSent[1]);
        scalar throttleCmd = xiaoRcToThrottleCmd(rcSent[2]);

        unsigned long absoluteTimeUs =
            (unsigned long)(tickTimestampMs - flightStartTimeMs) * 1000UL;

        AircraftState state(
            static_cast<int>(blackboxAircraftStates.size()),
            speed, velocity_vector, earthToBody, position,
            pitchCmd, rollCmd, throttleCmd, absoluteTimeUs);
        blackboxAircraftStates.push_back(state);
        fullBlackboxAircraftStates.push_back(state);
        currentStateIdx++;
      }
      continue;
    }

    if (type == kEvent) {
      if (pos + sizeof(EventRecord) > blob.size()) {
        std::cerr << "flight log: truncated EventRecord at offset " << pos << std::endl;
        return false;
      }
      EventRecord ev{};
      readLE(pos, &ev, sizeof(ev));
      if (ev.code == kEventDisengage) closeSpan();
      pos += sizeof(EventRecord);
      continue;
    }

    if (type == kSpanSummary) {
      if (pos + sizeof(SpanSummary) > blob.size()) {
        std::cerr << "flight log: truncated SpanSummary at offset " << pos << std::endl;
        return false;
      }
      closeSpan();
      pos += sizeof(SpanSummary);
      continue;
    }

    if (type == kFlightState) {
      if (pos + sizeof(FlightStateRecord) > blob.size()) {
        std::cerr << "flight log: truncated FlightStateRecord at offset " << pos << std::endl;
        return false;
      }
      FlightStateRecord fs{};
      readLE(pos, &fs, sizeof(fs));
      pos += sizeof(FlightStateRecord);

      if (!flightStartSet) {
        flightStartTimeMs = fs.timestamp_ms;
        flightStartSet = true;
      }
      vec3 position(decodeScaled(fs.pos_raw[0], scales[posBase]),
                    decodeScaled(fs.pos_raw[1], scales[posBase + 1]),
                    decodeScaled(fs.pos_raw[2], scales[posBase + 2]));
      vec3 velocity_vector(decodeScaled(fs.vel[0], scales[velBase]),
                           decodeScaled(fs.vel[1], scales[velBase + 1]),
                           decodeScaled(fs.vel[2], scales[velBase + 2]));
      quat earthToBody(decodeScaled(fs.quat[0], kScaleUnit),
                       decodeScaled(fs.quat[1], kScaleUnit),
                       decodeScaled(fs.quat[2], kScaleUnit),
                       decodeScaled(fs.quat[3], kScaleUnit));
      if (earthToBody.norm() > 0.0f) earthToBody.normalize();

      bool addState = blackboxPoints.empty() ||
                      (position - blackboxPoints.back()).norm() > static_cast<scalar>(0.01f);
      navStateLineToStateIndex.push_back(addState ? fullBlackboxAircraftStates.size()
                                                  : SIZE_MAX);
      if (addState) {
        blackboxPoints.push_back(position);
        xiaoVirtualPositions.push_back(position);
        unsigned long absoluteTimeUs =
            (unsigned long)(fs.timestamp_ms - flightStartTimeMs) * 1000UL;
        AircraftState state(
            static_cast<int>(blackboxAircraftStates.size()),
            velocity_vector.norm(), velocity_vector, earthToBody, position,
            0.0f, 0.0f, 0.0f, absoluteTimeUs);
        blackboxAircraftStates.push_back(state);
        fullBlackboxAircraftStates.push_back(state);
        currentStateIdx++;
      }
      continue;
    }

    std::cerr << "flight log: unknown record type 0x" << std::hex << (int)type
              << std::dec << " at offset " << pos << std::endl;
    return false;
  }
  closeSpan();

  craftToTargetVectors = allVecPoints;

  std::cout << "Parsed binary flight log (" << (isM2Log ? "M2" : "M1")
            << " v" << (int)fmtVer << ", " << numInputs << "-in): "
            << blackboxAircraftStates.size() << " states ("
            << tickCount << " ticks), " << craftToTargetVectors.size() << " vecs, "
            << xiaoSpanData.size() << " spans" << std::endl;
  return !blackboxAircraftStates.empty();
}

// Load xiao log data — sniff for the binary flight-log magic ('AFL1' after
// the FileHeader type byte); fall back to the legacy text parser otherwise
// (old flights stay renderable).
bool loadXiaoData() {
  std::ifstream sniff(xiaoLogFile, std::ios::binary);
  uint8_t head[5] = {0};
  if (sniff.is_open()) {
    sniff.read(reinterpret_cast<char*>(head), sizeof(head));
    sniff.close();
  }
  uint32_t magic;
  memcpy(&magic, head + 1, sizeof(magic));
  xiaoBinaryLog = (head[0] == flightlog::kFileHeader && magic == flightlog::kMagic);
  return xiaoBinaryLog ? parseXiaoDataBinary(xiaoLogFile) : parseXiaoData(xiaoLogFile);
}

// Extract test spans from xiao log (spans where autoc=Y)
void extractXiaoTestSpans() {
  extern Renderer renderer;
  renderer.testSpans.clear();

  // 039 T032: binary logs carry explicit span records — build TestSpans
  // straight from xiaoSpanData (start/end state indices tracked at parse),
  // then fall through to the shared validation + vec/path copy below.
  if (xiaoBinaryLog) {
    if (fullBlackboxAircraftStates.empty()) {
      std::cerr << "No aircraft states available for test span extraction" << std::endl;
      return;
    }
    for (const SpanData& sd : xiaoSpanData) {
      TestSpan span;
      span.startIndex = sd.startStateIdx;
      span.endIndex = sd.endStateIdx;
      span.startTime = sd.startStateIdx * 100;  // fake timestamps, same as text path
      span.endTime = sd.endStateIdx * 100;
      span.origin = sd.origin;
      renderer.testSpans.push_back(span);
    }
  } else {

  if (xiaoLines.empty() || fullBlackboxAircraftStates.empty()) {
    std::cerr << "No xiao data or aircraft states available for test span extraction" << std::endl;
    return;
  }

  // Regex patterns - updated to match current xiao-gp log format
  std::regex controlEnableRe(R"(NN Control: Switch enabled - origin NED=\[([-0-9\.]+),\s*([-0-9\.]+),\s*([-0-9\.]+)\])");
  std::regex controlDisableRe(R"(Nav Control:.*(disabled|Autoc disabled|path complete))");
  std::regex stateRe(R"(Nav State:)");
  std::regex autocFlagRe(R"(autoc=(Y|N))");

  bool inControlSpan = false;
  bool inAutocSpan = false;
  TestSpan currentSpan;
  vec3 currentOrigin(0.0f, 0.0f, 0.0f);
  size_t stateIndex = 0;  // Nav State line number (not actual state index)
  size_t lastSpanStateIndex = 0;  // Track last actual state index in current span
  std::smatch matches;

  for (const std::string& line : xiaoLines) {
    // Check for control enable - starts a new control span
    if (std::regex_search(line, matches, controlEnableRe)) {
      // Close any unclosed autoc span from previous control span
      if (inAutocSpan) {
        currentSpan.endIndex = lastSpanStateIndex;
        currentSpan.endTime = lastSpanStateIndex * 100;
        renderer.testSpans.push_back(currentSpan);
        inAutocSpan = false;
      }
      scalar origin_n = std::stof(matches[1].str());
      scalar origin_e = std::stof(matches[2].str());
      scalar origin_d = std::stof(matches[3].str());
      currentOrigin = vec3(origin_n, origin_e, origin_d);
      inControlSpan = true;
      continue;
    }

    // Check for control disable - ends the control span
    if (std::regex_search(line, controlDisableRe)) {
      inControlSpan = false;
      // Close any open autoc span
      if (inAutocSpan) {
        currentSpan.endIndex = lastSpanStateIndex;
        currentSpan.endTime = lastSpanStateIndex * 100;
        renderer.testSpans.push_back(currentSpan);
        inAutocSpan = false;
      }
      continue;
    }

    // Check for Nav State line - count ALL states, use mapping to get actual state indices
    if (std::regex_search(line, stateRe)) {
      // stateIndex is the Nav State LINE number (0-based)
      // Use navStateLineToStateIndex to get actual state array index
      if (stateIndex >= navStateLineToStateIndex.size()) break;

      size_t actualStateIndex = navStateLineToStateIndex[stateIndex];
      bool hasActualState = (actualStateIndex != SIZE_MAX);

      // Only process span tracking when in control span
      if (inControlSpan) {
        // Check autoc flag
        std::smatch autocMatch;
        std::string autocFlag = "N";
        if (std::regex_search(line, autocMatch, autocFlagRe)) {
          autocFlag = autocMatch[1].str();
        }

        if (autocFlag == "Y") {
          if (!inAutocSpan && hasActualState) {
            // Start of autoc=Y span - use actual state index
            currentSpan.startIndex = actualStateIndex;
            currentSpan.startTime = actualStateIndex * 100;  // Fake timestamp
            currentSpan.origin = currentOrigin;
            inAutocSpan = true;
            lastSpanStateIndex = actualStateIndex;
          } else if (inAutocSpan && hasActualState) {
            // Track last valid state in span
            lastSpanStateIndex = actualStateIndex;
          }
        } else if (autocFlag == "N" && inAutocSpan) {
          // End of autoc=Y span - use last tracked state index
          currentSpan.endIndex = lastSpanStateIndex;
          currentSpan.endTime = lastSpanStateIndex * 100;
          renderer.testSpans.push_back(currentSpan);
          inAutocSpan = false;
        }
      }

      // Always increment Nav State line counter
      stateIndex++;
    }
  }

  // Handle span that continues to end of log
  if (inAutocSpan) {
    currentSpan.endIndex = lastSpanStateIndex;
    currentSpan.endTime = lastSpanStateIndex * 100;
    renderer.testSpans.push_back(currentSpan);
  }

  }  // end legacy text-log branch (xiaoBinaryLog == false)

  // Validate spans
  std::vector<TestSpan> validSpans;
  for (const TestSpan& span : renderer.testSpans) {
    if (span.startIndex < fullBlackboxAircraftStates.size() &&
        span.endIndex < fullBlackboxAircraftStates.size() &&
        span.startIndex <= span.endIndex) {
      validSpans.push_back(span);
    } else {
      std::cerr << "Invalid span removed: indices " << span.startIndex << "-" << span.endIndex
                << " (max: " << fullBlackboxAircraftStates.size() - 1 << ")" << std::endl;
    }
  }
  renderer.testSpans = validSpans;

  // Copy vec data and path index from xiaoSpanData to TestSpans
  // WARNING: This assumes xiaoSpanData and testSpans are 1:1 aligned. If spans were
  // removed during validation, this will be wrong!
  if (xiaoSpanData.size() != renderer.testSpans.size()) {
    std::cerr << "WARNING: xiaoSpanData size (" << xiaoSpanData.size()
              << ") != testSpans size (" << renderer.testSpans.size()
              << ") - rabbit path data may be misaligned!" << std::endl;
  }
  for (size_t i = 0; i < renderer.testSpans.size() && i < xiaoSpanData.size(); i++) {
    renderer.testSpans[i].vecPoints = xiaoSpanData[i].vecs;
    renderer.testSpans[i].pathIndex = xiaoSpanData[i].pathIndex;
  }

  std::cout << "Extracted " << renderer.testSpans.size() << " valid test spans from "
            << fullBlackboxAircraftStates.size() << " aircraft states" << std::endl;
  for (size_t i = 0; i < renderer.testSpans.size(); i++) {
    std::cout << "  Test " << (i+1) << ": indices " << renderer.testSpans[i].startIndex << "-" << renderer.testSpans[i].endIndex
              << " (" << (renderer.testSpans[i].endIndex - renderer.testSpans[i].startIndex + 1) << " states)"
              << " origin=[" << renderer.testSpans[i].origin[0] << ", "
              << renderer.testSpans[i].origin[1] << ", "
              << renderer.testSpans[i].origin[2] << "]"
              << " path=" << renderer.testSpans[i].pathIndex
              << " vecs=" << renderer.testSpans[i].vecPoints.size() << std::endl;
  }
}

void Renderer::jumpToNewestGeneration() {
  hideStopwatch();
  
  // The newest generation has the lowest generation number (because of 10000-gen numbering)
  // We need to find the lowest numbered generation file in S3
  
  extern std::string computedKeyName;
  auto s3_client = getS3Client();
  
  Aws::S3::Model::ListObjectsV2Request listItem;
  listItem.SetBucket(ConfigManager::getConfig().s3Bucket);
  listItem.SetPrefix(computedKeyName + "gen");
  
  std::string newestKeyName = "";
  int lowestGenNumber = 10000; // Start with highest possible
  
  bool isTruncated = false;
  do {
    auto outcome = s3_client->ListObjectsV2(listItem);
    if (outcome.IsSuccess()) {
      for (const auto& object : outcome.GetResult().GetContents()) {
        int genNum = extractGenNumber(object.GetKey());
        if (genNum != -1 && genNum < lowestGenNumber) {
          lowestGenNumber = genNum;
          newestKeyName = object.GetKey();
        }
      }
      
      isTruncated = outcome.GetResult().GetIsTruncated();
      if (isTruncated) {
        listItem.SetContinuationToken(outcome.GetResult().GetNextContinuationToken());
      }
    }
    else {
      std::cerr << "Error listing objects: " << outcome.GetError().GetMessage() << std::endl;
      return;
    }
  } while (isTruncated);
  
  if (!newestKeyName.empty()) {
    const int previousGen = genNumber;
    genNumber = lowestGenNumber;
    // 041 T044 — an interactive jump that fails must not leave the renderer
    // displaying a half-loaded state. Restore the generation we were on and
    // say so; the previously-loaded data is still valid.
    if (!updateGenerationDisplay(genNumber)) {
      std::cerr << "renderer: could not load gen " << genNumber
                << " — staying on gen " << previousGen << "." << std::endl;
      genNumber = previousGen;
    }
  }
}

void Renderer::jumpToOldestGeneration() {
  hideStopwatch();
  
  // Generation 1 is stored as gen9999.dmp
  const int previousGen = genNumber;
  genNumber = 9999;
  // 041 T044 — see jumpToNewestGeneration: keep the valid view on failure.
  if (!updateGenerationDisplay(genNumber)) {
    std::cerr << "renderer: could not load gen " << genNumber
              << " — staying on gen " << previousGen << "." << std::endl;
    genNumber = previousGen;
  }
}

void Renderer::nextTest() {
  if (testSpans.empty()) {
    std::cout << "No test spans available" << std::endl;
    return;
  }
  
  if (showingFullFlight) {
    // Switch from full flight to first test
    currentTestIndex = 0;
    showingFullFlight = false;
  } else {
    // Move to next test
    currentTestIndex = (currentTestIndex + 1) % testSpans.size();
  }
  
  // Hide stopwatch when changing test data
  hideStopwatch();
  
  // Update the blackbox rendering to show only the selected test span
  updateBlackboxForCurrentTest();
  
  // Re-render using in-memory data (no S3 fetch)
  renderFullScene();
}

void Renderer::previousTest() {
  if (testSpans.empty()) {
    std::cout << "No test spans available" << std::endl;
    return;
  }
  
  if (showingFullFlight) {
    // Switch from full flight to last test
    currentTestIndex = testSpans.size() - 1;
    showingFullFlight = false;
  } else {
    // Move to previous test
    currentTestIndex = (currentTestIndex - 1 + testSpans.size()) % testSpans.size();
  }
  
  // Hide stopwatch when changing test data
  hideStopwatch();
  
  // Update the blackbox rendering to show only the selected test span
  updateBlackboxForCurrentTest();
  
  // Re-render using in-memory data (no S3 fetch)
  renderFullScene();
}

void Renderer::showAllFlight() {
  showingFullFlight = true;

  // Hide stopwatch when switching to full flight mode
  hideStopwatch();

  // Binary flight logs (039 v2): positions are already in INAV's raw frame,
  // whose origin is INAV home (set at INAV first-arm) — exactly the "full
  // flight relative to arm point at world origin" view. No translation.
  if (inXiaoOnlyMode && xiaoBinaryLog && !fullBlackboxAircraftStates.empty()) {
    blackboxAircraftStates = fullBlackboxAircraftStates;
    std::cout << "All-flight mode: " << blackboxAircraftStates.size()
              << " states in raw INAV frame (arm/home point at origin); "
              << testSpans.size() << " spans highlighted" << std::endl;
  }
  // Legacy text logs: translate positions so first arming point is at origin
  else if (inXiaoOnlyMode && !testSpans.empty() && !fullBlackboxAircraftStates.empty()) {
    // Get first arming point as the origin offset
    vec3 firstOrigin = testSpans[0].origin;

    // Clear and rebuild blackboxAircraftStates with translated positions
    blackboxAircraftStates.clear();
    for (const auto& state : fullBlackboxAircraftStates) {
      AircraftState translatedState = state;
      // Translate position so first arming point is at (0,0,0)
      vec3 translatedPos = state.getPosition() - firstOrigin;
      translatedState.setPosition(translatedPos);
      blackboxAircraftStates.push_back(translatedState);
    }

    std::cout << "All-flight mode: translated " << blackboxAircraftStates.size()
              << " states, first arming point at [" << firstOrigin[0] << ", "
              << firstOrigin[1] << ", " << firstOrigin[2] << "] now at origin" << std::endl;
  } else {
    // Restore full blackbox data (non-xiao mode)
    blackboxAircraftStates = fullBlackboxAircraftStates;
  }

  // Update the blackbox rendering
  updateBlackboxForCurrentTest();

  // Re-render using in-memory data (no S3 fetch)
  renderFullScene();
}

void Renderer::createHighlightedFlightTapes(vec3 offset) {
  if (fullBlackboxAircraftStates.empty() || testSpans.empty()) {
    return;
  }

  // Remove the empty data we added earlier
  this->blackboxHighlightTapes->RemoveAllInputs();

  // Create dimmed version of full flight (25% brightness)
  std::vector<vec3> fullPoints = stateToVector(fullBlackboxAircraftStates);
  if (fullPoints.size() >= 2) {
    this->blackboxTapes->AddInputData(createTapeSet(offset, fullPoints, stateToOrientation(fullBlackboxAircraftStates)));
    blackboxActor->GetProperty()->SetOpacity(0.25);
    blackboxActor->GetBackfaceProperty()->SetOpacity(0.25);
  }

  // Create bright highlighted segments for each test span
  for (const TestSpan& span : testSpans) {
    size_t startIdx = std::min(span.startIndex, fullBlackboxAircraftStates.size());
    size_t endIdx = std::min(span.endIndex + 1, fullBlackboxAircraftStates.size());

    if (startIdx < endIdx && startIdx < fullBlackboxAircraftStates.size()) {
      std::vector<AircraftState> spanStates;
      for (size_t i = startIdx; i < endIdx; i++) {
        spanStates.push_back(fullBlackboxAircraftStates[i]);
      }

      if (spanStates.size() >= 2) {
        std::vector<vec3> spanPoints = stateToVector(spanStates);
        this->blackboxHighlightTapes->AddInputData(createTapeSet(offset, spanPoints, stateToOrientation(spanStates)));
      }
    }
  }
  
  // Ensure highlight actor is at full brightness
  blackboxHighlightActor->GetProperty()->SetOpacity(1.0);
  blackboxHighlightActor->GetBackfaceProperty()->SetOpacity(1.0);
}

void Renderer::createStopwatch() {
  // Create stopwatch geometry (circle with tick marks and hands)
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines;
  
  // Clock face circle (100px diameter)
  const scalar radius = static_cast<scalar>(50.0f);
  const int numPoints = 60;
  for (int i = 0; i < numPoints; i++) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / numPoints);
    points->InsertNextPoint(radius * cos(angle), radius * sin(angle), 0);
  }
  
  // Add tick marks (10 ticks)
  for (int i = 0; i < 10; i++) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / 10);
    scalar innerRadius = radius * static_cast<scalar>(0.85f);
    scalar outerRadius = radius * static_cast<scalar>(0.95f);
    
    // Inner point
    points->InsertNextPoint(innerRadius * cos(angle), innerRadius * sin(angle), 0);
    // Outer point
    points->InsertNextPoint(outerRadius * cos(angle), outerRadius * sin(angle), 0);
  }
  
  // Circle lines
  vtkNew<vtkPolyLine> circle;
  circle->GetPointIds()->SetNumberOfIds(numPoints + 1);
  for (int i = 0; i < numPoints; i++) {
    circle->GetPointIds()->SetId(i, i);
  }
  circle->GetPointIds()->SetId(numPoints, 0); // Close the circle
  lines->InsertNextCell(circle);
  
  // Tick mark lines
  for (int i = 0; i < 10; i++) {
    vtkNew<vtkLine> tick;
    tick->GetPointIds()->SetId(0, numPoints + i * 2);
    tick->GetPointIds()->SetId(1, numPoints + i * 2 + 1);
    lines->InsertNextCell(tick);
  }
  
  // Create polydata
  vtkNew<vtkPolyData> stopwatchData;
  stopwatchData->SetPoints(points);
  stopwatchData->SetLines(lines);
  
  // Create mapper and actor
  vtkNew<vtkPolyDataMapper2D> mapper;
  mapper->SetInputData(stopwatchData);
  
  stopwatchActor = vtkSmartPointer<vtkActor2D>::New();
  stopwatchActor->SetMapper(mapper);
  stopwatchActor->GetProperty()->SetColor(1.0, 1.0, 1.0); // White
  stopwatchActor->GetProperty()->SetOpacity(0.8);
  
  // Position will be set in updateStopwatch using screen coordinates
  stopwatchActor->SetPosition(0, 0);
  
  // Create time text actor
  stopwatchTimeActor = vtkSmartPointer<vtkTextActor>::New();
  stopwatchTimeActor->GetTextProperty()->SetFontSize(12);
  stopwatchTimeActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0);
  stopwatchTimeActor->GetTextProperty()->SetJustificationToCentered();
}

// 037 P-O12 / 045 Phase 0d — running PATH score to `currentTime` for arena `arena`,
// replayed through the SAME FitnessComputer streak math as autoc/dmp_dump using
// the recorded per-tick `stepScore` from `evalResults.tickList[arena].ticks[ti - 1]`
// (matching src/eval/fitness_decomposition.cc:245) — zero recompute drift and zero
// silent fallback defaults. Returns Σ(stp×mult×cadenceTickScale) over revealed ticks;
// sets outMult to the current ×multiplier.
// 038 P0-B (T010) + 045 v7: all 11 fitness cone/streak params + cadence come from
// the dmp-recorded, self-describing RecordedRunConfig, NOT the live .ini.
double Renderer::replayScore(int arena, gp_scalar currentTime, double& outMult) {
  outMult = 1.0;
  if (arena < 0 || arena >= static_cast<int>(evalResults.tickList.size())) return 0.0;
  const std::vector<EvalTick>& ticks = evalResults.tickList[arena].ticks;
  if (ticks.empty()) return 0.0;

  const RecordedRunConfig& rc = evalResults.runConfig;
  const double dtSec = rc.simTimeStepMsec / 1000.0;
  int streakStepsToMax = static_cast<int>(rc.fitStreakRampSec / dtSec);
  if (streakStepsToMax < 1) streakStepsToMax = 1;
  FitnessComputer fc(rc.fitDistScaleBehind, rc.fitDistScaleAhead, rc.fitConeAngleDeg,
                     rc.fitStreakThreshold, streakStepsToMax, rc.fitStreakMultiplierMax,
                     rc.fitCoreRadius, rc.fitApexOffset, rc.fitGoalAlong,
                     rc.fitCoreAngleDeg, rc.fitStreakDecayRatio);
  fc.resetStreak();

  const unsigned long curMs = static_cast<unsigned long>(currentTime * 1000.0f);
  double score = 0.0;
  for (size_t ti = 1; ti <= ticks.size(); ++ti) {
    const EvalTick& tk = ticks[ti - 1];
    if (tk.state.getSimTimeMsec() > curMs) break;
    const double stp = static_cast<double>(tk.stepScore);
    const double ms = fc.applyStreak(stp);
    outMult = fc.getStreakMultiplier();
    score += ms * rc.cadenceTickScale;  // 038 P0-B — recorded cadence, not compiled kCadenceTickScale
  }
  return score;
}

// 037 P-O12 — chase paper-airplane glyph, oversized for the ~100 m arena
// overview. Nose at the chase position (geometry built nose-at-origin, body
// extends -x/back). Body frame = sim aerospace (x fwd, y right, z DOWN), so
// the keel folds DOWN = +z, giving readable bank/pitch. Color (gray→red by
// streak ×mult) is set per-frame in updateControlsOverlay; oriented there via
// getOrientation(). Hidden until playback animates.
void Renderer::createChasePlaneGlyph() {
  const double L = 6.0;   // length (m), nose→tail
  const double S = 2.0;   // half-span (m) → 4 m wingspan
  const double K = 1.2;   // keel drop (m, +z = down in aerospace body frame)
  vtkNew<vtkPoints> pts;
  vtkIdType nose = pts->InsertNextPoint( 0.0, 0.0, 0.0);  // 0: nose (at chase pos)
  vtkIdType tail = pts->InsertNextPoint(  -L, 0.0, 0.0);  // 1: tail center
  vtkIdType lwt  = pts->InsertNextPoint(  -L,  -S, 0.0);  // 2: left wingtip (y left = -y)
  vtkIdType rwt  = pts->InsertNextPoint(  -L,  +S, 0.0);  // 3: right wingtip
  vtkIdType keel = pts->InsertNextPoint(  -L, 0.0,  K);   // 4: keel bottom (down)
  vtkNew<vtkCellArray> tris;
  auto tri = [&](vtkIdType a, vtkIdType b, vtkIdType c) {
    vtkNew<vtkTriangle> t;
    t->GetPointIds()->SetId(0, a); t->GetPointIds()->SetId(1, b); t->GetPointIds()->SetId(2, c);
    tris->InsertNextCell(t);
  };
  tri(nose, lwt, tail);   // left wing
  tri(nose, tail, rwt);   // right wing
  tri(nose, tail, keel);  // keel / fuselage (hangs down)

  chasePlanePolyData = vtkSmartPointer<vtkPolyData>::New();
  chasePlanePolyData->SetPoints(pts);
  chasePlanePolyData->SetPolys(tris);

  // Per-vertex nose→tail scalar (nose 0, everything aft 1) drives the streak
  // "gold fill": a thresholded LUT (gold ≤ streak-fraction, grey above), texture-
  // interpolated across each nose→aft triangle, gives a crisp gold boundary that
  // rolls back as the streak multiplier climbs (full streak ⇒ whole craft gold).
  vtkNew<vtkFloatArray> noseFrac;
  noseFrac->SetName("streakFrac");
  noseFrac->InsertNextValue(0.0f);  // 0 nose
  noseFrac->InsertNextValue(1.0f);  // 1 tail
  noseFrac->InsertNextValue(1.0f);  // 2 left wingtip
  noseFrac->InsertNextValue(1.0f);  // 3 right wingtip
  noseFrac->InsertNextValue(1.0f);  // 4 keel
  chasePlanePolyData->GetPointData()->SetScalars(noseFrac);

  chaseStreakLut = vtkSmartPointer<vtkLookupTable>::New();
  chaseStreakLut->SetNumberOfTableValues(256);
  chaseStreakLut->SetTableRange(0.0, 1.0);
  for (int i = 0; i < 256; ++i)
    chaseStreakLut->SetTableValue(i, 0.55, 0.55, 0.55, 1.0);  // all grey = no streak
  chaseStreakLut->Build();

  vtkNew<vtkPolyDataMapper> glyphMapper;
  glyphMapper->SetInputData(chasePlanePolyData);
  glyphMapper->SetLookupTable(chaseStreakLut);
  glyphMapper->SetScalarModeToUsePointData();
  glyphMapper->SetColorModeToMapScalars();
  glyphMapper->SetScalarRange(0.0, 1.0);
  glyphMapper->ScalarVisibilityOn();
  glyphMapper->InterpolateScalarsBeforeMappingOn();  // crisp moving boundary (LUT as 1-D texture)
  chasePlaneActor = vtkSmartPointer<vtkActor>::New();
  chasePlaneActor->SetMapper(glyphMapper);
  chasePlaneActor->GetProperty()->SetColor(0.6, 0.6, 0.6);  // (overridden by scalar LUT)
  chasePlaneActor->GetProperty()->SetAmbient(0.45);
  chasePlaneActor->GetProperty()->SetDiffuse(0.7);
  chasePlaneActor->GetProperty()->BackfaceCullingOff();
  chasePlaneActor->VisibilityOff();   // revealed during playback animation
  // NOTE: added to the scene by initialize() (the vtkRenderer is a local there).
}

void Renderer::createControlsOverlay() {
  // Outline (stick box, crosshair, throttle outline)
  controlOutlineActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> outlineMapper;
  outlineMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  controlOutlineActor->SetMapper(outlineMapper);
  controlOutlineActor->GetProperty()->SetColor(1.0, 1.0, 1.0);
  controlOutlineActor->GetProperty()->SetOpacity(0.8);

  // Moving stick indicator
  controlStickActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> stickMapper;
  stickMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  controlStickActor->SetMapper(stickMapper);
  controlStickActor->GetProperty()->SetColor(1.0, 1.0, 1.0);
  controlStickActor->GetProperty()->SetOpacity(0.8);

  // Throttle fill
  throttleFillActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> throttleMapper;
  throttleMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  throttleFillActor->SetMapper(throttleMapper);
  throttleFillActor->GetProperty()->SetColor(1.0, 1.0, 1.0);
  throttleFillActor->GetProperty()->SetOpacity(0.5);

  controlSourceActor = vtkSmartPointer<vtkTextActor>::New();
  controlSourceActor->GetTextProperty()->SetFontSize(12);
  controlSourceActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0);
  controlSourceActor->GetTextProperty()->SetJustificationToLeft();

  // Attitude indicator (sky/ground fill + outline/horizon)
  attitudeSkyActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> skyMapper;
  skyMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  attitudeSkyActor->SetMapper(skyMapper);
  attitudeSkyActor->GetProperty()->SetColor(0.2, 0.4, 0.9); // blue sky
  attitudeSkyActor->GetProperty()->SetOpacity(0.7);

  attitudeGroundActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> groundMapper;
  groundMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  attitudeGroundActor->SetMapper(groundMapper);
  attitudeGroundActor->GetProperty()->SetColor(0.8, 0.2, 0.2); // red ground
  attitudeGroundActor->GetProperty()->SetOpacity(0.7);

  attitudeOutlineActor = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> attitudeOutlineMapper;
  attitudeOutlineMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  attitudeOutlineActor->SetMapper(attitudeOutlineMapper);
  attitudeOutlineActor->GetProperty()->SetColor(1.0, 1.0, 1.0);
  attitudeOutlineActor->GetProperty()->SetOpacity(0.8);

  velocityActor = vtkSmartPointer<vtkTextActor>::New();
  velocityActor->GetTextProperty()->SetFontSize(12);
  velocityActor->GetTextProperty()->SetColor(1.0, 1.0, 1.0);
  velocityActor->GetTextProperty()->SetJustificationToLeft();
}

// 030 M9b camera-POV mini-screen — 2D HUD rectangle representing what
// the chase NN's camera sees. Aspect ratio = fov_h/fov_v from each
// tick's CameraViewSample (so x/y span is geometrically accurate; a
// rolling craft ahead of chase doesn't warp). Two colored splat dots
// at the projected bearing; splat radius scales with CEP.
//
// 040 T034 — bearings arrive in RADIANS and are normalised against the
// recorded half-field for panel placement. The panel is where a self-
// consistent scale error hides from unit tests, so it is the Phase 4 manual
// checkpoint: load a playback and confirm beacons land where expected.
void Renderer::createCameraPOVMiniPanel() {
  cameraPOVPanelOutline = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> outlineMapper;
  outlineMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  cameraPOVPanelOutline->SetMapper(outlineMapper);
  cameraPOVPanelOutline->GetProperty()->SetColor(1.0, 1.0, 1.0);
  cameraPOVPanelOutline->GetProperty()->SetOpacity(0.85);

  cameraPOVBeaconLeftDot = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> leftDotMapper;
  leftDotMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  cameraPOVBeaconLeftDot->SetMapper(leftDotMapper);
  cameraPOVBeaconLeftDot->GetProperty()->SetColor(1.0, 0.2, 0.2);  // Red — port (matches wingtip glyph)
  cameraPOVBeaconLeftDot->GetProperty()->SetOpacity(0.85);

  cameraPOVBeaconRightDot = vtkSmartPointer<vtkActor2D>::New();
  vtkNew<vtkPolyDataMapper2D> rightDotMapper;
  rightDotMapper->SetInputData(vtkSmartPointer<vtkPolyData>::New());
  cameraPOVBeaconRightDot->SetMapper(rightDotMapper);
  cameraPOVBeaconRightDot->GetProperty()->SetColor(0.2, 1.0, 0.2);  // Green — starboard
  cameraPOVBeaconRightDot->GetProperty()->SetOpacity(0.85);

  // 040 T065g — per-beacon lock state + q, as legible text under the panel.
  cameraPOVStatusActor = vtkSmartPointer<vtkTextActor>::New();
  cameraPOVStatusActor->GetTextProperty()->SetFontSize(13);
  cameraPOVStatusActor->GetTextProperty()->SetColor(0.95, 0.95, 0.75);
  cameraPOVStatusActor->GetTextProperty()->SetFontFamilyToCourier();
  cameraPOVStatusActor->SetVisibility(0);
}

void Renderer::updateCameraPOVMiniPanel(gp_scalar currentTime, int arenaIndex) {
  if (!renderWindow || !cameraPOVPanelOutline ||
      !cameraPOVBeaconLeftDot || !cameraPOVBeaconRightDot) {
    return;
  }

  // Hide the panel when not in tracker mode, when controls hidden, or
  // when no per-tick camera data exists for this arena.
  auto hideAll = [&]() {
    cameraPOVPanelOutline->SetVisibility(0);
    cameraPOVBeaconLeftDot->SetVisibility(0);
    cameraPOVBeaconRightDot->SetVisibility(0);
    if (cameraPOVStatusActor) cameraPOVStatusActor->SetVisibility(0);
  };

  if (!isTrackerMode_ || !controlsVisible) {
    hideAll();
    return;
  }

  const CameraViewSample* camPtr = nullptr;
  size_t camIdx = 0;
  bool isXiaoM2Panel = false;
  int panelCacheKey = arenaIndex;
  gp_quat xiaoChaseQuat = gp_quat::Identity();

  if (inXiaoOnlyMode) {
    if (showingFullFlight ||
        currentTestIndex < 0 ||
        currentTestIndex >= static_cast<int>(xiaoSpanData.size())) {
      hideAll();
      return;
    }
    const SpanData& sp = xiaoSpanData[currentTestIndex];
    if (!sp.isM2 || sp.cameraViews.empty() ||
        sp.rabbitTimesMs.size() != sp.cameraViews.size()) {
      hideAll();
      return;
    }
    const scalar tMs = currentTime * static_cast<scalar>(1000.0f);
    size_t idx = 0;
    for (size_t k = 0; k < sp.rabbitTimesMs.size(); ++k) {
      if (static_cast<scalar>(sp.rabbitTimesMs[k]) > tMs) break;
      idx = k;
    }
    camIdx = idx;
    camPtr = &sp.cameraViews[camIdx];
    if (camIdx < sp.chaseQuats.size()) {
      xiaoChaseQuat = sp.chaseQuats[camIdx];
    }
    isXiaoM2Panel = true;
    panelCacheKey = -1000 - currentTestIndex;
  } else {
    if (arenaIndex < 0 ||
        arenaIndex >= static_cast<int>(camsByScenario.size())) {
      hideAll();
      return;
    }
    const auto& camList = camsByScenario[arenaIndex];
    if (camList.empty()) {
      hideAll();
      return;
    }

    // Find the current tick from the state timestamps, then convert to a CAMERA
    // index.
    //
    // ⚠️ 041 T024 — THIS CONVERSION WAS MISSING, and single-stepping is where it
    // shows. The old comment here claimed "cameraViewList is index-parallel per
    // M8b contract"; the mountQ block further down says in detail why that is
    // false — `statesByScenario` carries the pre-loop initial state at slot 0, so
    //
    //     cams[j]  <->  states[j + 1]
    //
    // The loop below picks a STATE index, and the result was then used directly
    // to index `camList`. That displayed the camera view from ONE TICK LATER than
    // the aircraft state being drawn beside it: step forward a frame and the HUD
    // moved before the aircraft did. Harmless in continuous playback at 20 Hz,
    // plainly visible when stepping tick by tick.
    //
    // mountQ's `stateIdx = camIdx + 1` below is unchanged and stays correct: it
    // wants the state matching the camera it is drawing, which is exactly the
    // relationship above.
    //
    // ⚠️ VERIFIED BY EYE ONLY. Every display surface — this HUD, the tape
    // geometry, the stopwatch tick readout (a THIRD, independent derivation:
    // currentTime / tickSec), the controls and the streak overlay — resolves its
    // own index from `currentTime` separately, so there is no single answer to
    // "which tick is on screen" to be right or wrong against. Making that
    // analytic is filed in specs/BACKLOG.md ("Make 'is every renderer surface on
    // the same tick?' ANALYTIC instead of visual").
    size_t stateIdx = 0;
    if (arenaIndex < static_cast<int>(statesByScenario.size())) {
      const auto& states = statesByScenario[arenaIndex];
      for (size_t i = 0; i < states.size(); ++i) {
        gp_scalar t = static_cast<gp_scalar>(states[i].getSimTimeMsec()) /
                      static_cast<gp_scalar>(1000.0f);
        if (t > currentTime) break;
        stateIdx = i;
      }
    } else {
      stateIdx = camList.size();   // clamps to the last camera below
    }
    // state index -> camera index. Slot 0 is the pre-loop state and has no view,
    // so it maps to the first one.
    camIdx = (stateIdx > 0) ? stateIdx - 1 : 0;
    if (camIdx >= camList.size()) camIdx = camList.size() - 1;
    camPtr = &camList[camIdx];
  }

  const CameraViewSample& cam = *camPtr;

  // Window-coord rectangle. Top-left area, away from the right-side
  // existing HUD (clock/stick/throttle/attitude/velocity bar).
  int* windowSize = renderWindow->GetSize();
  scalar rectWidth = static_cast<scalar>(220.0f);
  // Aspect: rect_w / rect_h = fov_h / fov_v. Under the 038 t9 equidistant
  // projection (NDC ∝ angle) this linear ratio is EXACT: degrees-per-pixel
  // is uniform on both axes, so a fixed angular span reads the same pixel
  // size anywhere on the panel. (Pre-t9 rectilinear playbacks rendered on
  // the same panel carry their own tan-stretch in the recorded NDC.)
  scalar fov_h = std::max(static_cast<scalar>(1.0f),
                          static_cast<scalar>(cam.camera_fov_h_deg));
  scalar fov_v = std::max(static_cast<scalar>(1.0f),
                          static_cast<scalar>(cam.camera_fov_v_deg));
  scalar rectHeight = rectWidth * (fov_v / fov_h);
  scalar xLeft = static_cast<scalar>(30.0f);
  scalar xRight = xLeft + rectWidth;
  scalar yTop = static_cast<scalar>(windowSize[1]) - static_cast<scalar>(40.0f);
  scalar yBottom = yTop - rectHeight;

  // Build outline polydata (4 edges + crosshair through center)
  vtkNew<vtkPoints> outlinePoints;
  vtkNew<vtkCellArray> outlineLines;
  vtkIdType bl = outlinePoints->InsertNextPoint(xLeft, yBottom, 0);
  vtkIdType br = outlinePoints->InsertNextPoint(xRight, yBottom, 0);
  vtkIdType tr = outlinePoints->InsertNextPoint(xRight, yTop, 0);
  vtkIdType tl = outlinePoints->InsertNextPoint(xLeft, yTop, 0);
  scalar xMid = (xLeft + xRight) * 0.5f;
  scalar yMid = (yTop + yBottom) * 0.5f;
  vtkIdType cTop    = outlinePoints->InsertNextPoint(xMid, yTop, 0);
  vtkIdType cBot    = outlinePoints->InsertNextPoint(xMid, yBottom, 0);
  vtkIdType cLeft   = outlinePoints->InsertNextPoint(xLeft, yMid, 0);
  vtkIdType cRight  = outlinePoints->InsertNextPoint(xRight, yMid, 0);
  auto addLine = [&](vtkIdType a, vtkIdType b) {
    vtkNew<vtkLine> ln;
    ln->GetPointIds()->SetId(0, a);
    ln->GetPointIds()->SetId(1, b);
    outlineLines->InsertNextCell(ln);
  };
  // Frame
  addLine(bl, br); addLine(br, tr); addLine(tr, tl); addLine(tl, bl);
  // Center crosshair (subtle origin reference)
  addLine(cTop, cBot); addLine(cLeft, cRight);

  // =========================================================================
  // 040 T065d/T065e/T088 — THE PARALLAX LAYER, IN THE CAMERA'S OWN FRAME.
  //
  // WHAT THIS EXISTS TO MAKE VISIBLE. The camera sits 8" outboard and ~1.25"
  // above the thrust line. So the THRUST AXIS — where the propeller goes, i.e.
  // where the streamer gets cut — projects off image centre by atan(r_cam/d).
  // Both that offset and the beacon separation scale as 1/d, so the parallax is
  // a CONSTANT ~26.6% of the target's apparent wingspan at EVERY range
  // (r_cam/W = 0.205/0.772). You cannot close your way out of it: anyone aiming
  // at image centre mis-aims by a quarter wingspan, always.
  //
  // ---------------------------------------------------------------------------
  // 2026-08-02 — REWRITTEN because US6 made the camera MOVE (operator: "in theory
  // the location and angle of the concentric circles and effective rotation of
  // the entire scene is a function of the camera position").
  //
  // The panel is in CAMERA frame. Every element drawn here originates in BODY
  // frame — the thrust-axis locus, the ring centres, the vertical member, the
  // obstruction hatch — and the first cut projected all of them assuming the
  // camera was perfectly aligned. With per-scenario boresight and roll draws of
  // up to 20 deg that is wrong by up to 53 px, a SIXTH of the panel width.
  //
  // The beacon dots were always right, because their bearings are recorded AFTER
  // variation. So the fix is one transform applied consistently, not a patch:
  // recover the varied camera orientation and push every body-frame direction
  // through it. ROLL then falls out for free — the locus swings about the
  // boresight and the vertical member tilts, because that is what rolling the
  // image plane does.
  //
  //   camera_pose_world_orient = chase_orient * mount_orientation_body(varied)
  //   => mount_q = chase_orient^-1 * camera_pose_world_orient
  //
  // ⚠️ WHAT IS AND IS NOT RECOVERABLE FROM THE DMP. Rotation is exact — it is
  // implied by the recorded pose. Mount TRANSLATION is not: it is applied to the
  // obstruction path only (research R6) and the recorded pose uses the nominal
  // bearing mount, so the +/-5 mm never reaches the dmp. Nor does the wing
  // thickness draw. Both are small for the panel (5 mm is 0.03 deg at 10 m)
  // while rotation is the +/-20 deg term, so the overlay tracks what matters and
  // is honest about the rest.
  // =========================================================================

  // 046 — single-sourced from active tracker config (falling back to camera_config.h / beacon_config.h).
  const scalar kCamOffsetY = ConfigManager::isInitialized()
      ? static_cast<scalar>(ConfigManager::getConfig().cameraMountOffsetY)
      : static_cast<scalar>(autoc::eval::kCameraMountOffsetY);
  const scalar kCamOffsetZ = ConfigManager::isInitialized()
      ? static_cast<scalar>(ConfigManager::getConfig().cameraMountOffsetZ)
      : static_cast<scalar>(autoc::eval::kCameraMountOffsetZ);
  constexpr scalar kBeaconSepM = static_cast<scalar>(2.0f) * static_cast<scalar>(autoc::eval::kBeaconMountY);

  const scalar half_h_rad_panel = fov_h * static_cast<scalar>(M_PI / 360.0);
  const scalar half_v_rad_panel = fov_v * static_cast<scalar>(M_PI / 360.0);

  // 046 — draw circular image-circle clip boundary (CameraMaxHalfAngleDeg, e.g.
  // 73.5 deg for the 1.26 mm lens) on the 2D equidistant POV HUD whenever the
  // circle lies inside the rectangular sensor grid.
  {
    const scalar maxHalfDeg = ConfigManager::isInitialized()
        ? static_cast<scalar>(ConfigManager::getConfig().cameraMaxHalfAngleDeg)
        : static_cast<scalar>(90.0f);
    const scalar maxHalfRad = maxHalfDeg * static_cast<scalar>(M_PI / 180.0);
    const scalar diagRad = std::sqrt(half_h_rad_panel * half_h_rad_panel +
                                     half_v_rad_panel * half_v_rad_panel);
    if (maxHalfRad < diagRad) {
      constexpr int kCircleSegs = 64;
      scalar px = 0, py = 0;
      bool havePrev = false;
      for (int i = 0; i <= kCircleSegs; ++i) {
        const scalar ang = static_cast<scalar>(2.0 * M_PI * i / kCircleSegs);
        const scalar ax = maxHalfRad * std::cos(ang);
        const scalar ay = maxHalfRad * std::sin(ang);
        const bool inRect = (std::abs(ax) <= half_h_rad_panel && std::abs(ay) <= half_v_rad_panel);
        const scalar nx = ax / half_h_rad_panel;
        const scalar ny = ay / half_v_rad_panel;
        const scalar wx = xLeft + (nx + 1.0f) * 0.5f * (xRight - xLeft);
        const scalar wy = yTop - (ny + 1.0f) * 0.5f * (yTop - yBottom);
        if (inRect && havePrev) {
          vtkIdType a = outlinePoints->InsertNextPoint(px, py, 0);
          vtkIdType b = outlinePoints->InsertNextPoint(wx, wy, 0);
          addLine(a, b);
        }
        px = wx; py = wy; havePrev = inRect;
      }
    }
  }

  // The varied camera orientation, recovered from the recorded pose.
  //
  // ⚠️ THE TWO ARRAYS ARE NOT INDEX-PARALLEL, despite the M8b comment saying so.
  // `inputdev_autoc.cpp` pushes the INITIAL aircraft state once at scenario
  // start (before any NN tick), while camera views only begin at tick 1 — hence
  // 368 states against 367 camera views. So:
  //
  //     cameraViewList[j]  <->  aircraftStateList[j + 1]
  //
  // Pairing them naively makes mountQ = chase(t)^-1 * chase(t+1) * mount, i.e.
  // it leaks ONE TICK OF THE AIRCRAFT'S OWN ROTATION into what should be a
  // constant. The symptom is unmistakable once seen: the whole reticle swims
  // around the panel during playback of a SINGLE scenario, when the camera draw
  // is static per scenario and it should sit still.
  //
  // Cached per scenario, because the draw cannot change within one. Keyed on
  // the gp hash as well as the arena: a function-local static would otherwise
  // survive a generation switch or a whole new dmp load and hand the next run
  // the previous one's camera.
  static int cachedArena = -1;
  static uint64_t cachedGpHash = 0;
  static gp_quat cachedMountQ = gp_quat::Identity();
  gp_quat mountQ = gp_quat::Identity();
  if (isXiaoM2Panel) {
    mountQ = (xiaoChaseQuat.inverse() * cam.camera_pose_world_orient).normalized();
  } else {
    const auto& states = statesByScenario[arenaIndex];
    const size_t stateIdx = camIdx + 1;  // the +1 is the offset above
    if (panelCacheKey == cachedArena && evalResults.gpHash == cachedGpHash) {
      mountQ = cachedMountQ;
    } else if (stateIdx < states.size()) {
      mountQ = states[stateIdx].getOrientation().inverse() * cam.camera_pose_world_orient;
      mountQ.normalize();
      cachedArena = panelCacheKey;
      cachedGpHash = evalResults.gpHash;
      cachedMountQ = mountQ;
    }
  }
  const gp_quat mountQinv = mountQ.inverse();

  // Body-frame direction -> panel window point. Returns false when the
  // direction falls behind the camera, so callers can drop the segment rather
  // than drawing a mirrored ghost.
  auto bodyToWin = [&](const gp_vec3& d_body, scalar& wx, scalar& wy) -> bool {
    const gp_vec3 d = mountQinv * d_body;
    if (d.x() <= static_cast<gp_scalar>(0)) return false;
    const gp_scalar ryz = std::sqrt(d.y() * d.y() + d.z() * d.z());
    gp_scalar ax = 0, ay = 0;
    if (ryz > static_cast<gp_scalar>(1e-12)) {
      const gp_scalar th = std::atan2(ryz, d.x());
      ax = th * (d.y() / ryz);
      ay = th * (d.z() / ryz);
    }
    const scalar nx = static_cast<scalar>(ax) / half_h_rad_panel;
    const scalar ny = static_cast<scalar>(ay) / half_v_rad_panel;
    wx = xLeft + (nx + 1.0f) * 0.5f * (xRight - xLeft);
    wy = yTop - (ny + 1.0f) * 0.5f * (yTop - yBottom);
    return true;
  };

  // Body-frame direction from the camera toward the thrust axis at range d.
  auto thrustAxisDir = [&](scalar d) {
    return gp_vec3(static_cast<gp_scalar>(d), static_cast<gp_scalar>(-kCamOffsetY),
                   static_cast<gp_scalar>(-kCamOffsetZ));
  };

  // ---- The thrust-axis LOCUS: "the centerline projected" -------------------
  // Converges on the boresight only at infinity, which is the visual statement
  // that the offset never goes away.
  {
    constexpr int kLocusSteps = 24;
    scalar px = 0, py = 0, qx = 0, qy = 0;
    bool havePrev = false;
    for (int i = 0; i <= kLocusSteps; ++i) {
      // Sample in 1/d so the near end, where the offset is largest, gets the
      // resolution. 3 m -> 200 m.
      const scalar inv = (1.0f / 3.0f) +
                         (static_cast<scalar>(i) / static_cast<scalar>(kLocusSteps)) *
                             ((1.0f / 200.0f) - (1.0f / 3.0f));
      const bool ok = bodyToWin(thrustAxisDir(1.0f / inv), qx, qy);
      if (ok && havePrev) {
        vtkIdType a = outlinePoints->InsertNextPoint(px, py, 0);
        vtkIdType b = outlinePoints->InsertNextPoint(qx, qy, 0);
        addLine(a, b);
      }
      px = qx; py = qy; havePrev = ok;
    }
  }

  // ---- Range rings, as CONES about the thrust axis in BODY frame -----------
  // Drawn as a swept cone rather than a circle in panel space, so a rolled or
  // cocked camera deforms and displaces them the way the real optics would.
  // Ring DIAMETER is the beacon pair's angular separation at that range, so a
  // pair that fills a ring is at that ring's range. Ranges are thresholds that
  // already mean something: 1 m = CrashHullRadius (contact), 3.048 m =
  // TrailDistance (the rabbit), 10 m = representative engagement.
  {
    const scalar kRingRangesM[] = {1.0f, 3.048f, 10.0f};
    constexpr int kRingSegments = 48;
    for (scalar d : kRingRangesM) {
      const gp_vec3 axis = thrustAxisDir(d).normalized();
      // Body "up" (-z) made perpendicular to the axis: the reference that makes
      // roll visible. Without it the ring is rotation-symmetric and roll would
      // be invisible in the rings alone.
      gp_vec3 up(static_cast<gp_scalar>(0), static_cast<gp_scalar>(0),
                 static_cast<gp_scalar>(-1));
      up = (up - axis * axis.dot(up));
      if (up.norm() < static_cast<gp_scalar>(1e-6)) {
        up = gp_vec3(static_cast<gp_scalar>(0), static_cast<gp_scalar>(1),
                     static_cast<gp_scalar>(0));
        up = (up - axis * axis.dot(up));
      }
      up.normalize();
      const gp_vec3 right = axis.cross(up).normalized();

      const gp_scalar half = std::atan2(static_cast<gp_scalar>(kBeaconSepM * 0.5f),
                                        static_cast<gp_scalar>(d));
      const gp_scalar ca = std::cos(half), sa = std::sin(half);

      scalar px = 0, py = 0, qx = 0, qy = 0;
      bool havePrev = false;
      for (int seg = 0; seg <= kRingSegments; ++seg) {
        const gp_scalar th = static_cast<gp_scalar>(2.0 * M_PI) *
                             static_cast<gp_scalar>(seg) /
                             static_cast<gp_scalar>(kRingSegments);
        const gp_vec3 dir = axis * ca + (right * std::cos(th) + up * std::sin(th)) * sa;
        const bool ok = bodyToWin(dir, qx, qy);
        if (ok && havePrev) {
          vtkIdType a = outlinePoints->InsertNextPoint(px, py, 0);
          vtkIdType b = outlinePoints->InsertNextPoint(qx, qy, 0);
          addLine(a, b);
        }
        px = qx; py = qy; havePrev = ok;
      }

      // ---- T065e: the VERTICAL MEMBER, on the widest ring -------------------
      // Beacon separation is a roughly HORIZONTAL measurement and says nothing
      // about vertical displacement — for a tail chase closing on a streamer,
      // up/down is the axis this display is least instrumented on. Drawn along
      // BODY up, so a roll error TILTS it, which is precisely the cue that a
      // rolled camera is lying to you about tilt.
      if (d == kRingRangesM[0]) {
        scalar ax0, ay0, bx0, by0;
        const bool okA = bodyToWin(axis * ca + up * sa, ax0, ay0);
        const bool okB = bodyToWin(axis * ca - up * sa, bx0, by0);
        if (okA && okB) {
          vtkIdType a = outlinePoints->InsertNextPoint(ax0, ay0, 0);
          vtkIdType b = outlinePoints->InsertNextPoint(bx0, by0, 0);
          addLine(a, b);
        }
      }
    }
  }

  // ---- T088 (FR-030): the EFFECTIVE field, not the nominal rectangle -------
  //
  // The panel outline is the NOMINAL field. What the camera can actually use is
  // that minus what the aircraft's own wing, nose and propeller take — and
  // without this a beacon could sit in a permanently blocked region while the
  // display looked entirely healthy.
  //
  // Hatched, not filled: a fill would bury the beacon dots and range rings the
  // panel exists for. BLOCKED (wing/nose, opaque) gets an X; ATTENUATED (prop
  // disc — reduced, NOT lost per FR-009) gets a single slash.
  //
  // ---------------------------------------------------------------------------
  // SAMPLED IN CAMERA FRAME, not body frame (fixed 2026-08-02).
  //
  // The first cut sampled the NOMINAL camera's field once, recorded which of
  // those body-frame rays were blocked, and rotated that fixed set for display.
  // Operator spotted what that actually draws: "not a projection of the actual
  // craft, rather the clipped part of the craft if the camera was in nominal
  // position."
  //
  // The airframe does not move when the camera turns — the FIELD OF VIEW does.
  // So a fixed body-frame sample set is the wrong thing to rotate: directions
  // that swing INTO view as the camera turns toward the wing were never sampled,
  // and ones that leave get clipped at the panel edge. The hatch was correct
  // where it appeared and simply absent where it mattered most.
  //
  // Correct order: walk the CAMERA's own pixel grid, convert each cell to a body
  // direction through mountQ, and ask the airframe there. The panel position is
  // then just the bearing itself — no projection needed, because we started in
  // the frame we are drawing in.
  //
  // Cached per (arena, gpHash) like mountQ: obstruction is a property of the
  // scenario's camera, not of any tick.
  // ---------------------------------------------------------------------------
  {
    struct HatchCell { scalar bx, by; bool blocked; };
    static std::vector<HatchCell> hatch;
    static int hatchArena = -1;
    static uint64_t hatchGpHash = 0;
    if (panelCacheKey != hatchArena || evalResults.gpHash != hatchGpHash) {
      hatchArena = panelCacheKey;
      hatchGpHash = evalResults.gpHash;
      hatch.clear();
      autoc::eval::AirframeObstruction airframe =
          autoc::eval::hb1AirframeObstruction();
      autoc::eval::CameraConfig ccfg{};
      gp_vec3 mount = ccfg.mount_offset_body;
      if (ConfigManager::isInitialized()) {
        const auto& cfg = ConfigManager::getConfig();
        ccfg.pixels_h = cfg.cameraPixelsH;
        ccfg.pixels_v = cfg.cameraPixelsV;
        airframe.enabled = (cfg.airframeObstructionEnabled != 0);
        airframe.wing_min = gp_vec3(static_cast<gp_scalar>(cfg.airframeWingMinX),
                                    static_cast<gp_scalar>(cfg.airframeWingMinY),
                                    static_cast<gp_scalar>(cfg.airframeWingMinZ));
        airframe.wing_max = gp_vec3(static_cast<gp_scalar>(cfg.airframeWingMaxX),
                                    static_cast<gp_scalar>(cfg.airframeWingMaxY),
                                    static_cast<gp_scalar>(cfg.airframeWingMaxZ));
        airframe.nose_min = gp_vec3(static_cast<gp_scalar>(cfg.airframeNoseMinX),
                                    static_cast<gp_scalar>(cfg.airframeNoseMinY),
                                    static_cast<gp_scalar>(cfg.airframeNoseMinZ));
        airframe.nose_max = gp_vec3(static_cast<gp_scalar>(cfg.airframeNoseMaxX),
                                    static_cast<gp_scalar>(cfg.airframeNoseMaxY),
                                    static_cast<gp_scalar>(cfg.airframeNoseMaxZ));
        airframe.prop_plane_x = static_cast<gp_scalar>(cfg.airframePropPlaneX);
        airframe.prop_axis_y = static_cast<gp_scalar>(cfg.airframePropAxisY);
        airframe.prop_axis_z = static_cast<gp_scalar>(cfg.airframePropAxisZ);
        airframe.prop_radius = static_cast<gp_scalar>(cfg.airframePropRadius);
        airframe.prop_attenuation = static_cast<gp_scalar>(cfg.airframePropAttenuation);
        mount = gp_vec3(static_cast<gp_scalar>(cfg.cameraMountOffsetX),
                        static_cast<gp_scalar>(cfg.cameraMountOffsetY),
                        static_cast<gp_scalar>(cfg.cameraMountOffsetZ));
      }
      // 046 fix: derive pixel angular pitch from the dmp's ACTUAL recorded FOV
      // (e.g. 175.4 deg H -> 0.548 deg/px for the 1.26 mm optic), NOT ccfg's
      // stale 0.304 deg/px default (which stopped sampling at +/-48.6 deg and
      // chopped off the pod nose [-47.7..-73.5 deg] and half the prop disc!).
      const gp_scalar rad_px_h =
          static_cast<gp_scalar>(2.0 * static_cast<double>(half_h_rad_panel)) /
          static_cast<gp_scalar>(ccfg.pixels_h);
      const gp_scalar rad_px_v =
          static_cast<gp_scalar>(2.0 * static_cast<double>(half_v_rad_panel)) /
          static_cast<gp_scalar>(ccfg.pixels_v);
      const gp_scalar max_half_rad = ConfigManager::isInitialized()
          ? static_cast<gp_scalar>(ConfigManager::getConfig().cameraMaxHalfAngleDeg * M_PI / 180.0)
          : static_cast<gp_scalar>(M_PI / 2.0);
      if (airframe.enabled) {
        constexpr int kStride = 6;  // coarse: a legend, not an integral
        for (int iy = 0; iy < ccfg.pixels_v; iy += kStride) {
          for (int ix = 0; ix < ccfg.pixels_h; ix += kStride) {
            const gp_scalar bxr = autoc::eval::pixelToBearing(
                static_cast<int16_t>(ix), ccfg.pixels_h, rad_px_h);
            const gp_scalar byr = autoc::eval::pixelToBearing(
                static_cast<int16_t>(iy), ccfg.pixels_v, rad_px_v);
            // CAMERA-frame ray for this panel cell...
            const gp_scalar th = std::sqrt(bxr * bxr + byr * byr);
            if (th > max_half_rad) continue;  // clip to circular lens image circle
            const gp_scalar sn = (th < static_cast<gp_scalar>(1e-9))
                                     ? static_cast<gp_scalar>(1)
                                     : std::sin(th) / th;
            const gp_vec3 d_cam(std::cos(th), sn * bxr, sn * byr);
            // ...re-expressed in BODY frame, where the airframe actually lives.
            const gp_vec3 d_body = mountQ * d_cam;
            const autoc::eval::ObstructionResult r = autoc::eval::testObstruction(
                mount, mount + d_body * static_cast<gp_scalar>(10), airframe);
            if (r.blocked) {
              hatch.push_back({static_cast<scalar>(bxr), static_cast<scalar>(byr), true});
            } else if (r.attenuation < static_cast<gp_scalar>(1)) {
              hatch.push_back({static_cast<scalar>(bxr), static_cast<scalar>(byr), false});
            }
          }
        }
      }
    }
    for (const HatchCell& c : hatch) {
      // The cell IS a bearing, so it maps straight to the panel — no projection.
      const scalar px = xLeft + (c.bx / half_h_rad_panel + 1.0f) * 0.5f * (xRight - xLeft);
      const scalar py = yTop - (c.by / half_v_rad_panel + 1.0f) * 0.5f * (yTop - yBottom);
      const scalar h = c.blocked ? static_cast<scalar>(3.0f) : static_cast<scalar>(1.5f);
      vtkIdType a = outlinePoints->InsertNextPoint(px - h, py - h, 0);
      vtkIdType b = outlinePoints->InsertNextPoint(px + h, py + h, 0);
      addLine(a, b);
      if (c.blocked) {
        vtkIdType c1 = outlinePoints->InsertNextPoint(px - h, py + h, 0);
        vtkIdType c2 = outlinePoints->InsertNextPoint(px + h, py - h, 0);
        addLine(c1, c2);
      }
    }
  }

  // ---- The aim point: thrust axis at a representative engagement range -----
  // The GAP between this cross and the boresight crosshair at image centre is
  // the mis-aim a centre-aiming pilot takes.
  {
    scalar px, py;
    if (bodyToWin(thrustAxisDir(10.0f), px, py)) {
      constexpr scalar kArm = static_cast<scalar>(11.0f);
      vtkIdType a1 = outlinePoints->InsertNextPoint(px - kArm, py, 0);
      vtkIdType a2 = outlinePoints->InsertNextPoint(px + kArm, py, 0);
      vtkIdType a3 = outlinePoints->InsertNextPoint(px, py - kArm, 0);
      vtkIdType a4 = outlinePoints->InsertNextPoint(px, py + kArm, 0);
      addLine(a1, a2);
      addLine(a3, a4);
    }
  }

  vtkNew<vtkPolyData> outlinePoly;
  outlinePoly->SetPoints(outlinePoints);
  outlinePoly->SetLines(outlineLines);
  vtkPolyDataMapper2D::SafeDownCast(cameraPOVPanelOutline->GetMapper())
      ->SetInputData(outlinePoly);
  cameraPOVPanelOutline->SetVisibility(1);

  // Build a CEP-sized splat at one beacon's projected position, set
  // it on the actor. Sentinel CEP ⇒ hide the actor (beacon invisible
  // this tick).
  // =========================================================================
  // 040 T065f/T065g — QUALITY AND LOCK-STATE RENDERING.
  //
  // The retired version mapped CEP linearly to a hard-edged disc radius
  // (2 px -> 18 px) and hid the actor on sentinel. Two problems with that under
  // US4 semantics:
  //
  //   * A HARD EDGE IMPLIES A BOUND. CEP is a distribution, so the disc claimed
  //     a certainty the value does not carry. Radius still leads (it IS a
  //     position PDF) but it no longer carries the whole load.
  //   * IT COULD NOT SHOW HOLD. A dropout simply vanished, so warm-coast-then-
  //     snap-back and coast-expiry looked identical -- and telling those apart
  //     is exactly the Phase 6 checkpoint question.
  //
  // Three channels now: RADIUS = positional uncertainty, ALPHA = confidence (so
  // bad data visually recedes and the eye tracks good data), COLOUR = lock
  // state. HOLDING draws a hollow ring at last-known that FADES across the hold
  // window -- you watch it hold, then either snap back solid (warm, ~3 ticks) or
  // expire (~6 ticks) and vanish.
  // =========================================================================
  auto buildBeaconDot = [&](const autoc::eval::BeaconObservation& obs,
                            vtkActor2D* actor,
                            const scalar baseColor[3]) {
    if (!actor) return;

    const int lock = static_cast<int>(obs.lock_state);
    const bool holding = (lock == 3);  // LockState::HOLDING
    const bool tentative = (lock == 0 || lock == 1);  // SEARCHING / ACQUIRING
    const bool visible = obs.cep < autoc::eval::kCepSentinelThreshold;

    // Nothing to draw only when there is neither a blob nor a coast to show.
    if (!visible && !holding) {
      actor->SetVisibility(0);
      return;
    }

    // 040 T034 — bearings are ANGLES IN RADIANS (was ±1 NDC). Normalise by the
    // half-field the recorded FOV implies. Reading a radian value as NDC would
    // silently pin every beacon near frame centre, which is why the field was
    // renamed rather than reinterpreted.
    const scalar half_h_rad = fov_h * static_cast<scalar>(M_PI / 360.0);
    const scalar half_v_rad = fov_v * static_cast<scalar>(M_PI / 360.0);
    scalar ndc_x = static_cast<scalar>(obs.bearing_x_rad) / half_h_rad;
    scalar ndc_y = static_cast<scalar>(obs.bearing_y_rad) / half_v_rad;
    scalar xWin = xLeft + (ndc_x + static_cast<scalar>(1.0f)) * 0.5f *
                          (xRight - xLeft);
    scalar yWin = yTop - (ndc_y + static_cast<scalar>(1.0f)) * 0.5f *
                         (yTop - yBottom);

    // CEP in [0, 1] for the visible regimes; a coasting beacon holds at the
    // tentative end because its position estimate is stale by construction.
    const scalar cep = visible ? static_cast<scalar>(obs.cep) : 1.0f;
    const scalar radius = static_cast<scalar>(2.0f) +
                          static_cast<scalar>(16.0f) * cep;

    // ALPHA = confidence. Confident -> opaque; tentative -> translucent.
    scalar alpha = 0.95f - 0.65f * cep;
    if (holding) alpha *= 0.55f;  // a coast is weaker still
    actor->GetProperty()->SetOpacity(std::clamp(alpha, 0.10f, 0.95f));

    // COLOUR = lock state. Confirmed keeps the port/starboard navigation
    // colours (the identity cue); tentative and coasting shift toward amber so
    // the regime is readable without reading a number.
    if (holding) {
      actor->GetProperty()->SetColor(0.95f, 0.75f, 0.15f);
    } else if (tentative) {
      actor->GetProperty()->SetColor(0.90f, 0.65f, 0.25f);
    } else {
      actor->GetProperty()->SetColor(baseColor[0], baseColor[1], baseColor[2]);
    }

    vtkNew<vtkPoints> dotPoints;
    vtkNew<vtkCellArray> dotPolys;
    vtkNew<vtkCellArray> dotLines;
    constexpr int kSegments = 24;

    if (holding) {
      // HOLLOW DASHED RING at last-known. Hollow because there is no blob --
      // drawing a filled dot would assert a detection that did not happen.
      for (int seg = 0; seg < kSegments; seg += 2) {
        const scalar a0 = static_cast<scalar>(2.0 * M_PI) *
                          static_cast<scalar>(seg) / static_cast<scalar>(kSegments);
        const scalar a1 = static_cast<scalar>(2.0 * M_PI) *
                          static_cast<scalar>(seg + 1) / static_cast<scalar>(kSegments);
        const vtkIdType p0 = dotPoints->InsertNextPoint(
            xWin + radius * std::cos(a0), yWin + radius * std::sin(a0), 0);
        const vtkIdType p1 = dotPoints->InsertNextPoint(
            xWin + radius * std::cos(a1), yWin + radius * std::sin(a1), 0);
        vtkNew<vtkLine> ln;
        ln->GetPointIds()->SetId(0, p0);
        ln->GetPointIds()->SetId(1, p1);
        dotLines->InsertNextCell(ln);
      }
    } else {
      vtkNew<vtkPolygon> polygon;
      polygon->GetPointIds()->SetNumberOfIds(kSegments);
      for (int s2 = 0; s2 < kSegments; ++s2) {
        const scalar angle = static_cast<scalar>(2.0f * M_PI) *
                             static_cast<scalar>(s2) /
                             static_cast<scalar>(kSegments);
        const vtkIdType pid = dotPoints->InsertNextPoint(
            xWin + radius * std::cos(angle), yWin + radius * std::sin(angle), 0);
        polygon->GetPointIds()->SetId(s2, pid);
      }
      dotPolys->InsertNextCell(polygon);
    }

    vtkNew<vtkPolyData> dotPoly;
    dotPoly->SetPoints(dotPoints);
    dotPoly->SetPolys(dotPolys);
    dotPoly->SetLines(dotLines);
    vtkPolyDataMapper2D::SafeDownCast(actor->GetMapper())
        ->SetInputData(dotPoly);
    actor->SetVisibility(1);
  };

  static const scalar kPortColor[3] = {1.0f, 0.2f, 0.2f};       // red, port
  static const scalar kStarboardColor[3] = {0.2f, 1.0f, 0.2f};  // green, starboard

  // ---- T065g REVISED: q and lock state as TEXT, not a 3 px gauge ---------
  //
  // The first cut drew a 3 px-wide bar beside each blob with a tick at the
  // GOOD>=5 threshold. At that size it was unreadable -- you cannot judge a
  // fill fraction on three pixels, and two of them competed with the blobs they
  // annotated. A text line states the same two facts unambiguously and answers
  // the checkpoint question directly.
  //
  // `q` is the HARDWARE's own AGC-normalised 0-9 metric, so a bench capture and
  // a sim playback can be read off the same number. GOOD is q >= 5.
  auto lockName = [](int8_t st) -> const char* {
    switch (static_cast<int>(st)) {
      case 0: return "SRCH";
      case 1: return "ACQ ";
      case 2: return "TRK ";
      case 3: return "HOLD";
      default: return "??  ";
    }
  };
  auto qOf = [](const autoc::eval::BeaconObservation& o) -> int {
    const scalar snr = static_cast<scalar>(o.raw_margin);
    return static_cast<int>(std::clamp(snr / 20.0f, 0.0f, 1.0f) * 9.0f + 0.5f);
  };
  if (cameraPOVStatusActor) {
    char st[96];
    if (isXiaoM2Panel) {
      snprintf(st, sizeof(st), "L %s  R %s  [PERFECT]",
               lockName(cam.beacon_left.lock_state),
               lockName(cam.beacon_right.lock_state));
    } else {
      snprintf(st, sizeof(st), "L %s q%d   R %s q%d",
               lockName(cam.beacon_left.lock_state), qOf(cam.beacon_left),
               lockName(cam.beacon_right.lock_state), qOf(cam.beacon_right));
    }
    cameraPOVStatusActor->SetInput(st);
    cameraPOVStatusActor->SetPosition(xLeft, yBottom - 16);
    cameraPOVStatusActor->SetVisibility(1);
  }

  buildBeaconDot(cam.beacon_left, cameraPOVBeaconLeftDot, kPortColor);
  buildBeaconDot(cam.beacon_right, cameraPOVBeaconRightDot, kStarboardColor);
}

void Renderer::updateStopwatch(gp_scalar currentTime) {
  if (!stopwatchActor || !stopwatchTimeActor) return;
  
  stopwatchTime = currentTime;
  
  // Position stopwatch in upper right corner (2D screen coordinates)
  int* windowSize = renderWindow->GetSize();
  scalar centerX = static_cast<scalar>(windowSize[0] - 70); // 70px from right edge
  scalar centerY = static_cast<scalar>(windowSize[1] - 70); // 70px from top
  
  // Create updated stopwatch geometry with hands
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines;
  
  // Clock face circle
  const scalar radius = static_cast<scalar>(45.0f);
  const int numPoints = 60;
  for (int i = 0; i < numPoints; i++) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / numPoints);
    points->InsertNextPoint(centerX + radius * cos(angle), centerY + radius * sin(angle), 0);
  }
  
  // Add tick marks (10 ticks)
  for (int i = 0; i < 10; i++) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / 10 - M_PI/2); // Start from top
    scalar innerRadius = radius * static_cast<scalar>(0.85f);
    scalar outerRadius = radius * static_cast<scalar>(0.95f);
    
    points->InsertNextPoint(centerX + innerRadius * cos(angle), centerY + innerRadius * sin(angle), 0);
    points->InsertNextPoint(centerX + outerRadius * cos(angle), centerY + outerRadius * sin(angle), 0);
  }
  
  // Add hand center point
  points->InsertNextPoint(centerX, centerY, 0);
  int centerPointId = numPoints + 20;
  
  // Calculate hand angles (clockwise rotation)
  scalar secondAngle = static_cast<scalar>(-fmod(currentTime, static_cast<gp_scalar>(1.0f)) * 2.0 * M_PI + M_PI/2); // 1 rev/sec, clockwise from top
  scalar tenSecAngle = static_cast<scalar>(-fmod(currentTime, static_cast<gp_scalar>(10.0f)) * 2.0 * M_PI / 10.0 + M_PI/2); // 1 rev/10sec, clockwise
  
  // 1-second hand (longer, thinner)
  scalar secondRadius = radius * static_cast<scalar>(0.8f);
  points->InsertNextPoint(centerX + secondRadius * cos(secondAngle), centerY + secondRadius * sin(secondAngle), 0);
  int secondHandId = centerPointId + 1;
  
  // 10-second hand (shorter, thicker conceptually)
  scalar tenSecRadius = radius * static_cast<scalar>(0.6f);
  points->InsertNextPoint(centerX + tenSecRadius * cos(tenSecAngle), centerY + tenSecRadius * sin(tenSecAngle), 0);
  int tenSecHandId = centerPointId + 2;
  
  // Create circle lines
  vtkNew<vtkPolyLine> circle;
  circle->GetPointIds()->SetNumberOfIds(numPoints + 1);
  for (int i = 0; i < numPoints; i++) {
    circle->GetPointIds()->SetId(i, i);
  }
  circle->GetPointIds()->SetId(numPoints, 0);
  lines->InsertNextCell(circle);
  
  // Create tick mark lines
  for (int i = 0; i < 10; i++) {
    vtkNew<vtkLine> tick;
    tick->GetPointIds()->SetId(0, numPoints + i * 2);
    tick->GetPointIds()->SetId(1, numPoints + i * 2 + 1);
    lines->InsertNextCell(tick);
  }
  
  // Create hand lines
  vtkNew<vtkLine> secondHand;
  secondHand->GetPointIds()->SetId(0, centerPointId);
  secondHand->GetPointIds()->SetId(1, secondHandId);
  lines->InsertNextCell(secondHand);
  
  vtkNew<vtkLine> tenSecHand;
  tenSecHand->GetPointIds()->SetId(0, centerPointId);
  tenSecHand->GetPointIds()->SetId(1, tenSecHandId);
  lines->InsertNextCell(tenSecHand);
  
  // Update actor with new geometry
  vtkNew<vtkPolyData> stopwatchData;
  stopwatchData->SetPoints(points);
  stopwatchData->SetLines(lines);
  
  vtkPolyDataMapper2D* mapper = vtkPolyDataMapper2D::SafeDownCast(stopwatchActor->GetMapper());
  if (mapper) {
    mapper->SetInputData(stopwatchData);
  }
  
  // Update time text (centered horizontally below hands center).
  //
  // 040 T065b — carries the TICK INDEX too, and a PAUSE marker. Stepping
  // without a tick readout is stepping blind: the whole point of single-step is
  // counting ticks against the model's own units (warm relock = 3, cold = 6,
  // HOLDMAX = 6), and you cannot count what is not displayed.
  // STACKED, not widened. The first cut appended tick + pause marker on one
  // line, which pushed the string wider than the clock face it sits under and
  // spilled out either side. The text property is already centre-justified, so
  // stacking keeps every line inside the dial's width.
  char timeStr[64];
  const gp_scalar tick_s = (tickSec > static_cast<gp_scalar>(1e-4))
                               ? tickSec
                               : static_cast<gp_scalar>(0.05f);
  const int tickIdx = static_cast<int>(currentTime / tick_s + static_cast<gp_scalar>(0.5f));
  // NO pause marker here. A third line pushed the time and tick up by a line
  // every time you paused, so the two numbers you are actually reading moved
  // on screen at the exact moment you stopped to read them. Pause is already
  // evident from the clock not advancing, and the console announces it.
  snprintf(timeStr, sizeof(timeStr), "%.2f\nt%d", currentTime, tickIdx);
  stopwatchTimeActor->SetInput(timeStr);
  // centerX, not centerX-12: the -12 was hand-nudging a left-justified string
  // and fights the centred justification once the text is more than one line.
  stopwatchTimeActor->SetPosition(centerX, centerY - 25);
}

void Renderer::updateStopwatchPosition() {
  if (!stopwatchActor || !stopwatchTimeActor || !stopwatchVisible) {
    return;
  }
  
  // Recalculate position based on current window size
  int* windowSize = renderWindow->GetSize();
  scalar centerX = static_cast<scalar>(windowSize[0] - 70); // 70px from right edge
  scalar centerY = static_cast<scalar>(windowSize[1] - 70); // 70px from top
  
  // Update the stopwatch geometry with new center position
  // This requires recreating the geometry since the center position has changed
  if (stopwatchTime >= 0.0) { // Only update if we have valid stopwatch time
    updateStopwatch(stopwatchTime); // This will recreate the geometry with new position
  }

  // Keep controls aligned with the stopwatch box
  updateControlsPosition();
}

bool Renderer::getControlStateAtTime(gp_scalar currentSimTime, gp_scalar& pitch, gp_scalar& roll, gp_scalar& throttle, int arenaIndex, bool& usedBlackbox, const AircraftState*& chosenState) {
  const std::vector<AircraftState>* states = nullptr;
  bool useBlackboxTime = false;
  usedBlackbox = false;
  chosenState = nullptr;

  if (!blackboxAircraftStates.empty()) {
    states = &blackboxAircraftStates;
    useBlackboxTime = true;
    usedBlackbox = true;
  } else if (!statesByScenario.empty()) {
    if (arenaIndex < 0) arenaIndex = 0;
    if (arenaIndex >= static_cast<int>(statesByScenario.size())) {
      arenaIndex = static_cast<int>(statesByScenario.size()) - 1;
    }
    if (!statesByScenario[arenaIndex].empty()) {
      states = &statesByScenario[arenaIndex];
    }
  } else {
    return false;
  }

  if (!states || states->empty()) {
    return false;
  }

  scalar startTime = useBlackboxTime
    ? static_cast<scalar>((*states)[0].getSimTimeMsec()) / static_cast<scalar>(1000000.0f)
    : static_cast<scalar>((*states)[0].getSimTimeMsec()) / static_cast<scalar>(1000.0f);

  size_t chosenIndex = 0;
  for (size_t i = 0; i < states->size(); ++i) {
    scalar stateTime = useBlackboxTime
      ? static_cast<scalar>((*states)[i].getSimTimeMsec()) / static_cast<scalar>(1000000.0f)
      : static_cast<scalar>((*states)[i].getSimTimeMsec()) / static_cast<scalar>(1000.0f);
    scalar relativeTime = stateTime - startTime;
    if (relativeTime > currentSimTime) {
      break;
    }
    chosenIndex = i;
  }

  const AircraftState& state = (*states)[chosenIndex];
  pitch = state.getPitchCommand();
  roll = state.getRollCommand();
  throttle = state.getThrottleCommand();
  chosenState = &state;

  // Debug output for xiao mode RC commands
  static int debugCounter = 0;
  if (usedBlackbox && debugCounter++ % 30 == 0) {  // Print every 30th call
    std::cout << "RC at t=" << currentSimTime << "s: pitch=" << pitch
              << " roll=" << roll << " throttle=" << throttle << std::endl;
  }

  return true;
}

void Renderer::updateControlsOverlay(gp_scalar currentTime) {
  if (!renderWindow || !controlOutlineActor || !controlStickActor || !throttleFillActor || !controlsVisible) {
    return;
  }

  int selectedArena = focusMode ? focusArenaIndex : 0;

  // 030 M9b — Camera-POV mini-screen update (no-op in pathgen mode).
  // Always called when HUD is visible so the panel reflects the current
  // tick's beacon projections + CEP. Self-hides when not tracker mode.
  updateCameraPOVMiniPanel(currentTime, selectedArena);

  bool usedBlackbox = false;
  const AircraftState* chosenState = nullptr;

  gp_scalar pitch = lastControlPitch;
  gp_scalar roll = lastControlRoll;
  gp_scalar throttle = lastControlThrottle;
  bool haveControls = getControlStateAtTime(currentTime, pitch, roll, throttle, selectedArena, usedBlackbox, chosenState);

  lastControlPitch = pitch;
  lastControlRoll = roll;
  lastControlThrottle = throttle;
  lastControlsTime = currentTime;

  int* windowSize = renderWindow->GetSize();
  scalar clockCenterX = static_cast<scalar>(windowSize[0] - 70); // Align with stopwatch anchor
  scalar clockCenterY = static_cast<scalar>(windowSize[1] - 70);

  scalar stickSize = static_cast<scalar>(70.0f);
  scalar stickHalf = stickSize / static_cast<scalar>(2.0f);
  scalar velocityAnchorX = clockCenterX - static_cast<scalar>(80.0f);
  scalar attitudeCenterX = velocityAnchorX - static_cast<scalar>(80.0f);
  scalar attitudeRadius = static_cast<scalar>(30.0f);
  scalar throttleLeft = attitudeCenterX - static_cast<scalar>(70.0f);
  scalar throttleWidth = static_cast<scalar>(12.0f);
  scalar throttleRight = throttleLeft + throttleWidth;
  scalar stickCenterX = throttleLeft - static_cast<scalar>(90.0f);
  scalar stickCenterY = clockCenterY;
  scalar stickLeft = stickCenterX - stickHalf;
  scalar stickRight = stickCenterX + stickHalf;
  scalar stickBottom = stickCenterY - stickHalf;
  scalar stickTop = stickCenterY + stickHalf;

  scalar throttleBottom = stickBottom;
  scalar throttleTop = stickTop;
  scalar attitudeCenterY = clockCenterY;

  vtkNew<vtkPoints> outlinePoints;
  vtkNew<vtkCellArray> outlineLines;
  auto addLine = [&](scalar x1, scalar y1, scalar x2, scalar y2) {
    vtkIdType id1 = outlinePoints->InsertNextPoint(x1, y1, 0);
    vtkIdType id2 = outlinePoints->InsertNextPoint(x2, y2, 0);
    vtkNew<vtkLine> line;
    line->GetPointIds()->SetId(0, id1);
    line->GetPointIds()->SetId(1, id2);
    outlineLines->InsertNextCell(line);
  };

  // Stick outline and crosshair
  addLine(stickLeft, stickBottom, stickRight, stickBottom);
  addLine(stickRight, stickBottom, stickRight, stickTop);
  addLine(stickRight, stickTop, stickLeft, stickTop);
  addLine(stickLeft, stickTop, stickLeft, stickBottom);
  addLine(stickCenterX, stickBottom, stickCenterX, stickTop);
  addLine(stickLeft, stickCenterY, stickRight, stickCenterY);

  // Throttle outline
  addLine(throttleLeft, throttleBottom, throttleRight, throttleBottom);
  addLine(throttleRight, throttleBottom, throttleRight, throttleTop);
  addLine(throttleRight, throttleTop, throttleLeft, throttleTop);
  addLine(throttleLeft, throttleTop, throttleLeft, throttleBottom);

  vtkNew<vtkPolyData> outlineData;
  outlineData->SetPoints(outlinePoints);
  outlineData->SetLines(outlineLines);
  vtkPolyDataMapper2D* outlineMapper = vtkPolyDataMapper2D::SafeDownCast(controlOutlineActor->GetMapper());
  if (outlineMapper) {
    outlineMapper->SetInputData(outlineData);
  }

  // Stick indicator (clamp to box). Positive pitch = stick back (downwards on radio face).
  roll = CLAMP_DEF(roll, -1.0f, 1.0f);
  pitch = CLAMP_DEF(pitch, -1.0f, 1.0f);
  throttle = CLAMP_DEF(throttle, -1.0f, 1.0f);

  scalar knobX = stickCenterX + roll * stickHalf;
  scalar knobY = stickCenterY - pitch * stickHalf;
  scalar knobRadius = static_cast<scalar>(6.0f);

  vtkNew<vtkPoints> stickPoints;
  vtkNew<vtkCellArray> stickLines;
  vtkNew<vtkPolyLine> knob;
  const int knobSegments = 20;
  knob->GetPointIds()->SetNumberOfIds(knobSegments + 1);
  for (int i = 0; i < knobSegments; ++i) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / knobSegments);
    vtkIdType id = stickPoints->InsertNextPoint(knobX + knobRadius * cos(angle), knobY + knobRadius * sin(angle), 0);
    knob->GetPointIds()->SetId(i, id);
  }
  knob->GetPointIds()->SetId(knobSegments, 0);
  stickLines->InsertNextCell(knob);

  vtkNew<vtkPolyData> stickData;
  stickData->SetPoints(stickPoints);
  stickData->SetLines(stickLines);
  vtkPolyDataMapper2D* stickMapper = vtkPolyDataMapper2D::SafeDownCast(controlStickActor->GetMapper());
  if (stickMapper) {
    stickMapper->SetInputData(stickData);
  }

  // Throttle fill (bottom = idle)
  scalar throttleFraction = CLAMP_DEF((throttle + static_cast<scalar>(1.0f)) / static_cast<scalar>(2.0f), static_cast<scalar>(0.0f), static_cast<scalar>(1.0f));
  scalar fillTop = throttleBottom + (throttleTop - throttleBottom) * throttleFraction;

  vtkNew<vtkPoints> fillPoints;
  fillPoints->InsertNextPoint(throttleLeft, throttleBottom, 0);
  fillPoints->InsertNextPoint(throttleRight, throttleBottom, 0);
  fillPoints->InsertNextPoint(throttleRight, fillTop, 0);
  fillPoints->InsertNextPoint(throttleLeft, fillTop, 0);

  vtkNew<vtkCellArray> fillPolys;
  vtkNew<vtkPolygon> fillPoly;
  fillPoly->GetPointIds()->SetNumberOfIds(4);
  for (int i = 0; i < 4; ++i) {
    fillPoly->GetPointIds()->SetId(i, i);
  }
  fillPolys->InsertNextCell(fillPoly);

  vtkNew<vtkPolyData> fillData;
  fillData->SetPoints(fillPoints);
  fillData->SetPolys(fillPolys);
  vtkPolyDataMapper2D* throttleMapper = vtkPolyDataMapper2D::SafeDownCast(throttleFillActor->GetMapper());
  if (throttleMapper) {
    throttleMapper->SetInputData(fillData);
  }

  // Attitude indicator derived from quaternion
  gp_scalar attRoll = static_cast<gp_scalar>(0.0f);
  gp_scalar attPitch = static_cast<gp_scalar>(0.0f);
  if (chosenState) {
    // earth->body quaternion rotates body frame vectors to earth frame (NED)
    gp_quat q = chosenState->getOrientation();
    gp_vec3 forward = q * gp_vec3::UnitX();   // body +X -> earth frame
    gp_vec3 right = q * gp_vec3::UnitY();     // body +Y -> earth frame
    gp_vec3 up = q * -gp_vec3::UnitZ();       // body -Z (up) -> earth frame
    attPitch = std::atan2(-forward[2], std::sqrt(forward[0] * forward[0] + forward[1] * forward[1]));
    attRoll = std::atan2(right[2], -up[2]); // negate up-Z so level attitude yields 0 roll
  }
  scalar maxPitch = static_cast<scalar>(M_PI / 3.0); // clamp to +-60 deg for display
  // Positive pitch (nose up) should move horizon down to show more sky
  scalar pitchOffset = -CLAMP_DEF(attPitch / maxPitch, static_cast<scalar>(-1.0f), static_cast<scalar>(1.0f)) * attitudeRadius;
  scalar drawRoll = -attRoll; // horizon moves opposite aircraft roll
  scalar cosR = cos(drawRoll);
  scalar sinR = sin(drawRoll);

  auto rotateToLevel = [&](scalar x, scalar y) {
    scalar rx = x * cosR - y * sinR;
    scalar ry = x * sinR + y * cosR;
    return std::pair<scalar, scalar>(rx, ry);
  };
  auto rotateFromLevel = [&](scalar x, scalar y) {
    scalar rx = x * cosR + y * sinR;
    scalar ry = -x * sinR + y * cosR;
    return std::pair<scalar, scalar>(rx, ry);
  };

  // Precompute circle points
  const int attSegments = 80;
  std::vector<std::pair<scalar, scalar>> circlePoints;
  circlePoints.reserve(attSegments);
  for (int i = 0; i < attSegments; ++i) {
    scalar angle = static_cast<scalar>(2.0 * M_PI * i / attSegments);
    circlePoints.emplace_back(attitudeRadius * cos(angle), attitudeRadius * sin(angle));
  }

  auto clipHalf = [&](bool keepSky) -> vtkSmartPointer<vtkPolyData> {
    if (circlePoints.empty()) {
      return vtkSmartPointer<vtkPolyData>::New();
    }
    std::vector<std::pair<scalar, scalar>> input = circlePoints;
    std::vector<std::pair<scalar, scalar>> output;

    auto inside = [&](const std::pair<scalar, scalar>& p) {
      auto r = rotateToLevel(p.first, p.second);
      return keepSky ? (r.second >= pitchOffset) : (r.second <= pitchOffset);
    };

    auto intersect = [&](const std::pair<scalar, scalar>& p1, const std::pair<scalar, scalar>& p2) {
      auto r1 = rotateToLevel(p1.first, p1.second);
      auto r2 = rotateToLevel(p2.first, p2.second);
      if (r1.second == r2.second) return p1;
      scalar t = (pitchOffset - r1.second) / (r2.second - r1.second);
      scalar nx = p1.first + t * (p2.first - p1.first);
      scalar ny = p1.second + t * (p2.second - p1.second);
      return std::make_pair(nx, ny);
    };

    for (size_t i = 0; i < input.size(); ++i) {
      auto curr = input[i];
      auto next = input[(i + 1) % input.size()];
      bool currIn = inside(curr);
      bool nextIn = inside(next);

      if (currIn && nextIn) {
        output.push_back(next);
      } else if (currIn && !nextIn) {
        output.push_back(intersect(curr, next));
      } else if (!currIn && nextIn) {
        output.push_back(intersect(curr, next));
        output.push_back(next);
      }
    }

    vtkSmartPointer<vtkPolyData> data = vtkSmartPointer<vtkPolyData>::New();
    if (output.size() < 3) {
      return data;
    }

    vtkNew<vtkPoints> pts;
    vtkNew<vtkPolygon> poly;
    poly->GetPointIds()->SetNumberOfIds(static_cast<vtkIdType>(output.size()));
    for (size_t i = 0; i < output.size(); ++i) {
      auto p = rotateFromLevel(output[i].first, output[i].second);
      vtkIdType id = pts->InsertNextPoint(attitudeCenterX + p.first, attitudeCenterY + p.second, 0);
      poly->GetPointIds()->SetId(static_cast<vtkIdType>(i), id);
    }
    vtkNew<vtkCellArray> polys;
    polys->InsertNextCell(poly);
    data->SetPoints(pts);
    data->SetPolys(polys);
    return data;
  };

  vtkPolyDataMapper2D* skyMap = vtkPolyDataMapper2D::SafeDownCast(attitudeSkyActor->GetMapper());
  vtkPolyDataMapper2D* groundMap = vtkPolyDataMapper2D::SafeDownCast(attitudeGroundActor->GetMapper());
  if (skyMap) skyMap->SetInputData(clipHalf(true));
  if (groundMap) groundMap->SetInputData(clipHalf(false));

  // Outline only (horizon implied by sky/ground split)
  vtkNew<vtkPoints> attPoints;
  vtkNew<vtkCellArray> attLines;
  vtkNew<vtkPolyLine> attCircle;
  attCircle->GetPointIds()->SetNumberOfIds(attSegments + 1);
  for (int i = 0; i < attSegments; ++i) {
    vtkIdType id = attPoints->InsertNextPoint(attitudeCenterX + circlePoints[i].first,
      attitudeCenterY + circlePoints[i].second, 0);
    attCircle->GetPointIds()->SetId(i, id);
  }
  attCircle->GetPointIds()->SetId(attSegments, 0);
  attLines->InsertNextCell(attCircle);

  vtkNew<vtkPolyData> attOutlineData;
  attOutlineData->SetPoints(attPoints);
  attOutlineData->SetLines(attLines);
  vtkPolyDataMapper2D* attOutlineMapper = vtkPolyDataMapper2D::SafeDownCast(attitudeOutlineActor->GetMapper());
  if (attOutlineMapper) {
    attOutlineMapper->SetInputData(attOutlineData);
  }

  // Fixed aircraft reference symbol at center (small crosshair)
  {
    vtkNew<vtkPoints> refPoints;
    vtkNew<vtkCellArray> refLines;
    scalar wingSpan = attitudeRadius * static_cast<scalar>(0.6f);
    scalar tailSpan = attitudeRadius * static_cast<scalar>(0.3f);
    vtkIdType w1 = refPoints->InsertNextPoint(attitudeCenterX - wingSpan, attitudeCenterY, 0);
    vtkIdType w2 = refPoints->InsertNextPoint(attitudeCenterX + wingSpan, attitudeCenterY, 0);
    vtkIdType t1 = refPoints->InsertNextPoint(attitudeCenterX, attitudeCenterY - tailSpan, 0);
    vtkIdType t2 = refPoints->InsertNextPoint(attitudeCenterX, attitudeCenterY + tailSpan, 0);
    vtkNew<vtkLine> wings;
    wings->GetPointIds()->SetId(0, w1);
    wings->GetPointIds()->SetId(1, w2);
    vtkNew<vtkLine> tail;
    tail->GetPointIds()->SetId(0, t1);
    tail->GetPointIds()->SetId(1, t2);
    refLines->InsertNextCell(wings);
    refLines->InsertNextCell(tail);
    vtkNew<vtkPolyData> refData;
    refData->SetPoints(refPoints);
    refData->SetLines(refLines);
    if (attOutlineMapper) {
      // Overlay onto same outline actor for simplicity
      vtkNew<vtkAppendPolyData> append;
      append->AddInputData(attOutlineData);
      append->AddInputData(refData);
      append->Update();
      attOutlineMapper->SetInputData(append->GetOutput());
    }
  }

  // Update arena label
  if (controlSourceActor) {
    int fontSize = std::max(8, std::min(16, static_cast<int>(windowSize[1] * 0.018)));
    controlSourceActor->GetTextProperty()->SetFontSize(fontSize);
    std::ostringstream label;
    if (!haveControls) {
      label << "No control data";
    } else if (usedBlackbox) {
      if (inXiaoMode) {
        label << "Xiao";
      } else {
        label << "Blackbox";
      }
    } else {
      ScenarioMetadata meta{};
      if (!evalResults.scenarioList.empty() && selectedArena >= 0 && selectedArena < static_cast<int>(evalResults.scenarioList.size())) {
        meta = evalResults.scenarioList[selectedArena];
      } else {
        meta = evalResults.scenario;
      }
      int pathIdx = (meta.pathVariantIndex >= 0) ? meta.pathVariantIndex : selectedArena;
      int windIdx = meta.windVariantIndex;
      label << "Path " << pathIdx << " / Wind " << windIdx;
    }
    controlSourceActor->SetInput(label.str().c_str());
    controlSourceActor->SetPosition(stickLeft, stickTop + static_cast<scalar>(12.0f));
  }

  // Velocity indicator (approximate forward speed in m/s)
  if (velocityActor) {
    int fontSize = std::max(8, std::min(16, static_cast<int>(windowSize[1] * 0.018)));
    velocityActor->GetTextProperty()->SetFontSize(fontSize);
    gp_scalar speed = 0.0f;
    if (haveControls && chosenState) {
      gp_vec3 vel = chosenState->getVelocity();
      speed = vel.norm();
    }
    std::ostringstream velStr;
    velStr << "Vel " << std::fixed << std::setprecision(1) << speed << " m/s";
    velocityActor->SetInput(velStr.str().c_str());
    velocityActor->SetPosition(attitudeCenterX - attitudeRadius,
      attitudeCenterY + attitudeRadius + static_cast<scalar>(10.0f));
  }

  // 037 P-O12 — running score + ×multiplier (left of the stick) and the
  // chase paper-airplane glyph, colored gray→red by the streak multiplier.
  {
    double mult = 1.0;
    double score = replayScore(selectedArena, currentTime, mult);
    // 041 T043 — the RECORDED multiplier ceiling, not the live .ini.
    // ⚠️ This line was the last half of a half-flipped reader: `mult` above
    // comes from replayScore, which normalizes against the dmp's own
    // rc.fitStreakMultiplierMax, while this scale used to come from whatever
    // ini happened to be on disk. A drifted ini therefore mapped a correct
    // multiplier onto a wrong colour, silently. A reader that takes half its
    // numbers from the artifact and half from the environment is worse than one
    // that takes none from the artifact, because the disagreement is invisible.
    const double multMax =
        std::max(1.0001, evalResults.runConfig.fitStreakMultiplierMax);
    double t = (mult - 1.0) / (multMax - 1.0);
    t = (t < 0.0) ? 0.0 : (t > 1.0 ? 1.0 : t);   // 0 = grey, 1 = full streak
    const double cr = 0.60 + 0.40 * t;            // grey (0.6,0.6,0.6) → gold (1.0,0.84,0.0)
    const double cg = 0.60 + 0.24 * t;
    const double cb = 0.60 - 0.60 * t;

    // Match the Path/Vel HUD font sizing (dynamic, clamped 8–16).
    const int hudFont = std::max(8, std::min(16, static_cast<int>(windowSize[1] * 0.018)));
    if (scoreValueActor) {
      std::ostringstream ss; ss << "Score: " << static_cast<long long>(score + 0.5);
      scoreValueActor->GetTextProperty()->SetFontSize(hudFont);
      scoreValueActor->SetInput(ss.str().c_str());
      scoreValueActor->SetPosition(stickLeft - static_cast<scalar>(18.0f),
                                   stickCenterY + static_cast<scalar>(14.0f));
      scoreValueActor->VisibilityOn();
    }
    if (multValueActor) {
      std::ostringstream ms; ms << "x" << std::fixed << std::setprecision(1) << mult;
      multValueActor->GetTextProperty()->SetFontSize(hudFont);
      multValueActor->SetInput(ms.str().c_str());
      multValueActor->GetTextProperty()->SetColor(cr, cg, cb);
      multValueActor->SetPosition(stickLeft - static_cast<scalar>(18.0f),
                                  stickCenterY - static_cast<scalar>(14.0f));
      multValueActor->VisibilityOn();
    }

    if (chasePlaneActor) {
      if (haveControls && chosenState) {
        gp_vec3 p = chosenState->getPosition() + renderingOffset(selectedArena);
        gp_quat q = chosenState->getOrientation();
        q.normalize();
        double w = q.w();
        if (w < -1.0) w = -1.0; else if (w > 1.0) w = 1.0;
        double angleDeg = 2.0 * std::acos(w) * 180.0 / M_PI;
        double s = std::sqrt(std::max(0.0, 1.0 - w * w));
        double ax = 1.0, ay = 0.0, az = 0.0;
        if (s > 1e-6) { ax = q.x() / s; ay = q.y() / s; az = q.z() / s; }
        vtkNew<vtkTransform> tf;
        tf->Translate(static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2]));
        tf->RotateWXYZ(angleDeg, ax, ay, az);
        chasePlaneActor->SetUserTransform(tf);
        // Gold streak fill: gold fills nose→tail as the streak fraction t (0..1,
        // from the 1→5 multiplier) climbs — boundary at frac t, grey aft of it,
        // full streak ⇒ whole craft gold. (Replaces the flat gray→red tint.)
        if (chaseStreakLut) {
          const int N = chaseStreakLut->GetNumberOfTableValues();
          for (int i = 0; i < N; ++i) {
            const double frac = (N > 1) ? static_cast<double>(i) / (N - 1) : 0.0;
            if (frac <= t) chaseStreakLut->SetTableValue(i, 1.0, 0.84, 0.0, 1.0);   // gold
            else           chaseStreakLut->SetTableValue(i, 0.55, 0.55, 0.55, 1.0); // grey
          }
          chaseStreakLut->Modified();
        }
        chasePlaneActor->VisibilityOn();
      } else {
        chasePlaneActor->VisibilityOff();
      }
    }
  }
}

void Renderer::updateControlsPosition() {
  if (!controlsVisible) {
    return;
  }
  updateControlsOverlay(lastControlsTime);
}

void Renderer::toggleTrackerDetail() {
  trackerDetailVisible_ = !trackerDetailVisible_;
  // Defensive null-checks — actors might not be constructed yet during
  // very-early-load; harmless no-op when isTrackerMode_=false too.
  if (targetBeaconLeftActor) {
    targetBeaconLeftActor->SetVisibility(trackerDetailVisible_ ? 1 : 0);
  }
  if (targetBeaconRightActor) {
    targetBeaconRightActor->SetVisibility(trackerDetailVisible_ ? 1 : 0);
  }
  if (chaseCameraFovActor) {
    chaseCameraFovActor->SetVisibility(trackerDetailVisible_ ? 1 : 0);
  }
  std::cout << "[RENDERER] tracker detail overlays: "
            << (trackerDetailVisible_ ? "ON" : "OFF") << std::endl;
  if (renderWindow) {
    renderWindow->Render();
  }
}

void Renderer::toggleFocusMode() {
  // Handle xiao-only mode where there are no evalResults but we have blackbox data
  if (inXiaoOnlyMode && !blackboxAircraftStates.empty()) {
    focusMode = true;
    focusArenaIndex = 0;
    setFocusArena(0);
    renderWindow->Render();
    return;
  }

  if (evalResults.pathList.empty()) {
    return;
  }

  focusMode = true;

  if (focusArenaIndex < 0 || focusArenaIndex >= static_cast<int>(evalResults.pathList.size())) {
    focusArenaIndex = 0;
  }
  setFocusArena(focusArenaIndex);
  renderWindow->Render();
}

void Renderer::adjustFocusArena(int delta) {
  if (evalResults.pathList.empty()) {
    return;
  }
  focusMode = true;
  int total = static_cast<int>(evalResults.pathList.size());
  int newIndex = focusArenaIndex + delta;
  if (total > 0) {
    newIndex = (newIndex % total + total) % total;
    setFocusArena(newIndex);
    renderWindow->Render();
  }
}

void Renderer::focusMoveLeft() {
  // In xiao-only mode, there's only one arena - just re-focus
  if (inXiaoOnlyMode) {
    focusMode = true;
    setFocusArena(0);
    renderWindow->Render();
    return;
  }

  if (evalResults.pathList.empty()) {
    return;
  }
  int total = static_cast<int>(evalResults.pathList.size());
  if (total <= 1) {
    return;
  }
  focusMode = true;
  int columns = static_cast<int>(std::ceil(std::sqrt(total)));
  int rows = static_cast<int>(std::ceil(static_cast<scalar>(total) / static_cast<scalar>(columns)));
  int row = focusArenaIndex / columns;
  int col = focusArenaIndex % columns;
  int startRow = row;
  do {
    row = (row + rows - 1) % rows;
    int candidate = row * columns + col;
    if (candidate < total) {
      focusArenaIndex = candidate;
      setFocusArena(focusArenaIndex);
      renderWindow->Render();
      return;
    }
  } while (row != startRow);
  setFocusArena(focusArenaIndex);
  renderWindow->Render();
}

void Renderer::focusMoveRight() {
  // In xiao-only mode, there's only one arena - just re-focus
  if (inXiaoOnlyMode) {
    focusMode = true;
    setFocusArena(0);
    renderWindow->Render();
    return;
  }

  if (evalResults.pathList.empty()) {
    return;
  }
  int total = static_cast<int>(evalResults.pathList.size());
  if (total <= 1) {
    return;
  }
  focusMode = true;
  int columns = static_cast<int>(std::ceil(std::sqrt(total)));
  int rows = static_cast<int>(std::ceil(static_cast<scalar>(total) / static_cast<scalar>(columns)));
  int row = focusArenaIndex / columns;
  int col = focusArenaIndex % columns;
  int startRow = row;
  do {
    row = (row + 1) % rows;
    int candidate = row * columns + col;
    if (candidate < total) {
      focusArenaIndex = candidate;
      setFocusArena(focusArenaIndex);
      renderWindow->Render();
      return;
    }
  } while (row != startRow);
  setFocusArena(focusArenaIndex);
  renderWindow->Render();
}

void Renderer::focusMoveUp() {
  // In xiao-only mode, there's only one arena - just re-focus
  if (inXiaoOnlyMode) {
    focusMode = true;
    setFocusArena(0);
    renderWindow->Render();
    return;
  }

  if (evalResults.pathList.empty()) {
    return;
  }
  int total = static_cast<int>(evalResults.pathList.size());
  if (total <= 1) {
    return;
  }
  focusMode = true;
  int columns = static_cast<int>(std::ceil(std::sqrt(total)));
  int row = focusArenaIndex / columns;
  int col = focusArenaIndex % columns;
  int startCol = col;
  do {
    col = (col + 1) % columns;
    int candidate = row * columns + col;
    if (candidate < total) {
      focusArenaIndex = candidate;
      setFocusArena(focusArenaIndex);
      renderWindow->Render();
      return;
    }
  } while (col != startCol);
  setFocusArena(focusArenaIndex);
  renderWindow->Render();
}

void Renderer::focusMoveDown() {
  // In xiao-only mode, there's only one arena - just re-focus
  if (inXiaoOnlyMode) {
    focusMode = true;
    setFocusArena(0);
    renderWindow->Render();
    return;
  }

  if (evalResults.pathList.empty()) {
    return;
  }
  int total = static_cast<int>(evalResults.pathList.size());
  if (total <= 1) {
    return;
  }
  focusMode = true;
  int columns = static_cast<int>(std::ceil(std::sqrt(total)));
  int row = focusArenaIndex / columns;
  int col = focusArenaIndex % columns;
  int startCol = col;
  do {
    col = (col + columns - 1) % columns;
    int candidate = row * columns + col;
    if (candidate < total) {
      focusArenaIndex = candidate;
      setFocusArena(focusArenaIndex);
      renderWindow->Render();
      return;
    }
  } while (col != startCol);
  setFocusArena(focusArenaIndex);
  renderWindow->Render();
}

void Renderer::setFocusArena(int arenaIdx) {
  vtkRenderer* activeRenderer = renderWindow->GetRenderers()->GetFirstRenderer();
  if (!activeRenderer) {
    return;
  }

  vec3 offset(0.0f, 0.0f, 0.0f);
  scalar focusZ = 0.0f;

  // Handle xiao-only mode where we have a single arena at origin
  if (inXiaoOnlyMode && !blackboxAircraftStates.empty()) {
    focusArenaIndex = 0;
    // Use a focal point near the center of the flight data
    if (!blackboxAircraftStates.empty()) {
      // Calculate centroid of visible blackbox states for better focus
      vec3 centroid(0.0f, 0.0f, 0.0f);
      for (const auto& state : blackboxAircraftStates) {
        centroid += state.getPosition();
      }
      centroid /= static_cast<scalar>(blackboxAircraftStates.size());
      focusZ = centroid[2];
      offset = vec3(centroid[0], centroid[1], 0.0f);
    }
  } else {
    if (evalResults.pathList.empty()) {
      return;
    }

    int total = static_cast<int>(evalResults.pathList.size());
    if (total == 0) {
      return;
    }

    arenaIdx = (arenaIdx % total + total) % total;
    focusArenaIndex = arenaIdx;

    offset = renderingOffset(arenaIdx);
    if (arenaIdx < static_cast<int>(evalResults.pathList.size()) && !evalResults.pathList[arenaIdx].empty()) {
      focusZ = evalResults.pathList[arenaIdx].front().start[2];
    }
  }

  // ⛔ 041 P2-3 — anchor the camera to `focusZ`, the arena's own display
  // altitude, NOT to offset[2].
  //
  // `focusZ` was already being computed in BOTH branches above and then thrown
  // away: the camera used offset[2], which `renderingOffset` returns as 0
  // because the tile layout is x/y only. So the focal point sat at a fixed 10 m
  // above GROUND regardless of where the flight actually was. That was 15 m low
  // when the virtual origin rendered at 25 m AGL, and 041 moved it to 55 m,
  // making it 45 m low — the operator noticed 'f' aiming under the action.
  //
  // Using focusZ restores the evident intent and makes the framing track the
  // frame: the relative geometry (focal point 10 m above the arena, camera 100 m
  // above it) is unchanged, so the view looks the same, but it now follows
  // SIM_INITIAL_ALTITUDE instead of silently going stale the next time the
  // world frame moves.
  scalar camX = offset[0] - static_cast<scalar>(70.0f);
  scalar camY = offset[1] - static_cast<scalar>(10.0f);
  scalar camZ = focusZ - static_cast<scalar>(100.0f);

  focusCameraPosition = {camX, camY, camZ};
  focusCameraFocalPoint = {offset[0], offset[1], focusZ - static_cast<scalar>(10.0f)};
  focusCameraViewUp = {0.0f, 0.0f, -1.0f};

  vtkCamera* camera = activeRenderer->GetActiveCamera();
  if (camera) {
    camera->SetPosition(focusCameraPosition[0], focusCameraPosition[1], focusCameraPosition[2]);
    camera->SetFocalPoint(focusCameraFocalPoint[0], focusCameraFocalPoint[1], focusCameraFocalPoint[2]);
    camera->SetViewUp(focusCameraViewUp[0], focusCameraViewUp[1], focusCameraViewUp[2]);
    activeRenderer->ResetCameraClippingRange();
  }
  updateArenaCylinder();   // 041 P2-3 — follows the focused arena
}

// 041 P2-3 — the containment cylinder for the FOCUSED arena.
//
// Visibility rule (operator 2026-08-18): focus mode AND playback active. So it
// appears when an animation starts on a focused arena and vanishes on the next
// generation — because loading a generation clears `focusMode`, which this
// reads. Nothing else has to remember to hide it.
//
// ⚠️ ONE cylinder, not one per arena. The first cut drew all 294 translucent
// tubes every frame and that was the render cost the operator hit; the arena is
// only meaningful for the scenario actually being watched.
//
// Geometry from the dmp's RECORDED FlightArena, never the live .ini — the arena
// moved five times during 041, and a replay drawing today's config around a
// week-old flight would be confidently wrong while LOOKING right.
//
// FRAME: the checkerboard sits at display z = 0 = ground and every position was
// shifted by += SIM_INITIAL_ALTITUDE at load, so display_z = -AGL exactly and
// the bounds need no conversion. If that ever stops holding, the cylinder
// visibly detaches from the checkerboard — which is why it is drawn against the
// ground plane rather than floated.
void Renderer::updateArenaCylinder() {
  if (!arenaCylinders || !arenaRings) return;
  arenaCylinders->RemoveAllInputs();
  arenaRings->RemoveAllInputs();

  const auto& fa = evalResults.runConfig.flightArena;
  const bool show = focusMode && isPlaybackActive
                    && !evalResults.pathList.empty()
                    && focusArenaIndex >= 0
                    && focusArenaIndex < static_cast<int>(evalResults.pathList.size())
                    && fa.radius_m > 0.0f
                    && fa.ceiling_agl_m > fa.floor_agl_m;

  if (!show) {
    // An AppendPolyData with no inputs errors rather than drawing nothing, so
    // keep the pipeline valid with an empty mesh and hide the actors.
    vtkNew<vtkPolyData> empty;
    arenaCylinders->AddInputData(empty);
    arenaRings->AddInputData(empty);
    arenaCylinders->Update();
    arenaRings->Update();
    if (arenaActor) arenaActor->SetVisibility(false);
    if (arenaRingActor) arenaRingActor->SetVisibility(false);
    return;
  }

  const vec3 offset = renderingOffset(focusArenaIndex);
  const double heightM = static_cast<double>(fa.ceiling_agl_m - fa.floor_agl_m);
  const double midZ = -0.5 * static_cast<double>(fa.ceiling_agl_m + fa.floor_agl_m);

  // The wall — open tube, barely there.
  vtkNew<vtkCylinderSource> cyl;
  cyl->SetRadius(static_cast<double>(fa.radius_m));
  cyl->SetHeight(heightM);
  cyl->SetResolution(48);
  cyl->CappingOff();          // caps would curtain off the view from outside
  cyl->SetCenter(0.0, 0.0, 0.0);
  vtkNew<vtkTransform> xf;                  // cylinder is Y-aligned; arena axis is world Z
  xf->Translate(offset[0], offset[1], midZ);
  xf->RotateX(90.0);
  vtkNew<vtkTransformPolyDataFilter> xff;
  xff->SetTransform(xf);
  xff->SetInputConnection(cyl->GetOutputPort());
  xff->Update();
  arenaCylinders->AddInputConnection(xff->GetOutputPort());

  // Floor and ceiling as SOLID circle outlines, in their own high-opacity
  // actor. These two bounds are what actually terminate a scenario, so they
  // have to read clearly; the wall only ends one egress in three.
  for (double aglRing : {static_cast<double>(fa.floor_agl_m),
                         static_cast<double>(fa.ceiling_agl_m)}) {
    vtkNew<vtkRegularPolygonSource> circle;
    circle->SetNumberOfSides(72);
    circle->SetRadius(static_cast<double>(fa.radius_m));
    circle->SetCenter(offset[0], offset[1], -aglRing);
    circle->SetNormal(0.0, 0.0, 1.0);
    circle->GeneratePolygonOff();   // outline, not a filled disc
    vtkNew<vtkTubeFilter> ringTube; // give the outline real thickness
    ringTube->SetInputConnection(circle->GetOutputPort());
    // 0.225 m, halved from 0.45 (operator 2026-08-18): at full width the two
    // rings dominated the scene they exist to frame. Only the RINGS changed —
    // the wall keeps its own opacity and geometry.
    ringTube->SetRadius(0.225);
    ringTube->SetNumberOfSides(8);
    ringTube->CappingOn();
    ringTube->Update();
    arenaRings->AddInputConnection(ringTube->GetOutputPort());
  }

  arenaCylinders->Update();
  arenaRings->Update();
  if (arenaActor) arenaActor->SetVisibility(true);
  if (arenaRingActor) arenaRingActor->SetVisibility(true);
}

void Renderer::hideStopwatch() {
  if (stopwatchActor && stopwatchTimeActor) {
    vtkRenderer* renderer = vtkRenderer::SafeDownCast(renderWindow->GetRenderers()->GetFirstRenderer());
    if (renderer) {
      renderer->RemoveActor2D(stopwatchActor);
      renderer->RemoveActor2D(stopwatchTimeActor);
      if (controlOutlineActor && controlStickActor && throttleFillActor) {
        renderer->RemoveActor2D(controlOutlineActor);
        renderer->RemoveActor2D(controlStickActor);
        renderer->RemoveActor2D(throttleFillActor);
        if (controlSourceActor) {
          renderer->RemoveActor2D(controlSourceActor);
        }
      }
      if (attitudeSkyActor && attitudeGroundActor && attitudeOutlineActor) {
        renderer->RemoveActor2D(attitudeSkyActor);
        renderer->RemoveActor2D(attitudeGroundActor);
        renderer->RemoveActor2D(attitudeOutlineActor);
      }
      if (velocityActor) {
        renderer->RemoveActor2D(velocityActor);
      }
    }
    // 037 P-O12 — hide the score HUD + chase glyph with the rest of the HUD
    // (arena flip / playback stop). They're visibility-toggled (re-enabled each
    // frame by updateControlsOverlay during playback), so VisibilityOff here.
    if (scoreValueActor) scoreValueActor->VisibilityOff();
    if (multValueActor)  multValueActor->VisibilityOff();
    if (chasePlaneActor) chasePlaneActor->VisibilityOff();
    if (cameraPOVPanelOutline) cameraPOVPanelOutline->SetVisibility(0);
    if (cameraPOVBeaconLeftDot) cameraPOVBeaconLeftDot->SetVisibility(0);
    if (cameraPOVBeaconRightDot) cameraPOVBeaconRightDot->SetVisibility(0);
    if (cameraPOVStatusActor) cameraPOVStatusActor->SetVisibility(0);
    stopwatchVisible = false;
    controlsVisible = false;
  }
}

void Renderer::togglePlaybackAnimation() {
  if (isPlaybackActive) {
    // Stop animation
    isPlaybackActive = false;
    isPlaybackPaused = false;
    totalPausedTime = std::chrono::duration<gp_scalar>::zero();
    if (animationTimerId != 0) {
      renderWindowInteractor->DestroyTimer(animationTimerId);
      animationTimerId = 0;
    }
    std::cout << "Playback animation stopped" << std::endl;
    updateArenaCylinder();   // 041 P2-3 — hides with the animation
    // Re-render full scene using existing data (no S3 fetch)
    renderFullScene();
  } else {
    // Start animation
    isPlaybackActive = true;
    isPlaybackPaused = false;
    totalPausedTime = std::chrono::duration<gp_scalar>::zero();
    animationStartTime = std::chrono::steady_clock::now();
    stopwatchVisible = true;
    controlsVisible = true;
    // 041 P2-3 — appears here: focus + playback is the whole visibility rule,
    // and this is the edge where the second half becomes true.
    updateArenaCylinder();
    
    // Show stopwatch actors (need to get the renderer from the render window)
    vtkRenderer* renderer = vtkRenderer::SafeDownCast(renderWindow->GetRenderers()->GetFirstRenderer());
  if (renderer) {
    renderer->AddActor2D(stopwatchActor);
    renderer->AddActor2D(stopwatchTimeActor);
    renderer->AddActor2D(controlOutlineActor);
    renderer->AddActor2D(controlStickActor);
    renderer->AddActor2D(throttleFillActor);
    renderer->AddActor2D(controlSourceActor);
    renderer->AddActor2D(attitudeSkyActor);
    renderer->AddActor2D(attitudeGroundActor);
    renderer->AddActor2D(attitudeOutlineActor);
    renderer->AddActor2D(velocityActor);
    // 030 M9b — Camera-POV mini-screen overlays (initially invisible
    // until updateCameraPOVMiniPanel populates them with tracker data
    // each frame).
    renderer->AddActor2D(cameraPOVPanelOutline);
    renderer->AddActor2D(cameraPOVBeaconLeftDot);
    renderer->AddActor2D(cameraPOVBeaconRightDot);
    renderer->AddActor2D(cameraPOVStatusActor);
  }

    std::cout << "Real-time playback animation started" << std::endl;
    // Start with first animation frame
    updatePlaybackAnimation();
  }
}

void Renderer::pausePlaybackAnimation() {
  if (isPlaybackActive && !isPlaybackPaused) {
    isPlaybackPaused = true;
    pauseStartTime = std::chrono::steady_clock::now();
    std::cout << "Animation paused for camera interaction" << std::endl;
  }
}

void Renderer::resumePlaybackAnimation() {
  if (isPlaybackActive && isPlaybackPaused) {
    auto pauseDuration = std::chrono::steady_clock::now() - pauseStartTime;
    totalPausedTime += pauseDuration;
    isPlaybackPaused = false;
    std::cout << "Animation resumed after camera interaction" << std::endl;
    // Restart the animation timer
    updatePlaybackAnimation();
  }
}

void Renderer::updatePlaybackAnimation() {
  if (!isPlaybackActive) return;
  
  // Skip updates while paused
  if (isPlaybackPaused) return;
  
  // 040 T065a — the transport cursor is authoritative while paused. While
  // playing it TRACKS the wall clock, which is what makes unpausing seamless:
  // there is no separate "where were we" to reconcile.
  scalar elapsed;
  if (transportPaused) {
    elapsed = cursorSec;
  } else {
    auto currentTime = std::chrono::steady_clock::now();
    auto totalElapsed = currentTime - animationStartTime;
    auto effectiveElapsed = totalElapsed - totalPausedTime;
    elapsed = static_cast<scalar>(std::chrono::duration_cast<std::chrono::milliseconds>(effectiveElapsed).count()) / static_cast<scalar>(1000.0f);
    cursorSec = elapsed;
  }
  
  // Path always drives the timing - find longest path duration across all arenas
  scalar primaryDuration = 0.0f;
  int maxArenas = evalResults.pathList.size();
  // 037 P4 clock-stop-at-focus 2026-06-09: in focus mode the global clock
  // used to run to the LONGEST arena's duration, so a focused short path
  // (e.g. 10s) froze on screen while the clock ticked on to the longest
  // arena (e.g. 40s+). When focused, the stop condition must be the
  // FOCUSED arena's own duration, not the global max. Non-focus
  // (all-arenas) behavior is unchanged: we still take the max over every
  // arena. Exiting focus mode (focusMode=false) restores that full-
  // duration playback automatically since this scan reverts to all arenas.
  for (int i = 0; i < maxArenas; i++) {
    if (focusMode && i != focusArenaIndex) {
      continue;  // focus mode: only the focused arena drives the clock
    }
    if (!evalResults.pathList[i].empty()) {
      // Path is pure geometry now — derive duration from AircraftState timestamps
      // Use last aircraft state time as proxy for path duration
      if (i < static_cast<int>(statesByScenario.size()) && !statesByScenario[i].empty()) {
        scalar stateDuration = static_cast<scalar>(statesByScenario[i].back().getSimTimeMsec()) / static_cast<scalar>(1000.0f);
        primaryDuration = std::max(primaryDuration, stateDuration);
      }
    }
  }

  // In xiao-only mode, use blackbox data duration instead
  if (inXiaoOnlyMode && primaryDuration == 0.0f && !blackboxAircraftStates.empty()) {
    scalar blackboxStartTime = static_cast<scalar>(blackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f);
    scalar blackboxEndTime = static_cast<scalar>(blackboxAircraftStates.back().getSimTimeMsec()) / static_cast<scalar>(1000000.0f);
    primaryDuration = blackboxEndTime - blackboxStartTime;
  }
  
  // Use real-time playback - elapsed seconds = simulation seconds
  scalar currentSimTime = elapsed;
  
  // Update stopwatch
  if (stopwatchVisible) {
    updateStopwatch(currentSimTime);
  }
  
  // Update control HUD alongside stopwatch
  if (controlsVisible) {
    updateControlsOverlay(currentSimTime);
  }
  
  // Check if animation is complete. 037 P4: primaryDuration is now the
  // focused arena's duration when focusMode is on (see scan above), so in
  // focus mode this stops when the focused path ends rather than at the
  // global max. Behavior choice = HOLD-AT-END, not loop: we clamp
  // currentSimTime and clear isPlaybackActive, leaving the last focused
  // frame frozen on screen. This matches the existing all-arenas
  // semantics.
  if (primaryDuration > 0.0 && currentSimTime >= primaryDuration && !transportPaused) {
    currentSimTime = primaryDuration;
    isPlaybackActive = false;
    animationTimerId = 0;
    // Keep stopwatch visible showing final time
    if (stopwatchVisible) {
      updateStopwatch(currentSimTime);
    }
    std::cout << "Playback animation completed (duration: " << primaryDuration << "s"
              << (focusMode ? ", focus mode: focused-arena clock" : "") << ")" << std::endl;
  }

  // 037 P4 instrumentation: start of per-frame STEP/UPDATE work. Times
  // the arena clear + per-arena reveal/geometry build + pipeline Update()
  // calls, i.e. the CPU cost we want to compare focused-vs-all-arenas.
  // The trailing renderWindow->Render() is excluded (counted separately
  // as a render pass). instrPointsPushed below is the render-traffic proxy.
  auto instrStepStart = std::chrono::steady_clock::now();
  long instrFramePoints = 0;  // points pushed this frame (render-traffic proxy)

  // Clear existing data
  this->paths->RemoveAllInputs();
  this->directRabbitData->RemoveAllInputs();
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->directRabbitData->AddInputData(e); }
  this->actuals->RemoveAllInputs();
  this->targetActuals->RemoveAllInputs();  // 030 M9b animation fix
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetActuals->AddInputData(e); }
  this->targetBeaconsLeft->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsLeft->AddInputData(e); }
  this->targetBeaconsRight->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsRight->AddInputData(e); }
  this->chaseCameraFov->RemoveAllInputs();  // 030 M9b.3
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->chaseCameraFov->AddInputData(e); }
  this->segmentGaps->RemoveAllInputs();
  this->blackboxTapes->RemoveAllInputs();
  this->blackboxHighlightTapes->RemoveAllInputs();
  this->xiaoVecArrows->RemoveAllInputs();

  // Always ensure ALL pipelines have at least empty data to prevent VTK pipeline errors
  // This is especially important during animation before any spans are reached
  vtkNew<vtkPolyData> emptyPathData;
  vtkNew<vtkPoints> emptyPathPoints;
  emptyPathData->SetPoints(emptyPathPoints);
  this->paths->AddInputData(emptyPathData);

  vtkNew<vtkPolyData> emptyActualData;
  vtkNew<vtkPoints> emptyActualPoints;
  emptyActualData->SetPoints(emptyActualPoints);
  this->actuals->AddInputData(emptyActualData);

  vtkNew<vtkPolyData> emptySegmentData;
  vtkNew<vtkPoints> emptySegmentPoints;
  emptySegmentData->SetPoints(emptySegmentPoints);
  this->segmentGaps->AddInputData(emptySegmentData);

  vtkNew<vtkPolyData> emptyBlackboxData;
  vtkNew<vtkPoints> emptyBlackboxPoints;
  emptyBlackboxData->SetPoints(emptyBlackboxPoints);
  this->blackboxTapes->AddInputData(emptyBlackboxData);

  vtkNew<vtkPolyData> emptyHighlightData;
  vtkNew<vtkPoints> emptyHighlightPoints;
  emptyHighlightData->SetPoints(emptyHighlightPoints);
  this->blackboxHighlightTapes->AddInputData(emptyHighlightData);

  vtkNew<vtkPolyData> emptyVecData;
  vtkNew<vtkPoints> emptyVecPoints;
  emptyVecData->SetPoints(emptyVecPoints);
  this->xiaoVecArrows->AddInputData(emptyVecData);


  // Render with synchronized time progress
  int renderArenas = (!blackboxAircraftStates.empty()) ? 1 : static_cast<int>(evalResults.pathList.size());

  // In xiao-only mode, skip evalResults iteration if it's empty
  bool hasSimData = !evalResults.pathList.empty() && !statesByScenario.empty();

  for (int i = 0; i < renderArenas; i++) {
    // 030 M9b focus animation 2026-05-08: when focused on a single
    // arena, skip per-arena work for all others. Frame rate at 300
    // arenas was unsmooth — focus mode now animates only the focused
    // arena. Other arenas keep their static-load tape (no clear since
    // we just skip them; AppendPolyData retains last frame's input
    // until next animation tick clears at the top of this function).
    // To re-enable animate-all without changing camera, exit focus
    // mode (existing toggleFocusMode keypress).
    if (focusMode && i != focusArenaIndex) {
      continue;
    }
    vec3 offset = renderingOffset(i);

    std::vector<vec3> p;
    std::vector<vec3> a;
    if (hasSimData && i < static_cast<int>(evalResults.pathList.size())) {
      p = pathToVector(evalResults.pathList[i]);
      a = stateToVector(statesByScenario[i]);
    }
    
    // Filter aircraft states by timestamp (must happen before path reveal)
    std::vector<AircraftState> visibleStates;
    std::vector<vec3> visibleStateVector;
    if (hasSimData && i < static_cast<int>(statesByScenario.size()) && !statesByScenario[i].empty()) {
      for (const auto& state : statesByScenario[i]) {
        scalar stateTime = static_cast<scalar>(state.getSimTimeMsec()) / static_cast<scalar>(1000.0f);
        if (stateTime <= currentSimTime) {
          visibleStates.push_back(state);
        }
      }
      if (!visibleStates.empty()) {
        visibleStateVector = stateToVector(visibleStates);
      }
    }

    // 030 M9b animation fix — mode-aware reveal logic. Three modes:
    //   A) Pathgen (existing): rabbit-odometer-driven red-path reveal
    //      + chase tape reveal + chase→rabbit-position blue segments
    //   B) Tracker (new):      red path HIDDEN (chase doesn't follow
    //      it semantically; magenta target tape IS the source-of-truth
    //      reference) + chase tape reveal + target tape reveal
    //      (index-parallel to chase) + chase→target blue segments
    //   C) Xiao-only:          handled below by blackbox branch;
    //      hasSimData = false ⇒ this whole block adds empty data
    //
    // For both A and B, chase tape reveal is identical
    // (visibleStates already filtered above by simTimeMsec).

    const bool tracker_scenario_has_target =
        this->isTrackerMode_
        && i < static_cast<int>(targetsByScenario.size())
        && !targetsByScenario[i].empty();

    // ---- Path reveal (red rabbit path) ----
    // Tracker mode: visiblePathVector stays empty — no red dots. The
    // pathList exists in the v=2 dmp for renderer-pipeline compat but
    // is not semantically meaningful (chase doesn't follow it; magenta
    // target tape is the actual source-of-truth reference). Operator
    // routing 2026-05-08: hide rather than show as decoration.
    std::vector<vec3> visiblePathVector;
    if (!tracker_scenario_has_target
        && hasSimData && i < static_cast<int>(evalResults.pathList.size())
               && !evalResults.pathList[i].empty()) {
      // Pathgen mode (existing): walk forward until
      // distanceFromStart > rabbitOdometer.
      scalar rabbitOdo = 0.0f;
      if (!visibleStates.empty()) {
        rabbitOdo = static_cast<scalar>(visibleStates.back().getRabbitOdometer());
      }
      const auto& fullPath = evalResults.pathList[i];
      size_t numPointsToShow = 0;
      for (size_t pi = 0; pi < fullPath.size(); pi++) {
        if (fullPath[pi].distanceFromStart <= rabbitOdo) {
          numPointsToShow = pi + 1;
        } else {
          break;
        }
      }
      if (numPointsToShow == 0 && rabbitOdo > 0.0f) numPointsToShow = 1;

      std::vector<Path> visiblePath(fullPath.begin(), fullPath.begin() + numPointsToShow);
      if (!visiblePath.empty()) {
        visiblePathVector = pathToVector(visiblePath);
      }
    }
    // Always add path data (empty if no visible path) to prevent VTK warnings
    this->paths->AddInputData(createPointSet(offset, visiblePathVector));

    // ---- Chase tape reveal (mode-agnostic) ----
    this->actuals->AddInputData(createTapeSet(offset, visibleStateVector,
      visibleStates.empty() ? std::vector<vec3>() : stateToOrientation(visibleStates)));

    // ---- Tracker-mode target tape reveal (NEW) ----
    // 047 fix: statesByScenario[i] prepends initialState at slot 0, so
    // states[j + 1] <-> targets[j] <-> cams[j] (matching updateCameraPOVMiniPanel).
    // When visibleStates has k entries (states[0..k-1]), ticks 0..k-2 have elapsed.
    std::vector<CopiedTargetSample> visibleTargets;
    if (tracker_scenario_has_target) {
      const auto& fullTargets = targetsByScenario[i];
      const size_t tickCount = (visibleStates.size() > 1)
          ? (visibleStates.size() - 1)
          : (visibleStates.empty() ? 0 : 1);
      size_t n = std::min(tickCount, fullTargets.size());
      visibleTargets.assign(fullTargets.begin(), fullTargets.begin() + n);
      if (!visibleTargets.empty()) {
        std::vector<vec3> targetPositions = targetSamplesToVector(visibleTargets);
        std::vector<vec3> targetOrientations = targetSamplesToOrientation(visibleTargets);
        this->targetActuals->AddInputData(
            createTapeSet(offset, targetPositions, targetOrientations));
        // 030 M9b.2 — Beacon trail revealed in lockstep with target tape.
        std::vector<vec3> beaconLeftWorld = targetSamplesToBeaconPositions(visibleTargets, kBeaconLeftMountBody);
        std::vector<vec3> beaconRightWorld = targetSamplesToBeaconPositions(visibleTargets, kBeaconRightMountBody);
        this->targetBeaconsLeft->AddInputData(createPointSet(offset, beaconLeftWorld));
        this->targetBeaconsRight->AddInputData(createPointSet(offset, beaconRightWorld));
        // 030 M9b.3 / 047 — Exact equidistant+vignette FOV cap at the matching tick.
        // stateIdx = visibleStates.size() - 1; camIdx = (stateIdx > 0) ? stateIdx - 1 : 0.
        if (i < static_cast<int>(camsByScenario.size())
            && !camsByScenario[i].empty()
            && !visibleStates.empty()) {
          const size_t stateIdx = visibleStates.size() - 1;
          const size_t camIdx = std::min(
              (stateIdx > 0) ? (stateIdx - 1) : static_cast<size_t>(0),
              camsByScenario[i].size() - 1);
          const auto& latestCam = camsByScenario[i][camIdx];
          const size_t orientStateIdx = std::min(camIdx + 1, statesByScenario[i].size() - 1);
          const gp_quat chaseQVal = statesByScenario[i][orientStateIdx].getOrientation();
          this->chaseCameraFov->AddInputData(
              createFovPyramidLines(offset, latestCam, static_cast<gp_scalar>(10.0f), &chaseQVal));
        }
      }
    }

    // ---- Blue segments: chase→target (tracker) or chase→rabbit (pathgen) ----
    if (tracker_scenario_has_target && !visibleTargets.empty() && !visibleStates.empty()) {
      // Tracker mode: chase position → target.position per tick.
      this->segmentGaps->AddInputData(
          createSegmentSetToTarget(offset, visibleStates, visibleTargets));
    } else if (hasSimData && i < static_cast<int>(evalResults.pathList.size())
               && !visibleStates.empty() && !evalResults.pathList[i].empty()) {
      // Pathgen mode (existing): chase → rabbit position from
      // AircraftState.getRabbitPosition(); validates path-index reference.
      std::vector<vec3> fullPathVector = pathToVector(evalResults.pathList[i]);
      std::vector<AircraftState> validStates;
      for (const auto& state : visibleStates) {
        if (state.getThisPathIndex() < fullPathVector.size()) {
          validStates.push_back(state);
        }
      }
      if (!validStates.empty()) {
        this->segmentGaps->AddInputData(createSegmentSet(offset, validStates, fullPathVector));
      } else {
        std::vector<AircraftState> emptyStates;
        std::vector<vec3> emptyPath;
        this->segmentGaps->AddInputData(createSegmentSet(offset, emptyStates, emptyPath));
      }
    } else {
      // No-data fallback: empty segment data prevents VTK pipeline warnings.
      std::vector<AircraftState> emptyStates;
      std::vector<vec3> emptyPath;
      this->segmentGaps->AddInputData(createSegmentSet(offset, emptyStates, emptyPath));
    }
    
    // Add blackbox data to first arena only (with animation)
    if (i == 0 && !blackboxAircraftStates.empty()) {
      vec3 blackboxOffset = offset;
      std::vector<vec3> a_bb = stateToVector(blackboxAircraftStates);

      // Calculate blackbox progress to sync with path timing (used for all blackbox/xiao animation)
      scalar blackboxProgress = static_cast<scalar>(1.0f); // Default to show all
      if (!blackboxAircraftStates.empty()) {
        // The blackbox test data starts at some offset but should sync with path time 0
        // Simply use the blackbox duration and sync with currentSimTime
        scalar blackboxStartTime = static_cast<scalar>(blackboxAircraftStates.front().getSimTimeMsec());
        scalar blackboxEndTime = static_cast<scalar>(blackboxAircraftStates.back().getSimTimeMsec());
        scalar blackboxDuration = (blackboxEndTime - blackboxStartTime) / static_cast<scalar>(1000000.0f); // Convert microseconds to seconds

        if (blackboxDuration > static_cast<scalar>(0.0f)) {
          // Blackbox animates synchronized with path: both start at currentSimTime=0
          blackboxProgress = std::min(static_cast<scalar>(1.0f), currentSimTime / blackboxDuration);
        }
      }

      if (a_bb.size() >= 2) {

        if (inXiaoMode && !testSpans.empty() && !showingFullFlight) {
          // Exact timestamp filter so chase tape tip stays 1:1 locked to M2
          // target ribbon, 3D FOV dome apex, and FPV HUD at every tick/step.
          std::vector<AircraftState> visibleSpanBbStates;
          const scalar bbStartSec = static_cast<scalar>(blackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f);
          for (const auto& st : blackboxAircraftStates) {
            const scalar relSec = static_cast<scalar>(st.getSimTimeMsec()) / static_cast<scalar>(1000000.0f) - bbStartSec;
            if (relSec <= currentSimTime) {
              visibleSpanBbStates.push_back(st);
            }
          }
          if (visibleSpanBbStates.size() >= 2) {
            this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, stateToVector(visibleSpanBbStates), stateToOrientation(visibleSpanBbStates)));
          }
          blackboxActor->GetProperty()->SetOpacity(1.0);
          blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
        } else if (inXiaoMode && showingFullFlight && !testSpans.empty()) {
          // For full flight mode, filter full flight blackbox data by time
          scalar fullStartTime = static_cast<scalar>(fullBlackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f); // microseconds to seconds
          std::vector<AircraftState> visibleFullStates;

          for (const auto& state : fullBlackboxAircraftStates) {
            scalar stateTime = static_cast<scalar>(state.getSimTimeMsec()) / static_cast<scalar>(1000000.0f); // microseconds to seconds
            scalar relativeTime = stateTime - fullStartTime; // normalize to start at 0
            if (relativeTime <= currentSimTime) {
              visibleFullStates.push_back(state);
            }
          }

          if (visibleFullStates.size() >= 2) {
            std::vector<vec3> visibleFullVector = stateToVector(visibleFullStates);
            this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, visibleFullVector, stateToOrientation(visibleFullStates)));
            blackboxActor->GetProperty()->SetOpacity(0.25);
            blackboxActor->GetBackfaceProperty()->SetOpacity(0.25);

            // Animate highlighted test spans with time-based filtering
            for (const TestSpan& span : testSpans) {
              size_t startIdx = std::min(span.startIndex, fullBlackboxAircraftStates.size());
              size_t endIdx = std::min(span.endIndex + 1, fullBlackboxAircraftStates.size());

              if (startIdx < endIdx && startIdx < fullBlackboxAircraftStates.size()) {
                std::vector<AircraftState> spanStates;
                for (size_t j = startIdx; j < endIdx; j++) {
                  spanStates.push_back(fullBlackboxAircraftStates[j]);
                }
                
                // Filter span states by time
                std::vector<AircraftState> visibleSpanStates;
                for (const auto& state : spanStates) {
                  scalar stateTime = static_cast<scalar>(state.getSimTimeMsec()) / static_cast<scalar>(1000000.0f); // microseconds to seconds
                  scalar relativeTime = stateTime - fullStartTime; // use full flight start time
                  if (relativeTime <= currentSimTime) {
                    visibleSpanStates.push_back(state);
                  }
                }
                
                if (visibleSpanStates.size() >= 2) {
                  std::vector<vec3> visibleSpanVector = stateToVector(visibleSpanStates);
                  this->blackboxHighlightTapes->AddInputData(createTapeSet(blackboxOffset, visibleSpanVector, stateToOrientation(visibleSpanStates)));
                }
              }
            }
          }
        } else {
          // Standard blackbox mode with time-based filtering
          std::vector<AircraftState> visibleBlackboxStates;
          scalar blackboxStartTime = static_cast<scalar>(blackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f); // microseconds to seconds
          
          for (const auto& state : blackboxAircraftStates) {
            scalar stateTime = static_cast<scalar>(state.getSimTimeMsec()) / static_cast<scalar>(1000000.0f); // microseconds to seconds
            scalar relativeTime = stateTime - blackboxStartTime; // normalize to start at 0
            if (relativeTime <= currentSimTime) {
              visibleBlackboxStates.push_back(state);
            }
          }
          
          if (visibleBlackboxStates.size() >= 2) {
            std::vector<vec3> visibleBlackboxVector = stateToVector(visibleBlackboxStates);
            this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, visibleBlackboxVector, stateToOrientation(visibleBlackboxStates)));
            blackboxActor->GetProperty()->SetOpacity(1.0);
            blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
          }
        }
      }

      // Render goal path from rabbit points in xiao-only mode (with time-based animation)
      if (inXiaoOnlyMode && showingFullFlight && !testSpans.empty() && !fullBlackboxAircraftStates.empty()) {
        // ALL-FLIGHT MODE: Render each span's path progressively as animation reaches it
        scalar fullStartTime = static_cast<scalar>(fullBlackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f);

        for (size_t spanIdx = 0; spanIdx < testSpans.size(); spanIdx++) {
          const TestSpan& span = testSpans[spanIdx];

          // Get span start/end times from the blackbox states
          size_t startIdx = std::min(span.startIndex, fullBlackboxAircraftStates.size());
          size_t endIdx = std::min(span.endIndex, fullBlackboxAircraftStates.size());

          if (startIdx >= fullBlackboxAircraftStates.size()) continue;

          scalar spanStartTime = static_cast<scalar>(fullBlackboxAircraftStates[startIdx].getSimTimeMsec()) / static_cast<scalar>(1000000.0f) - fullStartTime;
          scalar spanEndTime = static_cast<scalar>(fullBlackboxAircraftStates[endIdx].getSimTimeMsec()) / static_cast<scalar>(1000000.0f) - fullStartTime;
          scalar spanDuration = spanEndTime - spanStartTime;

          // Skip spans we haven't reached yet
          if (currentSimTime < spanStartTime) continue;

          // Calculate progress through this span (0.0 to 1.0)
          scalar spanProgress = 1.0f;  // Default to fully visible if past end
          if (spanDuration > 0.0f && currentSimTime < spanEndTime) {
            spanProgress = (currentSimTime - spanStartTime) / spanDuration;
          }

          // Calculate path offset: actual aircraft position at span start
          vec3 pathOffset(0.0f, 0.0f, 0.0f);
          if (startIdx < fullBlackboxAircraftStates.size()) {
            pathOffset = fullBlackboxAircraftStates[startIdx].getPosition();
          }

          // Render this span's rabbit path with progress
          if (spanIdx < xiaoSpanData.size()) {
            const std::vector<vec3>& rabbitPoints = xiaoSpanData[spanIdx].rabbitPoints;
            if (!rabbitPoints.empty()) {
              // Calculate how many points to show based on span progress
              size_t numPointsToShow = static_cast<size_t>(rabbitPoints.size() * spanProgress);
              if (numPointsToShow == 0 && spanProgress > 0.0f) numPointsToShow = 1;
              if (numPointsToShow > rabbitPoints.size()) numPointsToShow = rabbitPoints.size();

              // Transform rabbit points to absolute coordinates
              std::vector<vec3> absoluteRabbitPoints;
              for (size_t ptIdx = 0; ptIdx < numPointsToShow; ptIdx++) {
                vec3 rawPt = rabbitPoints[ptIdx];
                rawPt[2] -= SIM_INITIAL_ALTITUDE;  // Remove simulation Z offset
                absoluteRabbitPoints.push_back(rawPt + pathOffset);
              }

              this->paths->AddInputData(createPointSet(blackboxOffset, absoluteRabbitPoints));
            }
          }
        }
      } else if (inXiaoOnlyMode && currentTestIndex >= 0 && currentTestIndex < static_cast<int>(xiaoSpanData.size())) {
        // SINGLE SPAN MODE: Render current test span only
        const SpanData& sp = xiaoSpanData[currentTestIndex];
        const std::vector<vec3>& rabbitPoints = sp.rabbitPoints;
        const std::vector<unsigned long>& rabbitTimes = sp.rabbitTimesMs;
        if (!rabbitPoints.empty()) {
          // Match tick count by timestamp when available so target ribbon,
          // wingtip beacons, 3D FOV dome, error bars, and FPV HUD stay locked
          // to the exact same tick (falls back to blackboxProgress if no times).
          size_t numPointsToShow = 0;
          if (rabbitTimes.size() == rabbitPoints.size()) {
            const scalar tMs = currentSimTime * static_cast<scalar>(1000.0f);
            for (size_t k = 0; k < rabbitTimes.size(); ++k) {
              if (static_cast<scalar>(rabbitTimes[k]) > tMs) break;
              numPointsToShow = k + 1;
            }
            if (numPointsToShow == 0) numPointsToShow = 1;
          } else {
            numPointsToShow = static_cast<size_t>(rabbitPoints.size() * blackboxProgress);
            if (numPointsToShow == 0 && blackboxProgress > 0.0f) numPointsToShow = 1;
            if (numPointsToShow > rabbitPoints.size()) numPointsToShow = rabbitPoints.size();
          }

          std::vector<vec3> visibleRabbitPoints(rabbitPoints.begin(), rabbitPoints.begin() + numPointsToShow);

          if (sp.isM2 && sp.directRabbitPoints.size() >= 2 &&
              sp.targetQuats.size() == sp.directRabbitPoints.size()) {
            // 047 M2 live playback: virtual target ribbon + wingtip beacons +
            // 3D camera FOV dome (toggled by 'd') in lockstep with FPV HUD.
            const size_t nVis = std::min(numPointsToShow, sp.directRabbitPoints.size());
            std::vector<vec3> visTargetPts(sp.directRabbitPoints.begin(),
                                           sp.directRabbitPoints.begin() + nVis);
            std::vector<vec3> targetOrients;
            std::vector<vec3> beaconLeftPts;
            std::vector<vec3> beaconRightPts;
            targetOrients.reserve(nVis);
            beaconLeftPts.reserve(nVis);
            beaconRightPts.reserve(nVis);
            for (size_t k = 0; k < nVis; ++k) {
              const quat& q = sp.targetQuats[k];
              targetOrients.push_back(q * vec3(0.0f, 1.0f, 0.0f));
              beaconLeftPts.push_back(visTargetPts[k] + q * kBeaconLeftMountBody);
              beaconRightPts.push_back(visTargetPts[k] + q * kBeaconRightMountBody);
            }
            if (visTargetPts.size() >= 2) {
              this->targetActuals->AddInputData(
                  createTapeSet(blackboxOffset, visTargetPts, targetOrients));
            }
            if (!beaconLeftPts.empty()) {
              this->targetBeaconsLeft->AddInputData(createPointSet(blackboxOffset, beaconLeftPts));
              this->targetBeaconsRight->AddInputData(createPointSet(blackboxOffset, beaconRightPts));
            }
            if (!sp.cameraViews.empty() && sp.chaseQuats.size() == sp.cameraViews.size()) {
              const size_t camIdx = std::min(nVis > 0 ? nVis - 1 : 0, sp.cameraViews.size() - 1);
              this->chaseCameraFov->AddInputData(
                  createFovPyramidLines(blackboxOffset, sp.cameraViews[camIdx],
                                        static_cast<gp_scalar>(10.0f), &sp.chaseQuats[camIdx]));
            }
          } else {
            this->paths->AddInputData(createPointSet(blackboxOffset, visibleRabbitPoints));

            // Render direct rabbit positions as large magenta points
            // Ground truth from rabbit=[x,y,z] — cross-check against projected red path
            const std::vector<vec3>& directPts = sp.directRabbitPoints;
            if (!directPts.empty()) {
              size_t numDirectToShow = std::min(numPointsToShow, directPts.size());
              vtkSmartPointer<vtkPoints> directPoints = vtkSmartPointer<vtkPoints>::New();
              vtkSmartPointer<vtkCellArray> directVerts = vtkSmartPointer<vtkCellArray>::New();
              for (size_t di = 0; di < numDirectToShow; di++) {
                vec3 pt = directPts[di] + blackboxOffset;
                vtkIdType pid = directPoints->InsertNextPoint(pt[0], pt[1], pt[2]);
                directVerts->InsertNextCell(1, &pid);
              }
              vtkSmartPointer<vtkPolyData> directPolyData = vtkSmartPointer<vtkPolyData>::New();
              directPolyData->SetPoints(directPoints);
              directPolyData->SetVerts(directVerts);

              this->directRabbitData->AddInputData(directPolyData);
            }
          }

          // Render animated error bars connecting aircraft states to rabbit points.
          // Iterate by RABBIT index (matches red-path reveal rate). For each
          // visible rabbit j, pair with the aircraft state whose timestamp is
          // closest to that rabbit's timestamp. This is robust to the 0.01m
          // coincident-point filter at line ~1955 — on stationary-ish data
          // (bench, hover) many Nav States get dropped, so state-index pairing
          // desyncs from rabbit-index pairing; timestamp pairing stays correct.
          if (numPointsToShow > 0 && !blackboxAircraftStates.empty() &&
              rabbitTimes.size() == rabbitPoints.size()) {
            vtkSmartPointer<vtkPolyData> segmentData = vtkSmartPointer<vtkPolyData>::New();
            vtkSmartPointer<vtkPoints> segmentPoints = vtkSmartPointer<vtkPoints>::New();
            vtkSmartPointer<vtkCellArray> segmentLines = vtkSmartPointer<vtkCellArray>::New();

            // Draw every rabbit (step=1) to match the static end-of-animation
            // view. Earlier logic capped to ~50 lines for clarity; in practice
            // spans are short enough (few hundred rabbits) that drawing all
            // reads fine and stays consistent with the static view.
            size_t step = 1;
            size_t searchStart = 0;  // monotonic advance of state index across iterations

            // NOTE: AircraftState::getSimTimeMsec() actually returns MICROSECONDS
            // (renderer.cc:1977 passes absoluteTimeUs into the field named Msec —
            // historical naming bug). rabbitTimes is in milliseconds. Multiply
            // rabbit ms by 1000 so both sides compare in µs.
            for (size_t j = 0; j < numPointsToShow; j += step) {
              unsigned long tgt_us = rabbitTimes[j] * 1000UL;
              // Advance searchStart until next state is past tgt or end.
              while (searchStart + 1 < blackboxAircraftStates.size() &&
                     blackboxAircraftStates[searchStart + 1].getSimTimeMsec() <= tgt_us) {
                searchStart++;
              }
              size_t stateIdx = searchStart;
              // Pick nearer of [searchStart, searchStart+1]
              if (searchStart + 1 < blackboxAircraftStates.size()) {
                unsigned long t0 = blackboxAircraftStates[searchStart].getSimTimeMsec();
                unsigned long t1 = blackboxAircraftStates[searchStart + 1].getSimTimeMsec();
                if ((tgt_us > t0 ? tgt_us - t0 : t0 - tgt_us) >
                    (tgt_us > t1 ? tgt_us - t1 : t1 - tgt_us)) {
                  stateIdx = searchStart + 1;
                }
              }

              vec3 statePos = blackboxAircraftStates[stateIdx].getPosition() + blackboxOffset;
              vec3 rabbitPos = visibleRabbitPoints[j] + blackboxOffset;

              vtkIdType p1 = segmentPoints->InsertNextPoint(statePos[0], statePos[1], statePos[2]);
              vtkIdType p2 = segmentPoints->InsertNextPoint(rabbitPos[0], rabbitPos[1], rabbitPos[2]);

              vtkSmartPointer<vtkLine> line = vtkSmartPointer<vtkLine>::New();
              line->GetPointIds()->SetId(0, p1);
              line->GetPointIds()->SetId(1, p2);
              segmentLines->InsertNextCell(line);
            }

            segmentData->SetPoints(segmentPoints);
            segmentData->SetLines(segmentLines);
            this->segmentGaps->AddInputData(segmentData);
          }
        }
      }

      // Render vec arrows for decode mode only (not xiao-only mode, with time-based animation)
      if (inXiaoMode && !inXiaoOnlyMode && !craftToTargetVectors.empty() && !blackboxAircraftStates.empty()) {
        // Filter vecs by timestamp, same as blackbox states and rabbits
        scalar vecStartTime = static_cast<scalar>(blackboxAircraftStates.front().getSimTimeMsec()) / static_cast<scalar>(1000000.0f);

        for (const auto& timestampedVec : craftToTargetVectors) {
          scalar vecTime = static_cast<scalar>(timestampedVec.timestampUs) / static_cast<scalar>(1000000.0f);
          scalar relativeTime = vecTime - vecStartTime;

          // Only show vecs that have occurred by currentSimTime
          if (relativeTime <= currentSimTime) {
            vec3 vecDir = timestampedVec.vector;
            if (vecDir.norm() > 0.01f) {
              // Find closest aircraft state by time to get position
              scalar closestTimeDiff = std::numeric_limits<scalar>::max();
              vec3 craftPos = blackboxAircraftStates[0].getPosition();

              for (const auto& state : blackboxAircraftStates) {
                scalar stateTime = static_cast<scalar>(state.getSimTimeMsec()) / static_cast<scalar>(1000000.0f);
                scalar stateRelativeTime = stateTime - vecStartTime;
                scalar timeDiff = std::abs(stateRelativeTime - relativeTime);
                if (timeDiff < closestTimeDiff) {
                  closestTimeDiff = timeDiff;
                  craftPos = state.getPosition();
                }
              }

              craftPos = craftPos + blackboxOffset;
              scalar vecLength = vecDir.norm();

              vtkNew<vtkArrowSource> arrowSource;
              arrowSource->SetTipResolution(8);
              arrowSource->SetShaftResolution(8);
              arrowSource->SetShaftRadius(0.1);    // Match blue line thickness (0.1 radius)
              arrowSource->SetTipRadius(0.2);      // Proportional tip thickness
              arrowSource->SetTipLength(0.12);     // Stubbier tip
              arrowSource->Update();

              vtkNew<vtkTransform> transform;
              transform->Translate(craftPos[0], craftPos[1], craftPos[2]);

              vec3 vecNorm = vecDir / vecLength;
              vec3 defaultDir(1.0, 0.0, 0.0);
              vec3 rotAxis = defaultDir.cross(vecNorm);
              scalar rotAxisLen = rotAxis.norm();
              if (rotAxisLen > 0.001f) {
                rotAxis = rotAxis / rotAxisLen;
                scalar dotProd = std::max(-1.0f, std::min(1.0f, defaultDir.dot(vecNorm)));
                scalar angle = std::acos(dotProd) * 180.0f / M_PI;
                transform->RotateWXYZ(angle, rotAxis[0], rotAxis[1], rotAxis[2]);
              }
              // Scale only in X direction (length) to keep shaft/tip thickness absolute
              transform->Scale(vecLength, 1.0, 1.0);

              vtkNew<vtkTransformPolyDataFilter> transformFilter;
              transformFilter->SetInputConnection(arrowSource->GetOutputPort());
              transformFilter->SetTransform(transform);
              transformFilter->Update();

              this->xiaoVecArrows->AddInputData(transformFilter->GetOutput());
            }
          }
        }
      }
    }
  }

  // Update all pipelines
  this->paths->Update();
  this->actuals->Update();
  this->targetActuals->Update();  // 030 M9b
  this->targetBeaconsLeft->Update();   // 030 M9b.2
  this->targetBeaconsRight->Update();  // 030 M9b.2
  this->chaseCameraFov->Update();      // 030 M9b.3
  this->segmentGaps->Update();
  if (!blackboxAircraftStates.empty()) {
    this->blackboxTapes->Update();
    this->blackboxHighlightTapes->Update();
  }

  // Update xiao-specific actors
  if (inXiaoMode) {
    if (this->xiaoVecArrows->GetNumberOfInputConnections(0) > 0) {
      this->xiaoVecArrows->Update();
    }
  }

  // 037 P4 render-traffic proxy: sum the points actually present in each
  // pipeline's output after Update(). This is the geometry pushed toward
  // the GPU/X server this frame and tracks the per-frame render cost that
  // focus mode is meant to shrink. It is NOT the X11 byte count (see the
  // external-tool note below).
  auto addPts = [&instrFramePoints](vtkPolyData* pd) {
    if (pd) instrFramePoints += static_cast<long>(pd->GetNumberOfPoints());
  };
  addPts(this->paths->GetOutput());
  addPts(this->actuals->GetOutput());
  addPts(this->targetActuals->GetOutput());
  addPts(this->targetBeaconsLeft->GetOutput());
  addPts(this->targetBeaconsRight->GetOutput());
  addPts(this->chaseCameraFov->GetOutput());
  addPts(this->segmentGaps->GetOutput());
  if (!blackboxAircraftStates.empty()) {
    addPts(this->blackboxTapes->GetOutput());
    addPts(this->blackboxHighlightTapes->GetOutput());
  }

  // 037 P4: end of STEP/UPDATE timing window (excludes the Render() pass).
  auto instrStepEnd = std::chrono::steady_clock::now();
  double instrStepMs = static_cast<double>(
      std::chrono::duration_cast<std::chrono::microseconds>(instrStepEnd - instrStepStart).count()) / 1000.0;
  instrStepMsSum += instrStepMs;
  if (instrStepMs > instrStepMsMax) instrStepMsMax = instrStepMs;
  instrPointsPushed += instrFramePoints;

  // Render the scene
  renderWindow->Render();
  instrRenderPasses += 1;  // 037 P4: one render pass this frame

  // 037 P4 periodic summary. Prints per-frame STEP/UPDATE CPU (avg + max
  // over the window) and the render-traffic proxy (render passes + avg
  // points pushed). Tagged with the current mode so focused-vs-all-arenas
  // runs can be compared directly from stdout. For TRUE X11 bytes-on-wire
  // (which cannot be measured in-process), wrap the renderer with xtrace:
  //   xtrace -n -o /tmp/renderer.xtrace -- ./renderer <args>
  // then summarize request bytes from the trace; alternatively run
  // x11perf for a baseline, or LD_PRELOAD an XSetAfterFunction /
  // _X11TransBytesWritten interposer to tally bytes per flush. The
  // in-process counters here are a proxy, not the wire byte count.
  instrFrameCount += 1;
  if (instrFrameCount >= kInstrSummaryEveryFrames) {
    double avgMs = instrStepMsSum / static_cast<double>(instrFrameCount);
    double avgPts = static_cast<double>(instrPointsPushed) / static_cast<double>(instrFrameCount);
    std::cout << "[037 P4 instr] mode=" << (focusMode ? "focus" : "all")
              << " arenas=" << renderArenas
              << " frames=" << instrFrameCount
              << " step_ms avg=" << avgMs << " max=" << instrStepMsMax
              << " render_passes=" << instrRenderPasses
              << " pts/frame avg=" << avgPts
              << std::endl;
    instrFrameCount = 0;
    instrStepMsSum = 0.0;
    instrStepMsMax = 0.0;
    instrRenderPasses = 0;
    instrPointsPushed = 0;
  }

  // Continue animation if still active (use one-shot timers like original).
  // 040 T065a — while transport-paused we do NOT re-arm: the frame is static,
  // so a 30 Hz re-render of an unchanging scene is pure waste. Unpausing and
  // stepping both call updatePlaybackAnimation() directly, which restarts the
  // chain.
  if (isPlaybackActive && !transportPaused) {
    animationTimerId = renderWindowInteractor->CreateOneShotTimer(33); // 33ms = ~30fps
  }
}

// ===========================================================================
// 040 T065a/T065b — PLAYBACK TRANSPORT.
//
// See renderer.h for why this is a Stage E dependency rather than polish.
// ===========================================================================

gp_scalar Renderer::deriveTickSeconds() const {
  // Derive from the data rather than assuming 20 Hz, so a step is always
  // exactly ONE recorded sample no matter how the run was configured. Falls
  // back to 50 ms only when there is nothing to derive from.
  for (const auto& states : statesByScenario) {
    if (states.size() >= 2) {
      const gp_scalar dt =
          static_cast<gp_scalar>(states[1].getSimTimeMsec() - states[0].getSimTimeMsec()) /
          static_cast<gp_scalar>(1000.0f);
      if (dt > static_cast<gp_scalar>(1e-4)) return dt;
    }
  }
  return static_cast<gp_scalar>(0.05f);
}

gp_scalar Renderer::playbackDurationSec() const {
  gp_scalar longest = 0.0f;
  const int n = static_cast<int>(statesByScenario.size());
  for (int i = 0; i < n; ++i) {
    if (focusMode && i != focusArenaIndex) continue;
    if (statesByScenario[i].empty()) continue;
    const gp_scalar d =
        static_cast<gp_scalar>(statesByScenario[i].back().getSimTimeMsec()) /
        static_cast<gp_scalar>(1000.0f);
    longest = std::max(longest, d);
  }
  return longest;
}

void Renderer::transportSeek(gp_scalar t) {
  const gp_scalar duration = playbackDurationSec();
  cursorSec = std::clamp(t, static_cast<gp_scalar>(0.0f),
                         duration > 0.0f ? duration : t);
  if (!isPlaybackActive) return;
  if (transportPaused) {
    // Render the single frame we just seeked to. Without this the cursor moves
    // and nothing on screen changes, which reads as a broken key.
    updatePlaybackAnimation();
    renderWindow->Render();
  } else {
    // Re-anchor the wall clock so play resumes FROM the new cursor rather than
    // snapping back to where real time had got to.
    animationStartTime = std::chrono::steady_clock::now() -
                         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<gp_scalar>(cursorSec));
    totalPausedTime = std::chrono::duration<gp_scalar>::zero();
  }
}

void Renderer::transportTogglePause() {
  if (!isPlaybackActive) {
    // Space on a stopped playback starts it — the conventional meaning.
    togglePlaybackAnimation();
    return;
  }
  transportPaused = !transportPaused;
  tickSec = deriveTickSeconds();
  if (transportPaused) {
    std::cout << "Transport PAUSED at t=" << cursorSec << "s (tick "
              << static_cast<int>(cursorSec / tickSec) << ", "
              << (tickSec * 1000.0f) << " ms/tick)" << std::endl;
    updatePlaybackAnimation();
    renderWindow->Render();
  } else {
    animationStartTime = std::chrono::steady_clock::now() -
                         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<gp_scalar>(cursorSec));
    totalPausedTime = std::chrono::duration<gp_scalar>::zero();
    std::cout << "Transport PLAYING from t=" << cursorSec << "s" << std::endl;
    updatePlaybackAnimation();
  }
}

void Renderer::transportStep(int ticks) {
  if (!isPlaybackActive) return;
  // Stepping implies pausing — otherwise the wall clock immediately overwrites
  // the step, which is the classic "why does the step key do nothing" bug.
  if (!transportPaused) {
    transportPaused = true;
    std::cout << "Transport PAUSED (step)" << std::endl;
  }
  tickSec = deriveTickSeconds();
  transportSeek(cursorSec + static_cast<gp_scalar>(ticks) * tickSec);
  std::cout << "  tick " << static_cast<int>(cursorSec / tickSec + 0.5f)
            << "  t=" << cursorSec << "s" << std::endl;
}

void Renderer::transportJumpToStart() {
  if (!isPlaybackActive) return;
  transportSeek(0.0f);
  std::cout << "Transport -> START" << std::endl;
}

void Renderer::transportJumpToEnd() {
  if (!isPlaybackActive) return;
  transportSeek(playbackDurationSec());
  std::cout << "Transport -> END (t=" << cursorSec << "s)" << std::endl;
}

void Renderer::transportRapidFinish() {
  // 040 T065a — this is the old Space behaviour, moved to F so Space can carry
  // the conventional play/pause. It stops playback and re-renders the complete
  // scene, i.e. "just show me the whole thing".
  if (isPlaybackActive) {
    transportPaused = false;
    togglePlaybackAnimation();
  }
}

std::vector<gp_scalar> Renderer::perceptionEventTimes() const {
  // 040 T065a — EVENT JUMP earns its keys: stepping 900 ticks to hunt a dropout
  // is worse than not having the feature at all.
  //
  // An event is any tick where either beacon's LOCK STATE changes. That single
  // rule covers everything worth stopping on — acquisition start, confirmed
  // lock, dropout into HOLD, warm relock, and coast expiry into SEARCH —
  // because each is by definition a state transition. Hull strikes are folded
  // in from the target trajectory.
  std::vector<gp_scalar> out;
  if (inXiaoOnlyMode) {
    if (showingFullFlight ||
        currentTestIndex < 0 ||
        currentTestIndex >= static_cast<int>(xiaoSpanData.size())) {
      return out;
    }
    const SpanData& sp = xiaoSpanData[currentTestIndex];
    if (!sp.isM2 || sp.cameraViews.size() != sp.rabbitTimesMs.size()) {
      return out;
    }
    for (size_t k = 1; k < sp.cameraViews.size(); ++k) {
      const bool changed =
          sp.cameraViews[k].beacon_left.lock_state != sp.cameraViews[k - 1].beacon_left.lock_state ||
          sp.cameraViews[k].beacon_right.lock_state != sp.cameraViews[k - 1].beacon_right.lock_state;
      const bool hullEntered =
          k < sp.virtualHullContacts.size() &&
          sp.virtualHullContacts[k] && !sp.virtualHullContacts[k - 1];
      if (changed || hullEntered) {
        out.push_back(static_cast<gp_scalar>(sp.rabbitTimesMs[k]) /
                      static_cast<gp_scalar>(1000.0f));
      }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
  }
  // Same arena selection updateCameraPOVMiniPanel uses, so the events you jump
  // to are the events shown on the panel.
  const int arena = focusMode ? focusArenaIndex : 0;
  if (arena < 0 || arena >= static_cast<int>(camsByScenario.size())) {
    return out;
  }
  const auto& cams = camsByScenario[arena];
  const auto& states = (arena < static_cast<int>(statesByScenario.size()))
                           ? statesByScenario[arena]
                           : std::vector<AircraftState>{};

  auto timeAt = [&](size_t k) -> gp_scalar {
    if (k < states.size()) {
      return static_cast<gp_scalar>(states[k].getSimTimeMsec()) /
             static_cast<gp_scalar>(1000.0f);
    }
    return static_cast<gp_scalar>(k) * tickSec;
  };

  for (size_t k = 1; k < cams.size(); ++k) {
    const bool changed =
        cams[k].beacon_left.lock_state != cams[k - 1].beacon_left.lock_state ||
        cams[k].beacon_right.lock_state != cams[k - 1].beacon_right.lock_state;
    if (changed) out.push_back(timeAt(k));
  }

  if (arena < static_cast<int>(targetsByScenario.size())) {
    const auto& tgt = targetsByScenario[arena];
    for (size_t k = 1; k < tgt.size(); ++k) {
      if (tgt[k].inside_crash_hull && !tgt[k - 1].inside_crash_hull) {
        out.push_back(timeAt(k));
      }
    }
  }

  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

void Renderer::transportJumpToEvent(int direction) {
  if (!isPlaybackActive) return;
  tickSec = deriveTickSeconds();
  const std::vector<gp_scalar> events = perceptionEventTimes();
  if (events.empty()) {
    std::cout << "Transport: no perception events in this arena "
                 "(pathgen dmp, or lock state never changes)" << std::endl;
    return;
  }
  // Half-tick epsilon so repeated presses always advance instead of re-finding
  // the event we are already sitting on.
  const gp_scalar eps = tickSec * static_cast<gp_scalar>(0.5f);
  gp_scalar target = cursorSec;
  bool found = false;
  if (direction > 0) {
    for (gp_scalar t : events) {
      if (t > cursorSec + eps) { target = t; found = true; break; }
    }
  } else {
    for (auto it = events.rbegin(); it != events.rend(); ++it) {
      if (*it < cursorSec - eps) { target = *it; found = true; break; }
    }
  }
  if (!found) {
    std::cout << "Transport: no " << (direction > 0 ? "later" : "earlier")
              << " event (" << events.size() << " total)" << std::endl;
    return;
  }
  if (!transportPaused) transportPaused = true;
  transportSeek(target);
  std::cout << "Transport -> event at t=" << cursorSec << "s (tick "
            << static_cast<int>(cursorSec / tickSec + 0.5f) << ")" << std::endl;
}

void Renderer::renderFullScene() {
  // Clear existing data
  this->paths->RemoveAllInputs();
  // 030 M9b — Empty fallback for `paths` (tracker mode hides the red
  // rabbit path; without this empty input vtkAppendPolyData would
  // have 0 connections).
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->paths->AddInputData(e); }
  this->directRabbitData->RemoveAllInputs();
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->directRabbitData->AddInputData(e); }
  this->actuals->RemoveAllInputs();
  this->targetActuals->RemoveAllInputs();  // 030 M9b
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetActuals->AddInputData(e); }
  this->targetBeaconsLeft->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsLeft->AddInputData(e); }
  this->targetBeaconsRight->RemoveAllInputs();  // 030 M9b.2
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->targetBeaconsRight->AddInputData(e); }
  this->chaseCameraFov->RemoveAllInputs();  // 030 M9b.3
  { vtkNew<vtkPolyData> e; vtkNew<vtkPoints> p; e->SetPoints(p); this->chaseCameraFov->AddInputData(e); }
  this->segmentGaps->RemoveAllInputs();
  this->blackboxTapes->RemoveAllInputs();
  this->blackboxHighlightTapes->RemoveAllInputs();
  this->xiaoVecArrows->RemoveAllInputs();

  // Always ensure these have at least empty data to prevent VTK pipeline errors
  vtkNew<vtkPolyData> emptyHighlightData;
  vtkNew<vtkPoints> emptyHighlightPoints;
  emptyHighlightData->SetPoints(emptyHighlightPoints);
  this->blackboxHighlightTapes->AddInputData(emptyHighlightData);

  vtkNew<vtkPolyData> emptyVecData;
  vtkNew<vtkPoints> emptyVecPoints;
  emptyVecData->SetPoints(emptyVecPoints);
  this->xiaoVecArrows->AddInputData(emptyVecData);

  // Add empty data for actuals and segmentGaps to prevent pipeline errors in xiao-only mode
  vtkNew<vtkPolyData> emptyActualsData;
  vtkNew<vtkPoints> emptyActualsPoints;
  emptyActualsData->SetPoints(emptyActualsPoints);
  this->actuals->AddInputData(emptyActualsData);

  vtkNew<vtkPolyData> emptySegmentGapsData;
  vtkNew<vtkPoints> emptySegmentGapsPoints;
  emptySegmentGapsData->SetPoints(emptySegmentGapsPoints);
  this->segmentGaps->AddInputData(emptySegmentGapsData);

  // Render with full progress (1.0) using existing data
  int maxArenas = evalResults.pathList.size();
  for (int i = 0; i < maxArenas; i++) {
    // 037 P4 -- focus-mode arena gate (parallels updatePlaybackAnimation's
    // line ~4100 skip). When focused on a single arena, rebuild geometry
    // only for that arena. renderFullScene runs on pause/stop and refresh;
    // at 40/50Hz control rates the per-arena tape rebuild over all arenas
    // is too slow to use for inspecting a focused run. Non-focus (all-
    // arenas) mode is unchanged. Other arenas keep their last-built
    // static tape (AppendPolyData retains prior inputs cleared only at the
    // top of this function -- but in focus mode they were never repopulated
    // here, so they show empty until focus is exited; matches the
    // animation path's behavior).
    if (focusMode && i != focusArenaIndex) {
      continue;
    }
    vec3 offset = renderingOffset(i);

    std::vector<vec3> p = pathToVector(evalResults.pathList[i]);
    std::vector<vec3> a = stateToVector(statesByScenario[i]);

    // 030 M9b — Hide red path in tracker mode (parallel to
    // updateGenerationDisplay + updatePlaybackAnimation). The pathList
    // remains in the v=2 dmp for renderer-pipeline compat; magenta
    // target tape is the actual source-of-truth reference.
    if (!p.empty() && !this->isTrackerMode_) {
      this->paths->AddInputData(createPointSet(offset, p)); // Full progress (no timeProgress param)
    }
    if (!a.empty()) {
      this->actuals->AddInputData(createTapeSet(offset, a, stateToOrientation(statesByScenario[i]))); // Full progress
    }

    // 030 M9b — Target tape + chase→target error bars in renderFullScene
    // (the alternate static-render path; mirrors updateGenerationDisplay's
    // tracker-mode population so refreshing a full scene shows the target
    // craft + chase→target lines, not chase→rabbit).
    const bool tracker_scenario_has_target =
        this->isTrackerMode_
        && i < static_cast<int>(targetsByScenario.size())
        && !targetsByScenario[i].empty();
    if (tracker_scenario_has_target) {
      const auto& targetSamples = targetsByScenario[i];
      std::vector<vec3> targetPositions = targetSamplesToVector(targetSamples);
      std::vector<vec3> targetOrientations = targetSamplesToOrientation(targetSamples);
      this->targetActuals->AddInputData(
          createTapeSet(offset, targetPositions, targetOrientations));
      // 030 M9b.2 — Beacon trail glyphs.
      std::vector<vec3> beaconLeftWorld = targetSamplesToBeaconPositions(targetSamples, kBeaconLeftMountBody);
      std::vector<vec3> beaconRightWorld = targetSamplesToBeaconPositions(targetSamples, kBeaconRightMountBody);
      this->targetBeaconsLeft->AddInputData(createPointSet(offset, beaconLeftWorld));
      this->targetBeaconsRight->AddInputData(createPointSet(offset, beaconRightWorld));
      // 030 M9b.3 / 047 — Exact equidistant+vignette FOV cap at final-tick camera pose.
      if (i < static_cast<int>(camsByScenario.size())
          && !camsByScenario[i].empty()) {
        const size_t camIdx = camsByScenario[i].size() - 1;
        const auto& latestCam = camsByScenario[i][camIdx];
        gp_quat chaseQVal;
        const gp_quat* chaseQ = nullptr;
        const size_t stateIdx = camIdx + 1;
        if (stateIdx < statesByScenario[i].size()) {
          chaseQVal = statesByScenario[i][stateIdx].getOrientation();
          chaseQ = &chaseQVal;
        }
        this->chaseCameraFov->AddInputData(
            createFovPyramidLines(offset, latestCam, static_cast<gp_scalar>(10.0f), chaseQ));
      }
      if (!a.empty()) {
        this->segmentGaps->AddInputData(
            createSegmentSetToTarget(offset, statesByScenario[i], targetSamples));
      }
    } else if (!a.empty() && !p.empty()) {
      this->segmentGaps->AddInputData(createSegmentSet(offset, statesByScenario[i], p)); // Full progress
    }
    
    // Add blackbox/xiao data to first arena only (full progress)
    if (i == 0 && !blackboxAircraftStates.empty()) {
      vec3 blackboxOffset = offset;
      std::vector<vec3> a_bb = stateToVector(blackboxAircraftStates);

      if (a_bb.size() >= 2) {
        if (inXiaoMode && !testSpans.empty() && !showingFullFlight) {
          // Single test span mode - full brightness
          this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, a_bb, stateToOrientation(blackboxAircraftStates)));
          blackboxActor->GetProperty()->SetOpacity(1.0);
          blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
        } else if (inXiaoMode && showingFullFlight && !testSpans.empty()) {
          // All flight mode - dimmed background with highlighted test spans
          createHighlightedFlightTapes(blackboxOffset);
        } else {
          // No test spans or other modes - normal rendering
          this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, a_bb, stateToOrientation(blackboxAircraftStates)));
          blackboxActor->GetProperty()->SetOpacity(1.0);
          blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
        }
      }

      // Render vec arrows for decode mode only (not xiao-only mode)
      if (inXiaoMode && !inXiaoOnlyMode && !craftToTargetVectors.empty() && !blackboxAircraftStates.empty()) {
        // Create arrows from craft positions pointing in vec direction
        size_t arrowCount = 0;

        for (const auto& timestampedVec : craftToTargetVectors) {
          vec3 vecDir = timestampedVec.vector;
          // Only render if vec is non-zero
          if (vecDir.norm() > 0.01f) {
            // Find closest aircraft state by timestamp to get position
            scalar vecTime = static_cast<scalar>(timestampedVec.timestampUs);
            scalar closestTimeDiff = std::numeric_limits<scalar>::max();
            vec3 craftPos = blackboxAircraftStates[0].getPosition();

            for (const auto& state : blackboxAircraftStates) {
              scalar stateTime = static_cast<scalar>(state.getSimTimeMsec());
              scalar timeDiff = std::abs(stateTime - vecTime);
              if (timeDiff < closestTimeDiff) {
                closestTimeDiff = timeDiff;
                craftPos = state.getPosition();
              }
            }

            craftPos = craftPos + blackboxOffset;
            scalar vecLength = vecDir.norm();

            // Create arrow pointing along vecDir
            vtkNew<vtkArrowSource> arrowSource;
            arrowSource->SetTipResolution(8);
            arrowSource->SetShaftResolution(8);
            arrowSource->SetShaftRadius(0.1);    // Match blue line thickness (0.1 radius)
            arrowSource->SetTipRadius(0.2);      // Proportional tip thickness
            arrowSource->SetTipLength(0.12);     // Stubbier tip
            arrowSource->Update();

            // Transform arrow to point from craft to target
            vtkNew<vtkTransform> transform;
            transform->Translate(craftPos[0], craftPos[1], craftPos[2]);

            // Calculate rotation to align arrow with vec direction
            vec3 vecNorm = vecDir / vecLength;
            vec3 defaultDir(1.0, 0.0, 0.0);  // vtkArrowSource points along +X by default

            // Compute rotation axis and angle
            vec3 rotAxis = defaultDir.cross(vecNorm);
            scalar rotAxisLen = rotAxis.norm();
            if (rotAxisLen > 0.001f) {
              rotAxis = rotAxis / rotAxisLen;
              scalar dotProd = std::max(-1.0f, std::min(1.0f, defaultDir.dot(vecNorm)));
              scalar angle = std::acos(dotProd) * 180.0f / M_PI;
              transform->RotateWXYZ(angle, rotAxis[0], rotAxis[1], rotAxis[2]);
            }

            // Scale only in X direction (length) to keep shaft/tip thickness absolute
            transform->Scale(vecLength, 1.0, 1.0);

            vtkNew<vtkTransformPolyDataFilter> transformFilter;
            transformFilter->SetInputConnection(arrowSource->GetOutputPort());
            transformFilter->SetTransform(transform);
            transformFilter->Update();

            this->xiaoVecArrows->AddInputData(transformFilter->GetOutput());
            arrowCount++;
          }
        }
        if (arrowCount > 0) {
          std::cout << "Rendered " << arrowCount << " vec arrows" << std::endl;
        }
      }

    }
  }

  // Handle xiao mode when there are no arenas (maxArenas == 0)
  if (inXiaoMode && maxArenas == 0 && !blackboxAircraftStates.empty()) {
    vec3 blackboxOffset(0.0f, 0.0f, 0.0f);  // No arena offset
    std::vector<vec3> a_bb = stateToVector(blackboxAircraftStates);

    if (showingFullFlight && !testSpans.empty() && !fullBlackboxAircraftStates.empty()) {
      // ALL-FLIGHT MODE: Show dimmed full flight with highlighted test spans
      // Use fullBlackboxAircraftStates for raw positions

      // Render dimmed full flight tape from full flight data
      std::vector<vec3> fullPoints = stateToVector(fullBlackboxAircraftStates);
      if (fullPoints.size() >= 2) {
        this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, fullPoints, stateToOrientation(fullBlackboxAircraftStates)));
        blackboxActor->GetProperty()->SetOpacity(0.25);
        blackboxActor->GetBackfaceProperty()->SetOpacity(0.25);
      }

      // Render highlighted test spans and paths at their actual positions
      for (size_t spanIdx = 0; spanIdx < testSpans.size(); spanIdx++) {
        const TestSpan& span = testSpans[spanIdx];

        // Render highlighted flight segment for this span
        size_t startIdx = std::min(span.startIndex, fullBlackboxAircraftStates.size());
        size_t endIdx = std::min(span.endIndex + 1, fullBlackboxAircraftStates.size());

        // Calculate path offset: actual aircraft position at span start
        vec3 pathOffset(0.0f, 0.0f, 0.0f);
        if (startIdx < fullBlackboxAircraftStates.size()) {
          pathOffset = fullBlackboxAircraftStates[startIdx].getPosition();
        }

        if (startIdx < endIdx && startIdx < fullBlackboxAircraftStates.size()) {
          std::vector<AircraftState> spanStates;
          for (size_t j = startIdx; j < endIdx; j++) {
            spanStates.push_back(fullBlackboxAircraftStates[j]);
          }

          if (spanStates.size() >= 2) {
            std::vector<vec3> spanPoints = stateToVector(spanStates);
            this->blackboxHighlightTapes->AddInputData(createTapeSet(blackboxOffset, spanPoints, stateToOrientation(spanStates)));
          }
        }

        // Render path (rabbit points) at actual span position
        if (spanIdx < xiaoSpanData.size()) {
          const std::vector<vec3>& rabbitPoints = xiaoSpanData[spanIdx].rabbitPoints;
          if (!rabbitPoints.empty()) {
            // Rabbit points are in virtual coords + SIM_INITIAL_ALTITUDE
            // Remove SIM_INITIAL_ALTITUDE and add actual position offset
            std::vector<vec3> absoluteRabbitPoints;
            for (const auto& pt : rabbitPoints) {
              vec3 rawPt = pt;
              rawPt[2] -= SIM_INITIAL_ALTITUDE;  // Remove simulation Z offset
              absoluteRabbitPoints.push_back(rawPt + pathOffset);
            }
            this->paths->AddInputData(createPointSet(blackboxOffset, absoluteRabbitPoints));
          }
        }
      }

      // Ensure highlight actor is at full brightness
      blackboxHighlightActor->GetProperty()->SetOpacity(1.0);
      blackboxHighlightActor->GetBackfaceProperty()->SetOpacity(1.0);

    } else {
      // SINGLE SPAN MODE: Render current test span only

      // Render blackbox tape (actual flight path - yellow)
      if (a_bb.size() >= 2) {
        this->blackboxTapes->AddInputData(createTapeSet(blackboxOffset, a_bb, stateToOrientation(blackboxAircraftStates)));
        blackboxActor->GetProperty()->SetOpacity(1.0);
        blackboxActor->GetBackfaceProperty()->SetOpacity(1.0);
      }

      // Render goal path (M1) or self-contained virtual target ribbon (M2 v9)
      if (currentTestIndex >= 0 && currentTestIndex < static_cast<int>(xiaoSpanData.size())) {
        const SpanData& sp = xiaoSpanData[currentTestIndex];
        const std::vector<vec3>& rabbitPoints = sp.rabbitPoints;
        const std::vector<vec3>& directPts = sp.directRabbitPoints;

        if (sp.isM2 && directPts.size() >= 2 && sp.targetQuats.size() == directPts.size()) {
          // 047 T007: render virtual target craft ribbon + wingtip beacons from v9
          // TickRecord.rabbit + TickRecord.target_quat with zero S3 lookups.
          std::vector<vec3> targetOrients;
          std::vector<vec3> beaconLeftPts;
          std::vector<vec3> beaconRightPts;
          targetOrients.reserve(directPts.size());
          beaconLeftPts.reserve(directPts.size());
          beaconRightPts.reserve(directPts.size());
          for (size_t k = 0; k < directPts.size(); ++k) {
            const quat& q = sp.targetQuats[k];
            targetOrients.push_back(q * vec3(0.0f, 1.0f, 0.0f));
            beaconLeftPts.push_back(directPts[k] + q * kBeaconLeftMountBody);
            beaconRightPts.push_back(directPts[k] + q * kBeaconRightMountBody);
          }
          this->targetActuals->AddInputData(createTapeSet(blackboxOffset, directPts, targetOrients));
          this->targetBeaconsLeft->AddInputData(createPointSet(blackboxOffset, beaconLeftPts));
          this->targetBeaconsRight->AddInputData(createPointSet(blackboxOffset, beaconRightPts));
          if (!sp.cameraViews.empty() && sp.chaseQuats.size() == sp.cameraViews.size()) {
            const size_t lastCamIdx = sp.cameraViews.size() - 1;
            this->chaseCameraFov->AddInputData(
                createFovPyramidLines(blackboxOffset, sp.cameraViews[lastCamIdx],
                                      static_cast<gp_scalar>(10.0f), &sp.chaseQuats[lastCamIdx]));
          }
        } else {
          if (!rabbitPoints.empty()) {
            this->paths->AddInputData(createPointSet(blackboxOffset, rabbitPoints));
          }

          // Render direct rabbit as magenta spheres (ground truth cross-check)
          if (!directPts.empty()) {
            vtkSmartPointer<vtkPoints> dpts = vtkSmartPointer<vtkPoints>::New();
            vtkSmartPointer<vtkCellArray> dverts = vtkSmartPointer<vtkCellArray>::New();
            for (const auto& pt : directPts) {
              vec3 p = pt + blackboxOffset;
              vtkIdType pid = dpts->InsertNextPoint(p[0], p[1], p[2]);
              dverts->InsertNextCell(1, &pid);
            }
            vtkSmartPointer<vtkPolyData> dpoly = vtkSmartPointer<vtkPolyData>::New();
            dpoly->SetPoints(dpts);
            dpoly->SetVerts(dverts);
            this->directRabbitData->AddInputData(dpoly);
          }
        }

        if (!rabbitPoints.empty()) {
          // Render error bars connecting aircraft states to rabbit points.
          // Iterate by RABBIT index; pair each rabbit with the aircraft state
          // nearest in timestamp. Robust to the 0.01m coincident-point state
          // filter (line ~1955) which would otherwise desync index-pairing
          // under stationary-ish flight (bench, hover).
          const std::vector<unsigned long>& rabbitTimes =
              xiaoSpanData[currentTestIndex].rabbitTimesMs;
          if (!blackboxAircraftStates.empty() &&
              rabbitTimes.size() == rabbitPoints.size()) {
            vtkSmartPointer<vtkPolyData> segmentData = vtkSmartPointer<vtkPolyData>::New();
            vtkSmartPointer<vtkPoints> segmentPoints = vtkSmartPointer<vtkPoints>::New();
            vtkSmartPointer<vtkCellArray> segmentLines = vtkSmartPointer<vtkCellArray>::New();

            size_t numRabbit = rabbitPoints.size();
            size_t searchStart = 0;  // monotonic advance of state index

            // See comment at playback-path site: AircraftState::getSimTimeMsec
            // returns µs (field-name bug). Compare in µs.
            for (size_t j = 0; j < numRabbit; j++) {
              unsigned long tgt_us = rabbitTimes[j] * 1000UL;
              while (searchStart + 1 < blackboxAircraftStates.size() &&
                     blackboxAircraftStates[searchStart + 1].getSimTimeMsec() <= tgt_us) {
                searchStart++;
              }
              size_t stateIdx = searchStart;
              if (searchStart + 1 < blackboxAircraftStates.size()) {
                unsigned long t0 = blackboxAircraftStates[searchStart].getSimTimeMsec();
                unsigned long t1 = blackboxAircraftStates[searchStart + 1].getSimTimeMsec();
                if ((tgt_us > t0 ? tgt_us - t0 : t0 - tgt_us) >
                    (tgt_us > t1 ? tgt_us - t1 : t1 - tgt_us)) {
                  stateIdx = searchStart + 1;
                }
              }

              vec3 statePos = blackboxAircraftStates[stateIdx].getPosition() + blackboxOffset;
              vec3 rabbitPos = rabbitPoints[j] + blackboxOffset;

              vtkIdType p1 = segmentPoints->InsertNextPoint(statePos[0], statePos[1], statePos[2]);
              vtkIdType p2 = segmentPoints->InsertNextPoint(rabbitPos[0], rabbitPos[1], rabbitPos[2]);

              vtkSmartPointer<vtkLine> line = vtkSmartPointer<vtkLine>::New();
              line->GetPointIds()->SetId(0, p1);
              line->GetPointIds()->SetId(1, p2);
              segmentLines->InsertNextCell(line);
            }

            segmentData->SetPoints(segmentPoints);
            segmentData->SetLines(segmentLines);
            this->segmentGaps->AddInputData(segmentData);
          }
        }
      }
    }

    // Add ground plane for xiao-only mode
    vtkNew<vtkPlaneSource> planeSource;
    scalar width = static_cast<scalar>(FIELD_SIZE);
    scalar height = static_cast<scalar>(FIELD_SIZE);
    int resolution = static_cast<int>(FIELD_SIZE / 10.0f);
    planeSource->SetOrigin(-width / 2.0f, -height / 2.0f, 0.0);
    planeSource->SetPoint1(width / 2.0f, -height / 2.0f, 0.0);
    planeSource->SetPoint2(-width / 2.0f, height / 2.0f, 0.0);
    planeSource->SetXResolution(resolution);
    planeSource->SetYResolution(resolution);
    planeSource->Update();

    // Checkerboard pattern
    vtkNew<vtkUnsignedCharArray> cellData;
    cellData->SetNumberOfComponents(4);
    cellData->SetNumberOfTuples(planeSource->GetOutput()->GetNumberOfCells());
    for (int i = 0; i < planeSource->GetOutput()->GetNumberOfCells(); i++) {
      if (i % 2 ^ (i / 10) % 2) {
        unsigned char rgb[4] = { 255, 255, 255, 100 };
        cellData->InsertTypedTuple(i, rgb);
      } else {
        unsigned char rgb[4] = { 0, 0, 0, 100 };
        cellData->InsertTypedTuple(i, rgb);
      }
    }
    planeSource->GetOutput()->GetCellData()->SetScalars(cellData);
    planeSource->Update();
    planeData->AddInputConnection(planeSource->GetOutputPort());
  }

  // Update all pipelines
  this->planeData->Update();
  this->paths->Update();
  this->actuals->Update();
  this->targetActuals->Update();  // 030 M9b
  this->targetBeaconsLeft->Update();   // 030 M9b.2
  this->targetBeaconsRight->Update();  // 030 M9b.2
  this->chaseCameraFov->Update();      // 030 M9b.3
  this->segmentGaps->Update();
  if (!blackboxAircraftStates.empty()) {
    this->blackboxTapes->Update();
    this->blackboxHighlightTapes->Update();
  }
  if (inXiaoMode && this->xiaoVecArrows->GetNumberOfInputConnections(0) > 0) {
    this->xiaoVecArrows->Update();
  }

  // Render the scene
  renderWindow->Render();
}

void printUsage(const char* progName) {
  std::cout << "Usage: " << progName << " [OPTIONS]\n";
  std::cout << "Options:\n";
  std::cout << "  -k, --keyname KEYNAME    Specify GP log key name\n";
  std::cout << "  -x, --xiaofile FILE      Xiao flight log to play back (binary .bin from the\n";
  std::cout << "                           flash logger; legacy text logs still parse). Alone,\n";
  std::cout << "                           it selects xiao-only playback -- no sim/S3 needed.\n";
  std::cout << "  -i, --config FILE        Use specified config file (default: autoc.ini)\n";
  std::cout << "  --allow-s3-fetch         Allow AWS S3 GET on local dmp cache miss (or set\n";
  std::cout << "                           AUTOC_ALLOW_S3_FETCH=1). Default: fail fast.\n";
  std::cout << "  -h, --help               Show this help message\n";
  std::cout << "\n";
  std::cout << "Examples:\n";
  std::cout << "  " << progName << "                                    # Render sim arenas from S3\n";
  std::cout << "  " << progName << " -x flight_001.bin                 # Play back a xiao flight log\n";
  std::cout << "\n";
  std::cout << "Note: the binary log carries a format_version and the renderer refuses any\n";
  std::cout << "mismatch in EITHER direction rather than mis-parse it.\n";
  std::cout << "  newer log, older renderer -> rebuild.\n";
  std::cout << "  OLDER log, newer renderer -> the format moved on; replay it with the\n";
  std::cout << "    matching code, e.g.  git worktree add /tmp/r <pre-bump-commit>\n";
  std::cout << "    (same convention as a pre-038 dmp). Do NOT write a converter: fields\n";
  std::cout << "    a newer format records honestly cannot be back-filled without\n";
  std::cout << "    inventing them. v4 -> v5 (043) is the current boundary.\n";
}
