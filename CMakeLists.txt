cmake_minimum_required(VERSION 3.11)
project(autoc)

# Build crrcsim FDM alongside autoc (requires SDL, OpenGL, etc.)
option(BUILD_CRRCSIM "Build CRRCSim flight dynamics model" ON)

# ======================================================================================================
# 042 camera receiver + the tiered build tree (plan.md §Build-tree principle; tasks T002 / T002a / T002b)
#
#   tier 0  (default)            native host targets: autoc + crrcsim, receiver core/ + tools/ + tests/
#   tier 1  (-DWITH_EMBEDDED=ON) cross / embedded targets that still need NO HARDWARE ATTACHED — this is
#                                the tier that catches interface drift. Receiver app/ (libcamera) lands
#                                here; xiao (pio) and beacon-pod (avr-gcc) are retrofitted per BACKLOG.
#   tier 2  (never automatic)    stepfpga (Diamond: Windows + licence), anything needing hardware.
# ======================================================================================================
option(BEACON_RECEIVER "Build the 042 camera-receiver targets" OFF)
option(WITH_EMBEDDED   "Tier 1: also build cross/embedded targets (no hardware required)" OFF)
option(BUILD_AUTOC     "Build the autoc + crrcsim sim/training targets" ON)

# One command that builds every target and PROPAGATES FAILURE (T002b). Dependencies do the propagating:
# a failed dependency fails the target, so `cmake --build build --target all-targets` is a real gate and
# not a best-effort sweep. Declared here, before the early return below, so the receiver-only configure
# on the Pi gets it too.
add_custom_target(all-targets
  COMMENT "tier 0 (+ tier 1 with -DWITH_EMBEDDED=ON): build every target, fail on the first that fails")

# CTest must be enabled in the TOP-LEVEL directory or subdirectory tests never reach the root
# CTestTestfile — and with BUILD_AUTOC=OFF the existing enable_testing() below is unreachable, so a
# receiver-only build would silently report "No tests were found". Silently is the problem.
enable_testing()

if(BEACON_RECEIVER)
  add_subdirectory(firmware/beacon-receiver)
endif()

# A receiver-only configure — the Pi 3A+ bench host and the WSL2 cross path — must not require VTK,
# Eigen, the AWS SDK or zstd. None of them exist there and all four are find_package(REQUIRED) below, so
# without this the Pi cannot configure the repo at all. Returning here keeps ONE build system
# (Constitution IV) instead of growing a second one for the Pi.
#   Pi / cross :  cmake -S . -B build -DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF
#   dev box    :  cmake -S . -B build -DBEACON_RECEIVER=ON        (unchanged — everything still builds)
if(NOT BUILD_AUTOC)
  return()
endif()

find_package(VTK REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(AWSSDK REQUIRED COMPONENTS core s3)
# 035 FR-P09 — zstd for dmp compression on the serialization boundary.
find_library(ZSTD_LIBRARY NAMES zstd REQUIRED)

include(FetchContent)

# inih config parser
FetchContent_Declare(
    inih
    GIT_REPOSITORY https://github.com/benhoyt/inih.git
    GIT_TAG r58
)
FetchContent_Populate(inih)
add_library(inih STATIC
    ${inih_SOURCE_DIR}/ini.c
    ${inih_SOURCE_DIR}/cpp/INIReader.cpp
)
target_include_directories(inih PUBLIC ${inih_SOURCE_DIR} ${inih_SOURCE_DIR}/cpp)
# 041 T005 -- raise inih's line cap. Upstream INI_MAX_LINE is 200 bytes, and a
# LEGAL `key = value  # explanatory comment` exceeds it easily: 216 bytes on
# `EnablePredictorHead = 1` plus its comment aborted startup once with no
# diagnostic at all, costing a bisect. 041 adds several commented knobs, so the
# trap would fire again. PUBLIC because ini.c sizes its stack line buffer from
# this and INIReader.cpp must agree; 4096 is ~20x the observed failure and still
# a trivial stack frame. Pairs with T006 -- if a line ever DOES exceed this, the
# reader now names the line instead of failing mutely.
# 045 config hygiene -- also strip inline '#' comments (upstream inih defaults
# to ";" only, which silently poisoned string keys with trailing `# ...` notes).
# Emitted via a generated header + `-include` because CMake rejects '#' in
# target_compile_definitions.
file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/inih_config.h" CONTENT
"#ifndef AUTOC_INIH_CONFIG_H
#define AUTOC_INIH_CONFIG_H
#define INI_MAX_LINE 4096
#define INI_INLINE_COMMENT_PREFIXES \";#\"
#endif
")
target_compile_options(inih PUBLIC -include "${CMAKE_BINARY_DIR}/inih_config.h")

# cereal serialization (header-only, replaces Boost.Serialization)
FetchContent_Declare(
    cereal
    GIT_REPOSITORY https://github.com/USCiLab/cereal.git
    GIT_TAG v1.3.2
    GIT_SHALLOW TRUE
)
set(SKIP_PERFORMANCE_COMPARISON ON CACHE BOOL "" FORCE)
set(BUILD_SANDBOX OFF CACHE BOOL "" FORCE)
set(BUILD_DOC OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(cereal)

option(ENABLE_AUTOC_TESTS "Build autoc unit tests" ON)
if(ENABLE_AUTOC_TESTS)
  include(GoogleTest)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_Declare(
      googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  )
  FetchContent_MakeAvailable(googletest)
endif()

option(USE_SANITIZER "Build with Address Sanitizer" OFF)
option(ENABLE_PROFILING "Build with frame pointers and debug info for perf/FlameGraph" OFF)
option(PERFORMANCE_BUILD "Build with high performance flags (keeps debug symbols for core dumps)" OFF)

set(CMAKE_EXE_LINKER_FLAGS "-no-pie")

if(USE_SANITIZER)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address -fno-omit-frame-pointer")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fsanitize=address -fno-omit-frame-pointer")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=address")
endif()

if(ENABLE_PROFILING)
    message(STATUS "Enabling profiling-friendly compiler flags for autoc")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -g -fno-omit-frame-pointer -fno-optimize-sibling-calls")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O2 -g -fno-omit-frame-pointer -fno-optimize-sibling-calls")
endif()

if(PERFORMANCE_BUILD)
    message(STATUS "Enabling performance-optimized build for autoc (with debug symbols)")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -g -march=native -mtune=native -funroll-loops -flto=auto")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -g -march=native -mtune=native -funroll-loops -flto=auto")
endif()

include(${VTK_USE_FILE})
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
    ${VTK_INCLUDE_DIRS}
    ${AWSSDK_INCLUDE_DIRS}
)
add_compile_options(-Wno-write-strings)

# Shared library for common sources (compiled once, linked by all executables)
add_library(autoc_common STATIC
    src/util/config.cc
    src/util/logger.cc
    src/util/scenario_prng.cc
    src/util/s3_run_selector.cc

    src/eval/pathgen.cc
    src/eval/sensor_math.cc
    src/eval/fitness_computer.cc
    src/eval/fitness_decomposition.cc
    src/eval/selection.cc
    src/eval/source_dmp_loader.cc
    src/eval/camera_projection.cc
    src/eval/arena.cc
    src/eval/trail_rabbit.cc
    src/eval/crash_hull.cc
    src/eval/airframe_occlusion.cc
    src/eval/tracker_tick_rule.cc
    src/eval/signal_model.cc
    src/eval/acquisition_state.cc
    src/eval/tracker_stepper.cc
    src/nn/evaluator.cc
    src/nn/serialization.cc
    src/nn/population.cc
    src/nn/telemetry.cc
    src/nn/mode.cc
)
# AWSSDK is PUBLIC (plain signature => propagates): config.cc's getS3Client() lives
# in this library, so EVERY consumer of autoc_common needs the AWS symbols, not
# just the ones that knowingly touch S3. Listing them per-target instead left
# nn2cpp (and anything else added without the incantation) failing at link with
# undefined Aws::* references. Yes, this makes nn2cpp drag in the SDK it never
# calls -- the real fix is splitting the S3 client out of ConfigManager; until
# then, correct-and-transitive beats per-target whack-a-mole.
target_link_libraries(autoc_common inih cereal::cereal Eigen3::Eigen ${ZSTD_LIBRARY} ${AWSSDK_LIBRARIES})

add_executable(autoc src/autoc.cc)
add_executable(renderer tools/renderer.cc)
add_executable(nnextractor tools/nnextractor.cc)
add_executable(nn2cpp tools/nn2cpp.cc)
add_executable(source_dmp_inspect tools/source_dmp_inspect.cc)
add_executable(tracker_dmp_inspect tools/tracker_dmp_inspect.cc)
add_executable(extract-source-traj tools/extract_source_traj.cc)  # 046 FR-005a
add_executable(dmp-dump tools/dmp_dump.cc)  # 035 FR-P02/P06

target_link_libraries(autoc autoc_common)
target_link_libraries(renderer autoc_common ${VTK_LIBRARIES})
# 039 T032: -x mode reads the binary flight log (shared format header)
target_include_directories(renderer PRIVATE xiao/include)
target_link_libraries(nnextractor autoc_common)
target_link_libraries(dmp-dump autoc_common)
target_link_libraries(nn2cpp autoc_common)
target_link_libraries(source_dmp_inspect autoc_common)
target_link_libraries(tracker_dmp_inspect autoc_common)
target_link_libraries(extract-source-traj autoc_common)

# CRRCSim flight dynamics model (optional, needs SDL/OpenGL/etc.)
# Placed before ENABLE_AUTOC_TESTS so FDM unit tests (plant_cruise_and_stall_tests)
# can link mod_fdm/mod_cntrl/mod_math/mod_misc directly.
if(BUILD_CRRCSIM)
  add_subdirectory(crrcsim)
endif()

if(ENABLE_AUTOC_TESTS)
  add_executable(nn_evaluator_tests tests/nn_evaluator_tests.cc)
  target_link_libraries(nn_evaluator_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(nn_serialization_tests tests/nn_serialization_tests.cc)
  target_link_libraries(nn_serialization_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(nn_population_tests tests/nn_population_tests.cc)
  target_link_libraries(nn_population_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(fitness_computer_tests tests/fitness_computer_tests.cc)
  target_link_libraries(fitness_computer_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(fitness_decomposition_tests tests/fitness_decomposition_tests.cc)
  target_link_libraries(fitness_decomposition_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(selection_tests tests/selection_tests.cc)
  target_link_libraries(selection_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(contract_evaluator_tests tests/contract_evaluator_tests.cc)
  target_link_libraries(contract_evaluator_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(contract_config_tests tests/contract_config_tests.cc)
  target_link_libraries(contract_config_tests GTest::gtest GTest::gtest_main autoc_common)
  target_compile_definitions(contract_config_tests PRIVATE
    AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  add_executable(contract_evolution_tests tests/contract_evolution_tests.cc)
  target_link_libraries(contract_evolution_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(rpc_transport_tests tests/rpc_transport_tests.cc)
  target_link_libraries(rpc_transport_tests GTest::gtest GTest::gtest_main)

  add_executable(msplink_quat_convention_tests tests/msplink_quat_convention_tests.cc)
  target_link_libraries(msplink_quat_convention_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(nn_telemetry_tests tests/nn_telemetry_tests.cc)
  target_link_libraries(nn_telemetry_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(cereal_version_anchor_tests tests/cereal_version_anchor_tests.cc)
  target_link_libraries(cereal_version_anchor_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(nn_sensor_interface_tests tests/nn_sensor_interface_tests.cc)
  target_link_libraries(nn_sensor_interface_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(source_dmp_loading_tests tests/source_dmp_loading_tests.cc)
  target_link_libraries(source_dmp_loading_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(source_dmp_s3_integration_tests tests/source_dmp_s3_integration_tests.cc)
  target_link_libraries(source_dmp_s3_integration_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(beacon_projection_tests tests/beacon_projection_tests.cc)
  target_link_libraries(beacon_projection_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(tracker_plumbing_parity_tests tests/tracker_plumbing_parity_tests.cc)
  target_link_libraries(tracker_plumbing_parity_tests GTest::gtest GTest::gtest_main autoc_common)
  add_executable(airspeed_estimator_tests tests/airspeed_estimator_tests.cc)
  target_link_libraries(airspeed_estimator_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(signal_model_tests tests/signal_model_tests.cc)
  target_link_libraries(signal_model_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(acquisition_state_tests tests/acquisition_state_tests.cc)
  target_link_libraries(acquisition_state_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(contract_tracker_config_tests tests/contract_tracker_config_tests.cc)
  target_link_libraries(contract_tracker_config_tests GTest::gtest GTest::gtest_main autoc_common)
  target_compile_definitions(contract_tracker_config_tests PRIVATE
    AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  add_executable(gather_tracker_inputs_tests tests/gather_tracker_inputs_tests.cc)
  target_link_libraries(gather_tracker_inputs_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(situational_inputs_tests tests/situational_inputs_tests.cc)
  target_link_libraries(situational_inputs_tests GTest::gtest GTest::gtest_main autoc_common)

  # 046 Layout v5 — predictor_head_tests retired with aux outputs[3..6].

  add_executable(tracker_dmp_roundtrip_tests tests/tracker_dmp_roundtrip_tests.cc)
  target_link_libraries(tracker_dmp_roundtrip_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(tracker_stepper_init_tests tests/tracker_stepper_init_tests.cc)
  target_link_libraries(tracker_stepper_init_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(shared_input_block_tests tests/shared_input_block_tests.cc)
  target_link_libraries(shared_input_block_tests GTest::gtest GTest::gtest_main autoc_common)
  add_test(NAME shared_input_block_tests COMMAND shared_input_block_tests)

  add_executable(nn_input_scaling_tests tests/nn_input_scaling_tests.cc)
  target_link_libraries(nn_input_scaling_tests GTest::gtest GTest::gtest_main autoc_common)
  add_test(NAME nn_input_scaling_tests COMMAND nn_input_scaling_tests)

  add_executable(arena_tests tests/arena_tests.cc)
  target_link_libraries(arena_tests GTest::gtest GTest::gtest_main autoc_common)
  # 041 P2-3 — arena_tests reads the crrcsim launch XMLs to check they agree with
  # SIM_INITIAL_ALTITUDE, so it needs the repo root (same idiom as the ini tests).
  target_compile_definitions(arena_tests PRIVATE AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  # 041 P2-3 — does the TRAINING GEOMETRY fit the arena? Links the real
  # generateSmoothPaths and measures, rather than trusting a recorded number.
  add_executable(arena_path_fit_tests tests/arena_path_fit_tests.cc)
  target_link_libraries(arena_path_fit_tests GTest::gtest GTest::gtest_main autoc_common)

  # 043 t4 -- wind envelope contract + aeroStandard slot-3 switch
  add_executable(wind_variation_tests tests/wind_variation_tests.cc)
  target_link_libraries(wind_variation_tests GTest::gtest GTest::gtest_main autoc_common)
  add_executable(aero_path3_tests tests/aero_path3_tests.cc)
  target_link_libraries(aero_path3_tests GTest::gtest GTest::gtest_main autoc_common)
  add_executable(excess_rotation_tests tests/excess_rotation_tests.cc)
  target_link_libraries(excess_rotation_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(trail_rabbit_tests tests/trail_rabbit_tests.cc)
  target_link_libraries(trail_rabbit_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(crash_hull_tests tests/crash_hull_tests.cc)
  target_link_libraries(crash_hull_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(derived_features_tests tests/derived_features_tests.cc)
  target_link_libraries(derived_features_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(scenario_prng_tests tests/scenario_prng_tests.cc)
  target_link_libraries(scenario_prng_tests GTest::gtest GTest::gtest_main autoc_common)

  # 034 US4 — craft variation contract tests (T043).
  add_executable(camera_variation_tests tests/camera_variation_tests.cc)
  target_link_libraries(camera_variation_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(craft_variation_tests tests/craft_variation_tests.cc)
  target_link_libraries(craft_variation_tests GTest::gtest GTest::gtest_main autoc_common)
  # 043 US2 — pure INAV fw-rate loop core (header-only; contract tests T028-T033a).
  add_executable(inav_fw_rate_tests tests/inav_fw_rate_tests.cc)
  target_link_libraries(inav_fw_rate_tests GTest::gtest GTest::gtest_main autoc_common)

  # 034 US3 — run-id prefix routing test (T034).
  add_executable(run_id_prefix_tests tests/run_id_prefix_tests.cc)
  target_link_libraries(run_id_prefix_tests GTest::gtest GTest::gtest_main autoc_common)

  # 035 FR-P07 — shared S3 run-selector tests (pulls s3_run_selector.o → needs AWSSDK).
  add_executable(s3_run_selector_tests tests/s3_run_selector_tests.cc)
  target_link_libraries(s3_run_selector_tests GTest::gtest GTest::gtest_main autoc_common)

  # 035 FR-P09 — zstd round-trip + ratio spike for the dmp boundary.
  add_executable(dmp_dump_tests tests/dmp_dump_tests.cc)
  target_link_libraries(dmp_dump_tests GTest::gtest GTest::gtest_main autoc_common)

  # 035 FR-001b/R1 (US1) — convex throttle-energy metric.
  add_executable(energy_metric_tests tests/energy_metric_tests.cc)
  target_link_libraries(energy_metric_tests GTest::gtest GTest::gtest_main autoc_common)

  # 037 T003 -- cadence-invariance + tick-rescale scaffolding (bodies: T014/T015).
  add_executable(cadence_invariance_tests tests/cadence_invariance_tests.cc)
  target_link_libraries(cadence_invariance_tests GTest::gtest GTest::gtest_main autoc_common)

  add_executable(tick_rescale_tests tests/tick_rescale_tests.cc)
  target_link_libraries(tick_rescale_tests GTest::gtest GTest::gtest_main autoc_common)

  # 041 T040 — semantics of the five A1 slots (envelope + specific force).
  add_executable(envelope_accel_inputs_tests tests/envelope_accel_inputs_tests.cc)
  target_link_libraries(envelope_accel_inputs_tests GTest::gtest GTest::gtest_main autoc_common)

  # 041 T042/T044a — regression guards on recording fidelity (both landed at 038).
  add_executable(recording_fidelity_tests tests/recording_fidelity_tests.cc)
  target_link_libraries(recording_fidelity_tests GTest::gtest GTest::gtest_main autoc_common)

  # 041 T049/T052 — ablation mask: name resolution + application.
  add_executable(input_mask_tests tests/input_mask_tests.cc)
  target_link_libraries(input_mask_tests GTest::gtest GTest::gtest_main autoc_common)

  # 041 — training/eval ini agreement. Reads the production inis, so it runs
  # from the repo root (WORKING_DIRECTORY below), not the build dir.
  add_executable(ini_pair_consistency_tests tests/ini_pair_consistency_tests.cc)
  target_link_libraries(ini_pair_consistency_tests GTest::gtest GTest::gtest_main autoc_common)
  # Reads the production inis, so it needs the repo root as an ABSOLUTE path.
  # A WORKING_DIRECTORY on add_test alone would not do: the run_autoc_tests ALL
  # target runs from the build dir and shares one working directory across every
  # COMMAND, so the test has to be cwd-independent rather than cwd-configured.
  target_compile_definitions(ini_pair_consistency_tests
                             PRIVATE AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  # 037 T016 -- NN-layout round-trip + history-layout fail-loud.
  add_executable(nn_layout_tests tests/nn_layout_tests.cc)
  target_link_libraries(nn_layout_tests GTest::gtest GTest::gtest_main autoc_common)

  # 039 T006/T007 -- engage-scoped arena re-centering (FR-001, D5).
  add_executable(arena_recenter_tests tests/arena_recenter_tests.cc)
  target_link_libraries(arena_recenter_tests GTest::gtest GTest::gtest_main autoc_common)

  # 039 T011/T012 -- versioned binary flight log round-trip (US3, FR-007/008/009).
  # Compiles the SAME xiao/include/flight_log_format.h the firmware uses
  # (single shared format definition; no autoc_common needed — self-contained).
  add_executable(flightlog_roundtrip_tests tests/flightlog_roundtrip_tests.cc)
  target_link_libraries(flightlog_roundtrip_tests GTest::gtest GTest::gtest_main)
  target_include_directories(flightlog_roundtrip_tests PRIVATE xiao/include)
  # 044 FR-016 (b) — the round trip also writes a v6 fixture that the Python
  # decoder's ctest (flightlog_decode_py, below) must read by its header alone.
  target_compile_definitions(flightlog_roundtrip_tests PRIVATE
    FLIGHTLOG_FIXTURE_DIR="${CMAKE_BINARY_DIR}/fixtures")

  # 047 T003 — M2 (70-input) Flight Log v9 round-trip target (-DAUTOC_MODE_TRACKER)
  add_executable(flightlog_roundtrip_m2_tests tests/flightlog_roundtrip_tests.cc)
  target_link_libraries(flightlog_roundtrip_m2_tests GTest::gtest GTest::gtest_main)
  target_include_directories(flightlog_roundtrip_m2_tests PRIVATE xiao/include)
  target_compile_definitions(flightlog_roundtrip_m2_tests PRIVATE
    AUTOC_MODE_TRACKER=1
    FLIGHTLOG_FIXTURE_DIR="${CMAKE_BINARY_DIR}/fixtures")

  # 045 F2 T018 -- BLE download protocol v2 send window (xiao/include/ble_dl2.h, pure logic) against a simulated
  # lossy / duplicating / reordering link; the receiver mirrors the page's rules.
  add_executable(ble_dl2_tests tests/ble_dl2_tests.cc)
  target_link_libraries(ble_dl2_tests GTest::gtest GTest::gtest_main)
  target_include_directories(ble_dl2_tests PRIVATE xiao/include)

  # 039 T003/T004 -- nn2cpp unrolled-recurrent emission equivalence (D6).
  # Drives the real nn2cpp binary + g++ harness compiles; paths injected here.
  add_executable(nn2cpp_unroll_tests tests/nn2cpp_unroll_tests.cc)
  target_link_libraries(nn2cpp_unroll_tests GTest::gtest GTest::gtest_main autoc_common)
  add_dependencies(nn2cpp_unroll_tests nn2cpp)
  target_compile_definitions(nn2cpp_unroll_tests PRIVATE
    NN2CPP_BIN="$<TARGET_FILE:nn2cpp>"
    AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    AUTOC_EIGEN_INC="${EIGEN3_INCLUDE_DIR}"
    AUTOC_CEREAL_INC="${cereal_SOURCE_DIR}/include")

  # 047 T033 — unified nn2cpp --mode m2 export + 6-of-294 selection + packing tests
  add_executable(nn2cpp_m2_export_tests tests/nn2cpp_m2_export_tests.cc)
  target_link_libraries(nn2cpp_m2_export_tests GTest::gtest GTest::gtest_main autoc_common)
  add_dependencies(nn2cpp_m2_export_tests nn2cpp)
  target_compile_definitions(nn2cpp_m2_export_tests PRIVATE
    NN2CPP_BIN="$<TARGET_FILE:nn2cpp>"
    AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  # 047 T034 — Mars Climate Orbiter desktop-vs-Xiao synthetic-camera parity tests
  add_executable(xiao_m2_synthetic_cam_tests tests/xiao_m2_synthetic_cam_tests.cc)
  target_link_libraries(xiao_m2_synthetic_cam_tests GTest::gtest GTest::gtest_main autoc_common)
  target_include_directories(xiao_m2_synthetic_cam_tests PRIVATE xiao/include)

  enable_testing()
  add_test(NAME nn_evaluator_tests COMMAND nn_evaluator_tests)
  add_test(NAME nn_serialization_tests COMMAND nn_serialization_tests)
  add_test(NAME nn_population_tests COMMAND nn_population_tests)
  add_test(NAME fitness_computer_tests COMMAND fitness_computer_tests)
  add_test(NAME fitness_decomposition_tests COMMAND fitness_decomposition_tests)
  add_test(NAME selection_tests COMMAND selection_tests)
  add_test(NAME contract_evaluator_tests COMMAND contract_evaluator_tests)
  add_test(NAME contract_config_tests COMMAND contract_config_tests)
  add_test(NAME contract_evolution_tests COMMAND contract_evolution_tests)
  add_test(NAME rpc_transport_tests COMMAND rpc_transport_tests)
  add_test(NAME msplink_quat_convention_tests COMMAND msplink_quat_convention_tests)
  add_test(NAME nn_telemetry_tests COMMAND nn_telemetry_tests)
  add_test(NAME cereal_version_anchor_tests COMMAND cereal_version_anchor_tests)
  add_test(NAME nn_sensor_interface_tests COMMAND nn_sensor_interface_tests)
  add_test(NAME source_dmp_loading_tests COMMAND source_dmp_loading_tests)
  add_test(NAME source_dmp_s3_integration_tests COMMAND source_dmp_s3_integration_tests)
  add_test(NAME beacon_projection_tests COMMAND beacon_projection_tests)
  add_test(NAME tracker_plumbing_parity_tests COMMAND tracker_plumbing_parity_tests)
  add_test(NAME airspeed_estimator_tests COMMAND airspeed_estimator_tests)
  add_test(NAME signal_model_tests COMMAND signal_model_tests)
  add_test(NAME acquisition_state_tests COMMAND acquisition_state_tests)
  add_test(NAME contract_tracker_config_tests COMMAND contract_tracker_config_tests)
  add_test(NAME gather_tracker_inputs_tests COMMAND gather_tracker_inputs_tests)
  add_test(NAME situational_inputs_tests COMMAND situational_inputs_tests)
  # 046 Layout v5 — predictor_head_tests retired.
  add_test(NAME tracker_dmp_roundtrip_tests COMMAND tracker_dmp_roundtrip_tests)
  add_test(NAME tracker_stepper_init_tests COMMAND tracker_stepper_init_tests)
  add_test(NAME arena_tests COMMAND arena_tests)
  add_test(NAME arena_path_fit_tests COMMAND arena_path_fit_tests)
  add_test(NAME wind_variation_tests COMMAND wind_variation_tests)
  add_test(NAME aero_path3_tests COMMAND aero_path3_tests)
  add_test(NAME excess_rotation_tests COMMAND excess_rotation_tests)
  add_test(NAME trail_rabbit_tests COMMAND trail_rabbit_tests)
  add_test(NAME crash_hull_tests COMMAND crash_hull_tests)
  add_test(NAME derived_features_tests COMMAND derived_features_tests)
  add_test(NAME scenario_prng_tests COMMAND scenario_prng_tests)
  add_test(NAME camera_variation_tests COMMAND camera_variation_tests)
  add_test(NAME craft_variation_tests COMMAND craft_variation_tests)
  add_test(NAME inav_fw_rate_tests COMMAND inav_fw_rate_tests)
  add_test(NAME run_id_prefix_tests COMMAND run_id_prefix_tests)
  add_test(NAME s3_run_selector_tests COMMAND s3_run_selector_tests)
  add_test(NAME dmp_dump_tests COMMAND dmp_dump_tests)
  add_test(NAME energy_metric_tests COMMAND energy_metric_tests)
  add_test(NAME cadence_invariance_tests COMMAND cadence_invariance_tests)
  add_test(NAME tick_rescale_tests COMMAND tick_rescale_tests)
  add_test(NAME envelope_accel_inputs_tests COMMAND envelope_accel_inputs_tests)
  add_test(NAME recording_fidelity_tests COMMAND recording_fidelity_tests)
  add_test(NAME input_mask_tests COMMAND input_mask_tests)
  add_test(NAME ini_pair_consistency_tests COMMAND ini_pair_consistency_tests)
  add_test(NAME nn_layout_tests COMMAND nn_layout_tests)
  add_test(NAME nn2cpp_unroll_tests COMMAND nn2cpp_unroll_tests)
  add_test(NAME nn2cpp_m2_export_tests COMMAND nn2cpp_m2_export_tests)
  add_test(NAME xiao_m2_synthetic_cam_tests COMMAND xiao_m2_synthetic_cam_tests)
  add_test(NAME arena_recenter_tests COMMAND arena_recenter_tests)
  add_test(NAME flightlog_roundtrip_tests COMMAND flightlog_roundtrip_tests)
  add_test(NAME flightlog_roundtrip_m2_tests COMMAND flightlog_roundtrip_m2_tests)
  add_test(NAME ble_dl2_tests COMMAND ble_dl2_tests)

  # 044 FR-016 — the index-free layout gate. (a) No literal input index or count
  # in any hand-written consumer: the layout lives in include/autoc/nn/nn_inputs.h
  # and nowhere else. (b) The Python decoder builds its columns from the v6 log
  # header (slot names, count, layout signature): it must decode the v6 fixture
  # the C++ round trip writes AND a real v5 flight log, by header alone.
  find_program(AUTOC_PYTHON3 python3 REQUIRED)
  add_test(NAME input_layout_literals
           COMMAND ${AUTOC_PYTHON3} ${CMAKE_SOURCE_DIR}/scripts/check_input_layout_literals.py
                   --root ${CMAKE_SOURCE_DIR})
  add_test(NAME flightlog_decode_py
           COMMAND ${AUTOC_PYTHON3} ${CMAKE_SOURCE_DIR}/src/analytics/flightlog_decode.py --check
                   ${CMAKE_BINARY_DIR}/fixtures/flightlog_v6.bin
                   ${CMAKE_BINARY_DIR}/fixtures/flightlog_v7.bin
                   ${CMAKE_BINARY_DIR}/fixtures/flightlog_v9.bin
                   ${CMAKE_BINARY_DIR}/fixtures/flightlog_v9_m2.bin
                   ${CMAKE_SOURCE_DIR}/flight-results/flight-20261018/flight_log_2026-10-18T19-56-02_flight_001.bin)
  set_tests_properties(flightlog_roundtrip_tests PROPERTIES FIXTURES_SETUP flightlog_v6)
  set_tests_properties(flightlog_roundtrip_m2_tests PROPERTIES FIXTURES_SETUP flightlog_v9_m2)
  set_tests_properties(flightlog_decode_py PROPERTIES FIXTURES_REQUIRED "flightlog_v6;flightlog_v9_m2")

  # 047 US2 — desktop vs. embedded unified AeroStandard pathgen parity test
  add_executable(pathgen_unified_parity_tests tests/pathgen_unified_parity_tests.cc)
  target_include_directories(pathgen_unified_parity_tests PRIVATE
    ${CMAKE_SOURCE_DIR}/xiao/include)
  target_link_libraries(pathgen_unified_parity_tests GTest::gtest GTest::gtest_main autoc_common)
  add_test(NAME pathgen_unified_parity_tests COMMAND pathgen_unified_parity_tests)

  # 047 US1 — direct LaRCSim throttle-sweep, Cn_r2 deep-stall, and Bode tests
  set(_CRRCSIM_TEST_DEPS "")
  set(_CRRCSIM_TEST_CMD "")
  if(BUILD_CRRCSIM)
    find_package(SDL REQUIRED)
    add_executable(plant_cruise_and_stall_tests
      tests/plant_cruise_and_stall_tests.cc
      crrcsim/src/global.cpp)
    target_include_directories(plant_cruise_and_stall_tests PRIVATE
      ${CMAKE_SOURCE_DIR}/crrcsim/src
      ${SDL_INCLUDE_DIR}
      ${CMAKE_BINARY_DIR})
    target_link_libraries(plant_cruise_and_stall_tests
      GTest::gtest GTest::gtest_main
      autoc_common mod_fdm mod_cntrl mod_main mod_chardevice mod_math mod_misc ${SDL_LIBRARY})
    target_compile_definitions(plant_cruise_and_stall_tests PRIVATE
      AUTOC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
    add_test(NAME plant_cruise_and_stall_tests COMMAND plant_cruise_and_stall_tests)
    set(_CRRCSIM_TEST_DEPS plant_cruise_and_stall_tests)
    set(_CRRCSIM_TEST_CMD COMMAND plant_cruise_and_stall_tests --gtest_brief=1)
  endif()

  # Run all tests after build
  add_custom_target(run_autoc_tests ALL
    DEPENDS nn_evaluator_tests nn_serialization_tests nn_population_tests
            fitness_computer_tests fitness_decomposition_tests selection_tests
            contract_evaluator_tests contract_config_tests
            contract_evolution_tests rpc_transport_tests
            msplink_quat_convention_tests nn_telemetry_tests
            cereal_version_anchor_tests nn_sensor_interface_tests
            source_dmp_loading_tests source_dmp_s3_integration_tests
            beacon_projection_tests
            tracker_plumbing_parity_tests
            airspeed_estimator_tests
            signal_model_tests
            acquisition_state_tests
            contract_tracker_config_tests
            gather_tracker_inputs_tests
            situational_inputs_tests
            tracker_dmp_roundtrip_tests
            tracker_stepper_init_tests
            arena_tests
            arena_path_fit_tests
            wind_variation_tests
            aero_path3_tests
            excess_rotation_tests
            trail_rabbit_tests
            crash_hull_tests
            derived_features_tests
            scenario_prng_tests
            camera_variation_tests
            craft_variation_tests
            inav_fw_rate_tests
            run_id_prefix_tests
            s3_run_selector_tests
            dmp_dump_tests
            energy_metric_tests
            cadence_invariance_tests
            tick_rescale_tests
            envelope_accel_inputs_tests
            recording_fidelity_tests
            ini_pair_consistency_tests
            input_mask_tests
            nn_layout_tests
            arena_recenter_tests
            nn2cpp_unroll_tests
            flightlog_roundtrip_tests
            flightlog_roundtrip_m2_tests
            ble_dl2_tests
            # 043 T021a — these two were registered via add_executable + add_test
            # (so ctest ran them) but were in NEITHER this DEPENDS list NOR the
            # COMMAND chain below, so `make` (i.e. scripts/rebuild-perf.sh, the
            # pre-run gate) never built or ran them — the same invisible-coverage
            # failure the 040 note above records for nn_telemetry_tests. Both must
            # be in DEPENDS *and* COMMAND. nn_input_scaling_tests covers the input
            # constants T023 concerns; shared_input_block_tests covers the craft
            # tail the new axes extend.
            shared_input_block_tests
            nn_input_scaling_tests
            pathgen_unified_parity_tests
            nn2cpp_m2_export_tests
            xiao_m2_synthetic_cam_tests
            ${_CRRCSIM_TEST_DEPS}
    COMMAND nn_evaluator_tests --gtest_brief=1
    COMMAND nn_serialization_tests --gtest_brief=1
    COMMAND nn_population_tests --gtest_brief=1
    COMMAND fitness_computer_tests --gtest_brief=1
    COMMAND fitness_decomposition_tests --gtest_brief=1
    COMMAND cadence_invariance_tests --gtest_brief=1
    COMMAND tick_rescale_tests --gtest_brief=1
    COMMAND envelope_accel_inputs_tests --gtest_brief=1
    COMMAND recording_fidelity_tests --gtest_brief=1
    COMMAND ini_pair_consistency_tests --gtest_brief=1
    COMMAND input_mask_tests --gtest_brief=1
    COMMAND nn_layout_tests --gtest_brief=1
    COMMAND arena_recenter_tests --gtest_brief=1
    COMMAND nn2cpp_unroll_tests --gtest_brief=1
    COMMAND flightlog_roundtrip_tests --gtest_brief=1
    COMMAND flightlog_roundtrip_m2_tests --gtest_brief=1
    COMMAND ble_dl2_tests --gtest_brief=1
    COMMAND selection_tests --gtest_brief=1
    COMMAND contract_evaluator_tests --gtest_brief=1
    COMMAND contract_config_tests --gtest_brief=1
    COMMAND contract_evolution_tests --gtest_brief=1
    COMMAND rpc_transport_tests --gtest_brief=1
    COMMAND msplink_quat_convention_tests --gtest_brief=1
    # 040 2026-07-30 -- nn_telemetry_tests was a DEPENDS (so it compiled) and an
    # add_test (so ctest ran it) but was missing from this COMMAND chain, so a
    # plain `make` -- i.e. scripts/rebuild-perf.sh, the pre-run gate -- built it
    # and never ran it. Pre-existing; found while verifying the gate really does
    # run every suite before a training launch.
    COMMAND nn_telemetry_tests --gtest_brief=1
    COMMAND cereal_version_anchor_tests --gtest_brief=1
    COMMAND nn_sensor_interface_tests --gtest_brief=1
    COMMAND source_dmp_loading_tests --gtest_brief=1
    COMMAND source_dmp_s3_integration_tests --gtest_brief=1
    COMMAND beacon_projection_tests --gtest_brief=1
    COMMAND tracker_plumbing_parity_tests --gtest_brief=1
    COMMAND airspeed_estimator_tests --gtest_brief=1
    COMMAND signal_model_tests --gtest_brief=1
    COMMAND acquisition_state_tests --gtest_brief=1
    COMMAND contract_tracker_config_tests --gtest_brief=1
    COMMAND gather_tracker_inputs_tests --gtest_brief=1
    COMMAND situational_inputs_tests --gtest_brief=1
    COMMAND tracker_dmp_roundtrip_tests --gtest_brief=1
    COMMAND tracker_stepper_init_tests --gtest_brief=1
    COMMAND arena_tests --gtest_brief=1
    COMMAND arena_path_fit_tests --gtest_brief=1
    COMMAND trail_rabbit_tests --gtest_brief=1
    COMMAND crash_hull_tests --gtest_brief=1
    COMMAND derived_features_tests --gtest_brief=1
    COMMAND scenario_prng_tests --gtest_brief=1
    COMMAND camera_variation_tests --gtest_brief=1
    COMMAND craft_variation_tests --gtest_brief=1
    COMMAND inav_fw_rate_tests --gtest_brief=1
    COMMAND run_id_prefix_tests --gtest_brief=1
    COMMAND s3_run_selector_tests --gtest_brief=1
    COMMAND dmp_dump_tests --gtest_brief=1
    COMMAND energy_metric_tests --gtest_brief=1
    # 043 T021a — run the two suites that `make` previously built-but-skipped.
    COMMAND shared_input_block_tests --gtest_brief=1
    COMMAND nn_input_scaling_tests --gtest_brief=1
    COMMAND pathgen_unified_parity_tests --gtest_brief=1
    COMMAND nn2cpp_m2_export_tests --gtest_brief=1
    COMMAND xiao_m2_synthetic_cam_tests --gtest_brief=1
    ${_CRRCSIM_TEST_CMD}
  )
endif()

# ---- T002b: wire every remaining target into `all-targets` -------------------------------------------
# Collected recursively rather than listed, so a target added later is covered without anyone remembering
# to update this. UTILITY/INTERFACE targets are skipped (nothing to build) as is all-targets itself.
function(_beacon_collect_targets out_var dir)
  get_property(_subs DIRECTORY "${dir}" PROPERTY SUBDIRECTORIES)
  get_property(_tgts DIRECTORY "${dir}" PROPERTY BUILDSYSTEM_TARGETS)
  set(_acc ${_tgts})
  foreach(_s IN LISTS _subs)
    _beacon_collect_targets(_sub "${_s}")
    list(APPEND _acc ${_sub})
  endforeach()
  set(${out_var} ${_acc} PARENT_SCOPE)
endfunction()

_beacon_collect_targets(_all_tgts "${CMAKE_CURRENT_SOURCE_DIR}")
foreach(_t IN LISTS _all_tgts)
  if(TARGET ${_t} AND NOT _t STREQUAL "all-targets")
    get_target_property(_ty ${_t} TYPE)
    if(NOT _ty STREQUAL "UTILITY" AND NOT _ty STREQUAL "INTERFACE_LIBRARY")
      add_dependencies(all-targets ${_t})
    endif()
  endif()
endforeach()
