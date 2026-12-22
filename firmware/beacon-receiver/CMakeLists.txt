# 042 camera receiver (T002, T013).
#
# TIER 0 HERE BUILDS WITH NO DEPENDENCIES AT ALL. That is the property the whole architecture rests on
# (plan.md §Structure Decision): it is why core/ runs live on the Pi, in replay on the dev box, and
# cross-compiles from WSL2 with nothing but a cross-gcc. Do not add a find_package() for core/, tools/ or
# tests/ — if something here needs a library, it belongs in io/ or app/.

# ---- beacon_core: C11, zero dependencies, no allocation after init -----------------------------------
add_library(beacon_core STATIC
  src/core/config.c
  src/core/record.c
  src/core/container.c
  src/core/reduce.c
  src/core/hipass.c
  src/core/corr.c
  src/core/track.c
  src/core/bank.c
  src/core/agc.c
  src/core/sched.c
  src/core/clock.c
  src/core/event_diff.c
  src/core/tbd.c
  src/core/engine.c
)
set_target_properties(beacon_core PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(beacon_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/core)
target_compile_options(beacon_core PRIVATE -Wall -Wextra -Wconversion -Wsign-conversion)

# Stamp the build so every record and every recording traces back to the source that produced it
# (spec §16.2). Falls back to a timestamp hash inside config.c when git is unavailable.
find_package(Git QUIET)
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=16 HEAD
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  OUTPUT_VARIABLE BR_GIT_SHA OUTPUT_STRIP_TRAILING_WHITESPACE
                  ERROR_QUIET RESULT_VARIABLE BR_GIT_RC)
  if(BR_GIT_RC EQUAL 0 AND BR_GIT_SHA)
    target_compile_definitions(beacon_core PRIVATE BCN_BUILD_ID=0x${BR_GIT_SHA}ULL)
  endif()
endif()

# ---- beacon_io: the POSIX layer — recorder + replay. Buildable on every host (no libcamera here;
# src_libcamera.cc is a separate target below because only the Pi has the library). -------------------
add_library(beacon_io STATIC
  src/io/sink_record.c
  src/io/src_replay.c
  src/io/emit_record.c
  src/io/emit_json.c
  src/io/sidecar_meta.c
  src/io/thermal_log.c
)
set_target_properties(beacon_io PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(beacon_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/io)
find_package(Threads REQUIRED)
target_link_libraries(beacon_io PUBLIC beacon_core Threads::Threads)
target_compile_options(beacon_io PRIVATE -Wall -Wextra -Wconversion -Wsign-conversion)

# ---- beacon_tools: dev-box analysis binaries, also dependency-free ------------------------------------
add_executable(beacon_bench tools/bench.c)
set_target_properties(beacon_bench PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
target_link_libraries(beacon_bench PRIVATE beacon_core)

# T006b: the golden-vector generator. Run ONLY on a format_version bump — regenerating vectors to make a
# failing test pass would defeat the mechanism the vectors exist to provide.
add_executable(beacon_gen_record_vectors tools/gen_record_vectors.c)
set_target_properties(beacon_gen_record_vectors PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
target_link_libraries(beacon_gen_record_vectors PRIVATE beacon_core)

add_executable(beacon_bcnr_info tools/bcnr_info.c)
set_target_properties(beacon_bcnr_info PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON OUTPUT_NAME bcnr_info)
target_link_libraries(beacon_bcnr_info PRIVATE beacon_io)

add_custom_target(beacon_tools COMMENT "042 receiver dev-box tools")
add_dependencies(beacon_tools beacon_bench beacon_gen_record_vectors beacon_bcnr_info)

# ---- tests: registered with CTest (T013) -------------------------------------------------------------
# See tests/bcn_test.h for why these are plain C rather than GoogleTest — short version: tasks.md names
# every test file .c, and requiring C++ plus a network FetchContent to test core/ would put a dependency
# in front of exactly the Pi and cross paths the core/shell split exists to keep dependency-free.
add_custom_target(beacon_tests COMMENT "042 receiver tests (run with: ctest -R beacon)")

set(BR_TESTS
  unit/test_config
  unit/test_versions
  unit/test_container
  unit/test_replay
  unit/test_kernels
  unit/test_corr
  unit/test_bank
  unit/test_clock_tbd
  unit/test_acquire
  equivalence/test_kernels_neon
  equivalence/test_event_neon
  golden/test_record_vectors
  golden/test_replay_parity
)

foreach(t IN LISTS BR_TESTS)
  string(REPLACE "/" "_" tname "beacon_${t}")
  add_executable(${tname} tests/${t}.c)
  set_target_properties(${tname} PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
  target_link_libraries(${tname} PRIVATE beacon_io beacon_core)
  target_include_directories(${tname} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  target_compile_options(${tname} PRIVATE -Wall -Wextra)
  # Golden-vector tests need the committed vectors; give them the source path rather than copying, so a
  # stale copy in the build tree can never be what actually passed.
  add_test(NAME ${tname} COMMAND ${tname} ${CMAKE_CURRENT_SOURCE_DIR}/tests/golden/record_vectors)
  add_dependencies(beacon_tests ${tname})
endforeach()

# T002b: these are tier-0 targets, so they join the one-command gate.
add_dependencies(all-targets beacon_core beacon_io beacon_tools beacon_tests)

# ---- the libcamera-dependent targets (T021/T022): built wherever libcamera exists ---------------------
# Native on the Pi it is found via pkg-config; in a WITH_EMBEDDED cross build it comes from the sysroot.
# On the dev box (no libcamera) these targets simply do not exist — plan.md accepts that: app/ is thin
# enough to review by eye, and everything with logic in it builds and tests everywhere.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(LIBCAMERA IMPORTED_TARGET libcamera)
endif()

if(LIBCAMERA_FOUND)
  add_library(beacon_io_camera STATIC src/io/src_libcamera.cc)
  # libcamera 0.8+ headers require C++20 (std::span in controls.h)
  set_target_properties(beacon_io_camera PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
  target_include_directories(beacon_io_camera PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/io)
  target_link_libraries(beacon_io_camera PUBLIC beacon_core PkgConfig::LIBCAMERA)
  target_compile_options(beacon_io_camera PRIVATE -Wall -Wextra)

  add_executable(beacon_record src/app/beacon_record.c)
  set_target_properties(beacon_record PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
  target_link_libraries(beacon_record PRIVATE beacon_io beacon_io_camera)
  target_compile_options(beacon_record PRIVATE -Wall -Wextra)

  add_executable(beacon_trackd src/app/beacon_trackd.cc)
  set_target_properties(beacon_trackd PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
  target_compile_definitions(beacon_trackd PRIVATE BCN_HAVE_LIBCAMERA)
  target_link_libraries(beacon_trackd PRIVATE beacon_io beacon_io_camera)
  target_compile_options(beacon_trackd PRIVATE -Wall -Wextra)

  add_dependencies(all-targets beacon_io_camera beacon_record beacon_trackd)
  message(STATUS "042 receiver: libcamera ${LIBCAMERA_VERSION} found — building beacon_record + beacon_trackd")
else()
  # trackd still builds WITHOUT libcamera: replay-only (the dev-box workflow needs exactly that).
  add_executable(beacon_trackd src/app/beacon_trackd.cc)
  set_target_properties(beacon_trackd PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(beacon_trackd PRIVATE beacon_io)
  target_compile_options(beacon_trackd PRIVATE -Wall -Wextra)
  add_dependencies(all-targets beacon_trackd)
  message(STATUS "042 receiver: libcamera not found — beacon_trackd is replay-only on this host "
                 "(the Pi build has live capture)")
endif()
