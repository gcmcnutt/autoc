// 045 M1 cleanup — host-runnable unit test verifying Xiao safety ladder
// (L2, L3, L4, L6), F-01 semantic status flags, F-13b fresh-quat resetHistory,
// F-17 -fno-finite-math-only NaN detection under -Ofast -ffast-math,
// embedded_pathgen_selector 0.05 rad sync, and Flight Log v6/v7 round-trip.
//
// Build & run on host (using Xiao's exact -Ofast -ffast-math -fno-finite-math-only flags
// + -DEIGEN_DONT_VECTORIZE matching Cortex-M4 scalar Eigen):
//   g++ -std=c++17 -DEIGEN_DONT_VECTORIZE -Ofast -ffast-math -fno-finite-math-only
//       -Ixiao/include -Iinclude -I/usr/include/eigen3 -Ibuild/_deps/cereal-src/include
//       xiao/test/test_safety_and_log_v7.cc -o /tmp/test_safety_and_log_v7 && /tmp/test_safety_and_log_v7

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

#include "autoc/eval/aircraft_state.h"
#include "autoc/imu/inav_quat_convention.h"
#include "flight_log_format.h"
#include "safety_guards.h"

// Include embedded_pathgen_selector with EMBEDDED_PATH3_RANDOM_A overridden to 0
// in a separate check via helper? Instead we verify the 0.05 rad loop directly
// after including it, and also test standard paths.
#define EMBEDDED_PATH3_RANDOM_A 0
#include "embedded_pathgen_selector.h"

static void testF01SemanticStatusFlags() {
  // Verify flight_log_format.h semantic status bits match INAV fc_msp.c & MSP.h
  static_assert(flightlog::kStatusArmed == (1u << 0), "ARMED bit 0");
  static_assert(flightlog::kStatusFailsafeActive == (1u << 1), "FAILSAFE bit 1");
  static_assert(flightlog::kStatusAngleMode == (1u << 2), "ANGLE bit 2");
  static_assert(flightlog::kStatusMspRcOverride == (1u << 3), "MSPRCOVERRIDE bit 3");
  static_assert(flightlog::kStatusRxLinkOk == (1u << 4), "RX_LINK_OK bit 4");
  static_assert(flightlog::kStatusNavPosXyValid == (1u << 5), "NAV_POS_XY bit 5");
  static_assert(flightlog::kStatusNavPosZValid == (1u << 6), "NAV_POS_Z bit 6");
  static_assert(flightlog::kStatusGpsXyValid == (1u << 7), "GPS_XY bit 7");
  static_assert(flightlog::kStatusGpsZValid == (1u << 8), "GPS_Z bit 8");
  static_assert(flightlog::kStatusManualMode == (1u << 9), "MANUAL bit 9");
  static_assert(flightlog::kStatusNavRth == (1u << 10), "NAV_RTH bit 10");
  static_assert(flightlog::kStatusNavPoshold == (1u << 11), "NAV_POSHOLD bit 11");
  static_assert(flightlog::kStatusNavAlthold == (1u << 12), "NAV_ALTHOLD bit 12");
  static_assert(flightlog::kStatusFailsafePhaseShift == 16u, "FS phase shift 16");
  static_assert(flightlog::kStatusIwdgReset == (1u << 24), "reserved bit 24 (INAV IWDG deferred)");

  // Simulate TX-off failsafe transition: ARMED + RX_LINK_OK -> RX_LINK_OK drops -> FAILSAFE_ACTIVE + phase 5 (FAILSAFE_LANDED)
  uint32_t normal_flight = flightlog::kStatusArmed | flightlog::kStatusMspRcOverride |
                           flightlog::kStatusRxLinkOk | flightlog::kStatusNavPosXyValid |
                           flightlog::kStatusNavPosZValid;
  assert((normal_flight & flightlog::kStatusArmed) != 0);
  assert((normal_flight & flightlog::kStatusFailsafeActive) == 0);
  assert((normal_flight & flightlog::kStatusRxLinkOk) != 0);
  assert(((normal_flight & flightlog::kStatusFailsafePhaseMask) >> flightlog::kStatusFailsafePhaseShift) == 0u);

  uint32_t tx_off_fs = flightlog::kStatusArmed | flightlog::kStatusFailsafeActive |
                       (5u << flightlog::kStatusFailsafePhaseShift);
  assert((tx_off_fs & flightlog::kStatusFailsafeActive) != 0);
  assert((tx_off_fs & flightlog::kStatusRxLinkOk) == 0);
  assert(((tx_off_fs & flightlog::kStatusFailsafePhaseMask) >> flightlog::kStatusFailsafePhaseShift) == 5u);

  std::printf("[PASS] F-01 semantic status flags & failsafePhase encoding\n");
}

static void testL2EngageLatch() {
  // Cold boot disarmed -> normal arming works
  safety::EngageLatch cold;
  assert(cold.observe(false) == true);
  assert(!cold.isBlocked());
  assert(!cold.just_tripped);
  assert(cold.observe(true) == true);
  assert(!cold.isBlocked());

  // In-flight reboot while armed -> blocked until full disarm -> arm cycle
  safety::EngageLatch inflight;
  assert(inflight.observe(true) == false);
  assert(inflight.isBlocked());
  assert(inflight.just_tripped);

  // Stays blocked across repeated armed ticks (regardless of RC9)
  assert(inflight.observe(true) == false);
  assert(inflight.isBlocked());
  assert(!inflight.just_tripped);

  // Disarm clears the block; subsequent arm is allowed
  assert(inflight.observe(false) == true);
  assert(!inflight.isBlocked());
  assert(inflight.observe(true) == true);
  assert(!inflight.isBlocked());

  std::printf("[PASS] L2 EngageLatch (cold boot vs in-flight armed reboot)\n");
}

static void testL3ValidationAndStaleness() {
  // Valid inputs/outputs pass
  float good_in[flightlog::kNumInputs];
  for (int i = 0; i < flightlog::kNumInputs; ++i) good_in[i] = 0.25f;
  assert(safety::nnInputsValid(good_in, flightlog::kNumInputs));
  assert(safety::nnOutputsValid(0.5f, -0.5f, 1.0f));
  assert(safety::nnOutputsValid(-1.0f, 1.0f, -1.0f));

  // F-17 proof under -Ofast -ffast-math -fno-finite-math-only: NaN and Inf MUST be caught!
  volatile float nan_val = std::numeric_limits<float>::quiet_NaN();
  volatile float inf_val = std::numeric_limits<float>::infinity();
  volatile float ninf_val = -std::numeric_limits<float>::infinity();

  good_in[17] = nan_val;
  assert(!safety::nnInputsValid(good_in, flightlog::kNumInputs));
  good_in[17] = inf_val;
  assert(!safety::nnInputsValid(good_in, flightlog::kNumInputs));
  good_in[17] = 0.0f;
  assert(safety::nnInputsValid(good_in, flightlog::kNumInputs));

  assert(!safety::nnOutputsValid(nan_val, 0.0f, 0.0f));
  assert(!safety::nnOutputsValid(0.0f, inf_val, 0.0f));
  assert(!safety::nnOutputsValid(0.0f, 0.0f, ninf_val));
  assert(!safety::nnOutputsValid(1.5f, 0.0f, 0.0f));
  assert(!safety::nnOutputsValid(0.0f, -1.2f, 0.0f));
  assert(!safety::nnOutputsValid(0.0f, 0.0f, 2.0f));

  // Stale-MSP timestamp guard
  safety::MspStalenessGuard stale;
  assert(!stale.update(100000u));
  assert(!stale.update(150000u));
  assert(!stale.update(200000u));
  // Stall at 200000u: 1, 2, 3, 4 ticks ok, 5th tick (250 ms) trips!
  assert(!stale.update(200000u));
  assert(!stale.update(200000u));
  assert(!stale.update(200000u));
  assert(!stale.update(200000u));
  assert(stale.update(200000u));
  // Advancing timestamp clears stall counter
  assert(!stale.update(250000u));

  std::printf("[PASS] L3 NN I/O NaN/Inf/range guard (-fno-finite-math-only) & MspStalenessGuard\n");
}

static void testL4StopFrameSender() {
  safety::StopFrameSender s;
  assert(!s.active());
  assert(!s.consumeTick());

  s.trigger();
  assert(s.active());
  int count = 0;
  while (s.consumeTick()) {
    count++;
  }
  assert(count == safety::StopFrameSender::kBurstTicks);
  assert(count >= 3);
  assert(!s.active());
  assert(safety::StopFrameSender::kNeutralPwm == 1500);
  assert(safety::StopFrameSender::kMotorOffPwm == 1000);

  s.trigger();
  assert(s.active());
  s.cancel();
  assert(!s.active());
  assert(!s.consumeTick());

  std::printf("[PASS] L4 StopFrameSender (4 neutral/motor-off frames then quiet)\n");
}

static void testL6StallWatchdog() {
  safety::ControlLoopStallWatchdog w;
  assert(!w.isStalled(5000u));

  w.onEngage(10000u);
  assert(!w.isStalled(10000u));
  assert(!w.isStalled(10999u));
  assert(w.isStalled(11000u));

  w.markTick(10500u);
  assert(!w.isStalled(11499u));
  assert(w.isStalled(11500u));

  // Verify unsigned 32-bit millis() wrap-around safety
  w.onEngage(0xFFFFFC18u);  // 1000 ms before wrap
  assert(!w.isStalled(0xFFFFFFFFu));
  assert(w.isStalled(0x00000000u));

  w.onDisengage();
  assert(!w.isStalled(0x00005000u));

  std::printf("[PASS] L6 ControlLoopStallWatchdog (1000 ms timeout + uint32 wrap)\n");
}

static void testF13bFreshQuatAndSO3Conjugation() {
  // 1) Verify i * q * i^-1 = (w, x, -y, -z) preserves Hamilton composition
  const float q1_inav[4] = {0.9238795f, 0.1f, -0.25f, 0.27f};
  const float q2_inav[4] = {0.8660254f, -0.2f, 0.35f, -0.29f};
  gp_quat q1_raw(q1_inav[0], q1_inav[1], q1_inav[2], q1_inav[3]);
  gp_quat q2_raw(q2_inav[0], q2_inav[1], q2_inav[2], q2_inav[3]);
  q1_raw.normalize();
  q2_raw.normalize();
  gp_quat q12_raw = q1_raw * q2_raw;
  const float q12_inav[4] = {q12_raw.w(), q12_raw.x(), q12_raw.y(), q12_raw.z()};

  gp_quat q1_aero = autoc::imu::inavQuatToAerospaceEB(q1_inav);
  gp_quat q2_aero = autoc::imu::inavQuatToAerospaceEB(q2_inav);
  gp_quat q12_aero_from_prod = autoc::imu::inavQuatToAerospaceEB(q12_inav);
  gp_quat q12_aero_composed = q1_aero * q2_aero;
  assert(std::fabs(std::fabs(q12_aero_from_prod.dot(q12_aero_composed)) - 1.0f) < 1e-5f);

  // 2) Verify F-13b: setting fresh orientation BEFORE resetHistory() seeds history
  //    with the fresh quaternion rather than the stale pre-engage quaternion.
  AircraftState st;
  st.setPosition(gp_vec3(0.0f, 0.0f, 0.0f));
  // Stale orientation: level facing North (identity)
  st.setOrientation(gp_quat::Identity());
  // Fresh orientation at engage: 90 deg right yaw (facing East, qz = +sin(45) in NED/FRD)
  const float yaw90_east_inav[4] = {0.70710678f, 0.0f, 0.0f, -0.70710678f};  // INAV yaw is N->W (+)
  gp_quat fresh_q = autoc::imu::inavQuatToAerospaceEB(yaw90_east_inav);
  // Target due East (+Y in NED): in a craft facing East, target is directly AHEAD (+X body)!
  gp_vec3 target_east(0.0f, 20.0f, 0.0f);
  gp_vec3 tangent_east(0.0f, 1.0f, 0.0f);

  st.setOrientation(fresh_q);
  st.resetHistory(target_east, tangent_east);

  // Every historical lag should see target ahead (+X body ~ 1.0, Y ~ 0.0), NOT right (+Y body)!
  gp_vec3 hist_dir = st.getHistoricalTargetDir(400);
  assert(hist_dir.x() > 0.999f);
  assert(std::fabs(hist_dir.y()) < 1e-4f);
  assert(std::fabs(hist_dir.z()) < 1e-4f);

  std::printf("[PASS] F-13b SO(3) conjugation & fresh-quat resetHistory\n");
}

static void testFlightLogV6AndV7RoundTrip() {
  using namespace flightlog;
  static_assert(kFormatVersion == 8, "v8 version");
  static_assert(sizeof(EngageHeader) == sizeof(EngageHeaderV7) + 9, "v8 EngageHeader appends 9 B");
  static_assert(sizeof(TickRecord) == sizeof(TickRecordV6) + 8, "v7+ TickRecord appends 8 B");

  const ConeConstantsLog cone{7.0f, 2.0f, 45.0f, 0.5f, 5.0f, 5.0f};
  uint8_t fw[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  uint8_t wt[8] = {9, 10, 11, 12, 13, 14, 15, 16};

  // --- v7 stream ---
  FileHeader fh7;
  initFileHeader(fh7, fw, wt, "test:045/v7", 50, cone);
  assert(validateFileHeader(fh7) == ValidateResult::kOk);
  assert(validateFileHeader(fh7, true) == ValidateResult::kOk);

  TickRecord tr7{};
  tr7.type = kTick;
  tr7.timestamp_ms = 12345;
  tr7.tick_counter = 7;
  tr7.rc_sent[0] = 1500;
  tr7.rc_sent[1] = 1250;
  tr7.rc_sent[2] = 1750;
  tr7.state_valid = 1;
  tr7.inav_timestamp_us = 987654321u;
  tr7.status_flags = kStatusArmed | kStatusMspRcOverride | kStatusRxLinkOk |
                     kStatusNavPosXyValid | kStatusNavPosZValid |
                     (3u << kStatusFailsafePhaseShift);

  std::vector<uint8_t> blob7;
  auto append = [](std::vector<uint8_t>& v, const void* p, size_t n) {
    const auto* b = static_cast<const uint8_t*>(p);
    v.insert(v.end(), b, b + n);
  };
  append(blob7, &fh7, sizeof(fh7));
  append(blob7, &tr7, sizeof(tr7));

  StreamWalker w7(blob7.data(), blob7.size());
  RecordView rv;
  assert(w7.next(rv) && rv.type == kFileHeader);
  assert(w7.formatVersion() == 7);
  assert(w7.next(rv) && rv.type == kTick);
  const TickRecord* got7 = rv.as<TickRecord>();
  assert(got7 != nullptr);
  assert(got7->inav_timestamp_us == 987654321u);
  assert(got7->status_flags == tr7.status_flags);
  assert(!w7.next(rv) && !w7.failed());

  // --- v6 stream compatibility ---
  FileHeader fh6 = fh7;
  fh6.format_version = 6;
  assert(validateFileHeader(fh6) == ValidateResult::kBadVersion);       // strict rejects v6
  assert(validateFileHeader(fh6, true) == ValidateResult::kOk);         // dual accepts v6

  TickRecordV6 tr6{};
  tr6.type = kTick;
  tr6.timestamp_ms = 54321;
  tr6.tick_counter = 2;
  tr6.rc_sent[0] = 1600;
  tr6.rc_sent[1] = 1400;
  tr6.rc_sent[2] = 1500;
  tr6.state_valid = 1;

  std::vector<uint8_t> blob6;
  append(blob6, &fh6, sizeof(fh6));
  append(blob6, &tr6, sizeof(tr6));

  StreamWalker w6(blob6.data(), blob6.size());
  assert(w6.next(rv) && rv.type == kFileHeader);
  assert(w6.formatVersion() == 6);
  assert(w6.next(rv) && rv.type == kTick);
  const TickRecordV6* got6 = rv.as<TickRecordV6>();
  assert(got6 != nullptr);
  assert(got6->timestamp_ms == 54321);
  assert(got6->rc_sent[1] == 1400);
  assert(!w6.next(rv) && !w6.failed());

  std::printf("[PASS] Flight Log v7 (inav_timestamp_us + status_flags) & v6 dual StreamWalker\n");
}

static void testEmbeddedPathgen005Rad() {
  EmbeddedPathSelector sel;
  sel.generatePath(FortyFiveDegreeAngledLoop, 0.0f, EMBEDDED_PATH_SEED);
  // 2*pi / 0.05 = 125.66 -> 126 segments (was 13 segments at 0.5 rad!)
  assert(sel.getSegmentCount() >= 125 && sel.getSegmentCount() <= 127);
  std::printf("[PASS] embedded_pathgen_selector FortyFiveDegreeAngledLoop 0.05 rad (%d segments)\n",
              sel.getSegmentCount());
}

int main() {
  testF01SemanticStatusFlags();
  testL2EngageLatch();
  testL3ValidationAndStaleness();
  testL4StopFrameSender();
  testL6StallWatchdog();
  testF13bFreshQuatAndSO3Conjugation();
  testFlightLogV6AndV7RoundTrip();
  testEmbeddedPathgen005Rad();
  std::printf("ALL XIAO SAFETY & LOG V7 HOST TESTS PASSED!\n");
  return 0;
}
