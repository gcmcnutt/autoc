// 037 T016 -- NN-layout round-trip + fail-loud tests.
//
// Contract (contracts/nn-input-layout.md "Tests"):
//   1. Round-trip: an AircraftState serialized at the current layout reads
//      back with byte-identical NN inputs/outputs.
//   2. Fail-loud: a stream carrying a DIFFERENT history-layout version
//      (e.g. a pre-037 v=2 dmp, whose bytes at the marker position are the
//      first input float) triggers a clear layout error -- never a silent
//      parse (Principle V; no cereal version bump per
//      feedback_no_cereal_versioning).

#include <gtest/gtest.h>

#include <cstring>
#include <sstream>
#include <stdexcept>
#include <string>

#include <cereal/archives/binary.hpp>
#include <cereal/types/vector.hpp>

#include "autoc/eval/aircraft_state.h"
#include "autoc/rpc/protocol.h"  // gp_vec3 / gp_quat cereal handlers

namespace {

AircraftState makeState() {
  AircraftState st{0,
                   18.0f,
                   gp_vec3(18.0f, 1.0f, -0.5f),
                   gp_quat::Identity(),
                   gp_vec3(10.0f, -20.0f, -30.0f),
                   0.25f,
                   -0.5f,
                   0.75f,
                   1234};
  // Populate the NN capture block with recognizable values.
  NNInputs in{};
  float* raw = reinterpret_cast<float*>(&in);  // raw-ok: NN-byte-format buffer
  for (int i = 0; i < NN_INPUT_COUNT; ++i) raw[i] = 0.5f + 0.25f * i;
  float out[NN_OUTPUT_COUNT];
  for (int i = 0; i < NN_OUTPUT_COUNT; ++i) out[i] = -0.5f + 0.5f * i;
  st.setNNData(in, out, NN_OUTPUT_COUNT);
  return st;
}

std::string serializeState(const AircraftState& st) {
  std::ostringstream os(std::ios::binary);
  {
    cereal::BinaryOutputArchive ar(os);
    ar(st);
  }
  return os.str();
}

TEST(NNLayout, RoundTripByteIdentical) {
  AircraftState st = makeState();
  const std::string bytes = serializeState(st);

  AircraftState back{};
  {
    std::istringstream is(bytes, std::ios::binary);
    cereal::BinaryInputArchive ar(is);
    ar(back);
  }

  // Byte-identical NN inputs + outputs after the round trip.
  EXPECT_EQ(0, std::memcmp(&st.getNNInputs(), &back.getNNInputs(),
                           sizeof(NNInputs)));
  EXPECT_EQ(0, std::memcmp(st.getNNOutputs(), back.getNNOutputs(),
                           NN_OUTPUT_COUNT * sizeof(float)));

  // And the re-serialized stream is byte-identical to the original.
  EXPECT_EQ(bytes, serializeState(back));
}

TEST(NNLayout, OldLayoutStreamFailsLoud) {
  AircraftState st = makeState();
  std::string bytes = serializeState(st);

  // Locate the count fields [inputCount=37][outputCount=3]; flip the
  // history-layout version to the pre-037 value 1 to reproduce what reading
  // an old-layout stream looks like. 038 US3 SPLIT serialize reordered the NN
  // block to [mode:1][historyLayout:4][inputCount:4][outputCount:4], so the
  // layout marker is now the 4 bytes IMMEDIATELY BEFORE the counts (pos − 4),
  // not after them.
  unsigned char needle[8];
  const uint32_t inCount = NN_INPUT_COUNT, outCount = NN_OUTPUT_COUNT;
  std::memcpy(needle, &inCount, 4);
  std::memcpy(needle + 4, &outCount, 4);
  const std::string pat(reinterpret_cast<const char*>(needle), 8);
  const size_t pos = bytes.find(pat);
  ASSERT_NE(std::string::npos, pos) << "count fields not found in stream";
  ASSERT_GE(pos, static_cast<size_t>(4)) << "no room for the layout marker before the counts";
  const uint32_t wrongLayout = 1;
  std::memcpy(&bytes[pos - 4], &wrongLayout, 4);

  AircraftState back{};
  std::istringstream is(bytes, std::ios::binary);
  cereal::BinaryInputArchive ar(is);
  try {
    ar(back);
    FAIL() << "expected a history-layout mismatch error";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(nullptr, std::strstr(e.what(), "history-layout mismatch"))
        << "unexpected error text: " << e.what();
  }
}

}  // namespace

// ============================================================================
// 044 FR-016 (c) — the layout SIGNATURE: FNV-1a 64 over the ordered slot display
// names + the layout version, computed at compile time from the ONE metadata
// table. It travels in the NN01 genome, the generated firmware and the flight
// log header, so a same-count reorder — which no count check sees — fails loud.
// ============================================================================

namespace {
constexpr SensorInputMeta kSigA[] = {{"A", "a", 7}, {"B", "b", 7}, {"C", "c", 7}};
constexpr SensorInputMeta kSigReordered[] = {{"A", "a", 7}, {"C", "c", 7}, {"B", "b", 7}};
constexpr SensorInputMeta kSigRenamed[] = {{"A", "a", 7}, {"BB", "b", 7}, {"C", "c", 7}};
// The signature hashes the ENUM name; display labels are cosmetic.
constexpr SensorInputMeta kSigRelabelled[] = {{"A", "a", 7}, {"B", "bee", 7}, {"C", "c", 7}};
// "AB" + "C" must not collide with "A" + "BC" (names are separated, not concatenated).
constexpr SensorInputMeta kSigJoin1[] = {{"AB", "x", 7}, {"C", "y", 7}};
constexpr SensorInputMeta kSigJoin2[] = {{"A", "x", 7}, {"BC", "y", 7}};
}  // namespace

TEST(NNLayoutSignature, StableForAFixedTableAndSensitiveToOrderNamesAndVersion_044) {
    constexpr uint64_t a = nnLayoutSignature(kSigA, 3, 4);
    static_assert(a == nnLayoutSignature(kSigA, 3, 4), "signature must be a pure function");
    EXPECT_NE(a, nnLayoutSignature(kSigReordered, 3, 4));   // same count, reordered
    EXPECT_NE(a, nnLayoutSignature(kSigRenamed, 3, 4));     // same count, renamed
    EXPECT_EQ(a, nnLayoutSignature(kSigRelabelled, 3, 4));  // display label only
    EXPECT_NE(a, nnLayoutSignature(kSigA, 3, 5));           // layout version bump
    EXPECT_NE(nnLayoutSignature(kSigJoin1, 2, 4), nnLayoutSignature(kSigJoin2, 2, 4));
    EXPECT_NE(a, 0u);
}

TEST(NNLayoutSignature, BuildSignaturesComeFromTheMetadataTables_044) {
    EXPECT_EQ(kNNInputLayoutSignature,
              nnLayoutSignature(kPathgenInputMeta, static_cast<size_t>(PathgenInput::COUNT),
                                kNNHistoryLayoutVersion));
    EXPECT_EQ(kTrackerInputLayoutSignature,
              nnLayoutSignature(kTrackerInputMeta, static_cast<size_t>(TrackerInput::COUNT),
                                kNNHistoryLayoutVersion));
    EXPECT_NE(kNNInputLayoutSignature, kTrackerInputLayoutSignature);
    // Slot (enum) names fit the fixed-width name field the flight log carries.
    for (const auto& m : kPathgenInputMeta) EXPECT_LT(std::strlen(m.name), kNNSlotNameLen);
    for (const auto& m : kTrackerInputMeta) EXPECT_LT(std::strlen(m.name), kNNSlotNameLen);
}

// ============================================================================
// 044 FR-001 / FR-003 — layout v4: craft-sensor history (gyro p/q/r + accel z at
// 100 / 50 ms) sits beside its current value, oldest first, in the craft block
// M1 and M2 share. 25 + 28 = 53 (M1), 46 + 28 = 74 (M2).
// ============================================================================

TEST(NNLayoutV7, CountsWeightsAndFailLoudV6Rejection_047) {
    EXPECT_EQ(NN_COMMON_INPUT_COUNT, 24);
    EXPECT_EQ(NN_INPUT_COUNT, 49);
    EXPECT_EQ(static_cast<int>(PathgenInput::COUNT), 49);
    EXPECT_EQ(static_cast<int>(TrackerInput::COUNT), 70);
    EXPECT_EQ(NN_OUTPUT_COUNT, 3);
    EXPECT_EQ(TRACKER_NN_OUTPUT_COUNT, 3);
    EXPECT_EQ(NN_WEIGHT_COUNT, 2435);
    EXPECT_EQ(TRACKER_NN_WEIGHT_COUNT, 3107);
    EXPECT_EQ(kNNHistoryLayoutVersion, 7u);
    EXPECT_FLOAT_EQ(kCruiseSpeed_mps, 15.5f);

    // Fail-loud Layout v6 -> v7 signature break (FR-004, Constitution V):
    // v6 M1 and M2 signatures must NOT match active v7 signatures.
    constexpr uint64_t kV6PathgenSig = nnLayoutSignature(
        kPathgenInputMeta, static_cast<size_t>(PathgenInput::COUNT), 6u);
    constexpr uint64_t kV6TrackerSig = nnLayoutSignature(
        kTrackerInputMeta, static_cast<size_t>(TrackerInput::COUNT), 6u);
    EXPECT_NE(kNNInputLayoutSignature, kV6PathgenSig);
    EXPECT_NE(kTrackerInputLayoutSignature, kV6TrackerSig);
}

TEST(NNLayoutV5, CraftTailOrderAndHistoryAdjacency_046) {
    const char* kTail[] = {
        "QUAT_W", "QUAT_X", "QUAT_Y", "QUAT_Z", "AIRSPEED",
        "GYRO_P_TM2", "GYRO_P_TM1", "GYRO_P",
        "GYRO_Q_TM2", "GYRO_Q_TM1", "GYRO_Q",
        "GYRO_R_TM2", "GYRO_R_TM1", "GYRO_R",
        "ACCEL_X", "ACCEL_Y", "ACCEL_Z_TM2", "ACCEL_Z_TM1", "ACCEL_Z",
        "BOUNDARY_CLOSURE_RATE", "DIST_TO_BOUNDARY",
        "INWARD_BODY_X", "INWARD_BODY_Y", "INWARD_BODY_Z"};
    constexpr int kTailLen = sizeof(kTail) / sizeof(kTail[0]);
    static_assert(kTailLen == NN_COMMON_INPUT_COUNT, "tail table length");
    const int m1Base = static_cast<int>(PathgenInput::QUAT_W);
    const int m2Base = static_cast<int>(TrackerInput::QUAT_W);
    EXPECT_EQ(m1Base + kTailLen, static_cast<int>(PathgenInput::COUNT));   // craft block LAST
    EXPECT_EQ(m2Base + kTailLen, static_cast<int>(TrackerInput::COUNT));
    for (int i = 0; i < kTailLen; ++i) {
        EXPECT_STREQ(kPathgenInputMeta[m1Base + i].name, kTail[i]) << "M1 slot " << m1Base + i;
        EXPECT_STREQ(kTrackerInputMeta[m2Base + i].name, kTail[i]) << "M2 slot " << m2Base + i;
        EXPECT_STREQ(kPathgenInputMeta[m1Base + i].display_name,
                     kTrackerInputMeta[m2Base + i].display_name);
    }
    // The enum, the struct and the table agree on where each history slot lives.
    EXPECT_EQ(offsetof(CraftCommonInputs, gyro_q_tm2) / sizeof(float),
              static_cast<size_t>(static_cast<int>(PathgenInput::GYRO_Q_TM2) - m1Base));
    EXPECT_EQ(offsetof(CraftCommonInputs, accel_z) / sizeof(float),
              static_cast<size_t>(static_cast<int>(PathgenInput::ACCEL_Z) - m1Base));
    // One definition of the lags: 100 / 50 / 0 ms, integral ticks.
    EXPECT_EQ(kNNCraftHistoryLagsMsec[0], 100);
    EXPECT_EQ(kNNCraftHistoryLagsMsec[1], 50);
    EXPECT_EQ(kNNCraftHistoryLagsMsec[2], 0);
}
