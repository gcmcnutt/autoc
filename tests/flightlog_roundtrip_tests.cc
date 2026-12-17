// 039 T011 — versioned binary flight log round-trip tests
// (contracts/flight-log-format.md §Tests, written FAILING-FIRST before
// xiao/include/flight_log_format.h exists — T012 makes these green).
//
// The format header is the single shared definition compiled by BOTH the
// xiao firmware and this desktop test target (plan.md: the xiao build cannot
// link desktop code, so the shared artifact is the contract + this header).
//
// Covered here (contract "Tests (write first)"):
//   1. Encode→decode round trip: every field |decoded − original| ≤ the
//      field's quantization step (1/scale).
//   2. Version loud-fail: validateFileHeader rejects version+1.
//   3. Scale-CRC loud-fail: corrupting a scale entry breaks the CRC.
//   4. Saturation: out-of-range input saturates (never wraps) and decodes
//      to the rail value, sign preserved.
//   5. Budget arithmetic: TickRecord ≤ 100 B (also a static_assert in the
//      header itself).
//   6. Stream walk: a synthetic file (FileHeader + EngageHeader + ticks +
//      0x00 buffer padding + event + span summary) parses record-for-record;
//      padding bytes between records are skipped; unknown type byte is a
//      loud parse error, not a silent skip.

#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "flight_log_format.h"

// 043 v5 — the fitness cone the header now carries. Values mirror autoc.ini so
// a failure reads against the real numbers rather than placeholders.
static const flightlog::ConeConstantsLog kTestCone{7.0f, 2.0f, 45.0f, 0.5f, 5.0f, 5.0f};

using namespace flightlog;

namespace {

// Convenience: writer-side scale table (the contract's v1 table).
struct ScaleTableFixture {
  float scales[kNumScaledFields];
  ScaleTableFixture() { defaultScaleTable(scales); }
};

TEST(FlightLogFormat, TickRecordBudget) {
  // v9 (047): TickRecord appends target_quat[4] (+8 B) over frozen TickRecordV7
  // (148 B M1 / 190 B M2 -> 156 B M1 / 198 B M2).
  const size_t expected_v6 =
      1u + 4u + 2u + 2u * kNumInputs + 2u * kNumOutputs + 18u + 1u + 1u + 6u + 1u
      + 2u /* v5 step_score */;
  EXPECT_EQ(sizeof(TickRecordV6), expected_v6)
      << "frozen TickRecordV6 layout drifted";
  EXPECT_EQ(sizeof(TickRecordV7), expected_v6 + 4u + 4u)
      << "frozen TickRecordV7 layout drifted";
  EXPECT_EQ(sizeof(TickRecord), expected_v6 + 4u /* inav_timestamp_us */
                                            + 4u /* status_flags */
                                            + 8u /* v9 target_quat[4] */)
      << "packed v9 TickRecord grew padding, or kNumInputs drifted from the NN vector";
  EXPECT_EQ(sizeof(EngageHeaderV7), 29u);
  EXPECT_EQ(sizeof(EngageHeaderV8), 38u);
  EXPECT_EQ(sizeof(EngageHeader), 50u);
  // Two 3-minute spans at 20 Hz must fit in 70% of the flash log region.
  EXPECT_LE(sizeof(TickRecord) * kBudgetTicks, (kFlashLogRegionBytes * 7u) / 10u);
}

TEST(FlightLogFormat, InputBlockCoversTheWholeNNVector) {
#ifdef AUTOC_MODE_TRACKER
  EXPECT_EQ(kNumInputs, static_cast<int>(TrackerInput::COUNT));
  const int accel_slot = static_cast<int>(TrackerInput::ACCEL_X);
#else
  EXPECT_EQ(kNumInputs, static_cast<int>(PathgenInput::COUNT));
  const int accel_slot = static_cast<int>(PathgenInput::ACCEL_X);
#endif
  ScaleTableFixture t;
  EXPECT_TRUE(scaleTableComplete(t.scales));
  const float accel_scale = t.scales[accel_slot];
  EXPECT_LE(accel_scale * 1.4f, 32767.0f)
      << "an 11.2 g excursion must survive quantization unclipped";
}

TEST(FlightLogFormat, RoundTripWithinQuantizationStep) {
  ScaleTableFixture t;
  float inputs[kNumInputs] = {0};
#ifdef AUTOC_MODE_TRACKER
  auto set = [&inputs](TrackerInput slot, float v) {
    inputs[static_cast<int>(slot)] = v;
  };
  for (int i = static_cast<int>(TrackerInput::BEACON_L_X_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_L_Y_NOW); i++)
    inputs[i] = -0.8f + 0.12f * (float)(i - static_cast<int>(TrackerInput::BEACON_L_X_TM5));
  for (int i = static_cast<int>(TrackerInput::BEACON_L_CEP_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_L_CEP_NOW); i++)
    inputs[i] = (i % 2 == 0) ? 0.0f : 1.5f;
  for (int i = static_cast<int>(TrackerInput::BEACON_R_X_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_R_Y_NOW); i++)
    inputs[i] = 0.7f - 0.1f * (float)(i - static_cast<int>(TrackerInput::BEACON_R_X_TM5));
  for (int i = static_cast<int>(TrackerInput::BEACON_R_CEP_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_R_CEP_NOW); i++)
    inputs[i] = 0.0f;
  for (int i = static_cast<int>(TrackerInput::BEACON_PAIR_SPAN_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_PAIR_SPAN_NOW); i++)
    inputs[i] = -0.5f + 0.25f * (float)(i - static_cast<int>(TrackerInput::BEACON_PAIR_SPAN_TM5));
  set(TrackerInput::SPAN_RATE, 2.35f);
  set(TrackerInput::TARGET_TILT_SIN, 0.5f);
  set(TrackerInput::TARGET_TILT_COS, 0.866f);
  set(TrackerInput::TIME_SINCE_SEEN, 0.46f);
  set(TrackerInput::QUAT_W, 0.7071f);
  set(TrackerInput::QUAT_X, -0.7071f);
  set(TrackerInput::QUAT_Y, 0.5f);
  set(TrackerInput::QUAT_Z, -0.5f);
  set(TrackerInput::AIRSPEED, 1.12f);
  set(TrackerInput::GYRO_P, -1.047f);
  set(TrackerInput::GYRO_Q, 0.417f);
  set(TrackerInput::GYRO_R, -0.0017f);
  set(TrackerInput::ACCEL_X, 0.12f);
  set(TrackerInput::ACCEL_Y, -1.4f);
  set(TrackerInput::ACCEL_Z, 0.98f);
  set(TrackerInput::BOUNDARY_CLOSURE_RATE, -0.62f);
  set(TrackerInput::DIST_TO_BOUNDARY, 0.42f);
  set(TrackerInput::INWARD_BODY_X, 0.1f);
  set(TrackerInput::INWARD_BODY_Y, -0.9f);
  set(TrackerInput::INWARD_BODY_Z, 0.3f);
#else
  auto set = [&inputs](PathgenInput slot, float v) {
    inputs[static_cast<int>(slot)] = v;
  };
  const int kTgtBase = static_cast<int>(PathgenInput::TARGET_X_TM5);
  const int kDistBase = static_cast<int>(PathgenInput::DIST_TM5);
  for (int i = kTgtBase; i < kDistBase; i++)
    inputs[i] = -1.0f + 2.0f * (float)(i - kTgtBase) / (float)(kDistBase - kTgtBase - 1);
  for (int i = kDistBase; i < static_cast<int>(PathgenInput::CLOSING_RATE); i++)
    inputs[i] = 0.142f + 0.55f * (float)(i - kDistBase);
  set(PathgenInput::CLOSING_RATE, -1.406f);
  set(PathgenInput::QUAT_W, 0.7071f);
  set(PathgenInput::QUAT_X, -0.7071f);
  set(PathgenInput::QUAT_Y, 0.5f);
  set(PathgenInput::QUAT_Z, -0.5f);
  set(PathgenInput::AIRSPEED, 1.12f);
  set(PathgenInput::GYRO_P, -1.047f);
  set(PathgenInput::GYRO_Q, 0.417f);
  set(PathgenInput::GYRO_R, -0.0017f);
  set(PathgenInput::ACCEL_X, 0.12f);
  set(PathgenInput::ACCEL_Y, -1.4f);
  set(PathgenInput::ACCEL_Z, 0.98f);
  set(PathgenInput::BOUNDARY_CLOSURE_RATE, -0.62f);
  set(PathgenInput::DIST_TO_BOUNDARY, 0.42f);
  set(PathgenInput::INWARD_BODY_X, 0.1f);
  set(PathgenInput::INWARD_BODY_Y, -0.9f);
  set(PathgenInput::INWARD_BODY_Z, 0.3f);
#endif

  float outputs[kNumOutputs] = {-0.335f, 0.998f, 0.0421f};
  float pos[3] = {-87.32f, 41.07f, -55.5f};
  float vel[3] = {17.8f, -3.2f, 1.05f};
  float rabbit[3] = {-90.11f, 44.9f, -61.02f};
  float target_quat[4] = {0.85355f, 0.35355f, -0.14645f, 0.35355f};

  TickRecord rec;
  std::memset(&rec, 0, sizeof(rec));
  rec.type = kTick;
  encodeTick(inputs, outputs, pos, vel, rabbit, /*step_score=*/0.375f, t.scales, rec);
  encodeTargetQuat(target_quat, rec);
  rec.status_flags = kStatusArmed | kStatusVirtualHullContact;

  float back_in[kNumInputs], back_out[kNumOutputs];
  float back_pos[3], back_vel[3], back_rabbit[3], back_tq[4];
  decodeTick(rec, t.scales, back_in, back_out, back_pos, back_vel, back_rabbit);
  decodeTargetQuat(rec, back_tq);

  for (int i = 0; i < kNumInputs; i++) {
    const float step = 1.0f / t.scales[i];
    EXPECT_LE(std::abs(back_in[i] - inputs[i]), step)
        << "input slot " << i << " scale " << t.scales[i];
  }
  for (int i = 0; i < kNumOutputs; i++) {
    const float step = 1.0f / t.scales[kNumInputs + i];
    EXPECT_LE(std::abs(back_out[i] - outputs[i]), step) << "output " << i;
  }
  for (int i = 0; i < 3; i++) {
    EXPECT_LE(std::abs(back_pos[i] - pos[i]), 1.0f / kScalePosM) << "pos " << i;
    EXPECT_LE(std::abs(back_vel[i] - vel[i]), 1.0f / kScaleSpeed) << "vel " << i;
    EXPECT_LE(std::abs(back_rabbit[i] - rabbit[i]), 1.0f / kScalePosM) << "rabbit " << i;
  }
  for (int i = 0; i < 4; i++) {
    EXPECT_LE(std::abs(back_tq[i] - target_quat[i]), 1.0f / kScaleUnit) << "target_quat " << i;
  }
  EXPECT_NE(rec.status_flags & kStatusVirtualHullContact, 0u);
}

TEST(FlightLogFormat, FileHeaderValidatesCleanAndRejectsVersionBump) {
  uint8_t fw[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  uint8_t wt[8] = {9, 10, 11, 12, 13, 14, 15, 16};
  FileHeader h;
  initFileHeader(h, fw, wt, "test:program/gen0000.dmp.zst", /*tick_ms=*/50, kTestCone);

  EXPECT_EQ(validateFileHeader(h), ValidateResult::kOk);
  EXPECT_EQ(h.magic, kMagic);
  EXPECT_EQ(h.format_version, kFormatVersion);
  EXPECT_EQ(h.tick_ms, 50);
  EXPECT_EQ(0, std::memcmp(h.firmware_id, fw, 8));
  EXPECT_EQ(0, std::memcmp(h.weight_id, wt, 8));
  // v3: program string round-trips NUL-terminated (and NUL-padded to 96).
  EXPECT_STREQ(h.program, "test:program/gen0000.dmp.zst");
  EXPECT_EQ(h.program[sizeof(h.program) - 1], '\0');

  // Contract: decoder rejects a header with version+1 — loud, not best-effort.
  FileHeader bumped = h;
  bumped.format_version = kFormatVersion + 1;
  EXPECT_EQ(validateFileHeader(bumped), ValidateResult::kBadVersion);

  // And a wrong magic is not a flight log at all.
  FileHeader wrongMagic = h;
  wrongMagic.magic ^= 0xFF;
  EXPECT_EQ(validateFileHeader(wrongMagic), ValidateResult::kBadMagic);
}

TEST(FlightLogFormat, ScaleTableCrcLoudFail) {
  uint8_t fw[8] = {0}, wt[8] = {0};
  FileHeader h;
  initFileHeader(h, fw, wt, "test:program/gen0000.dmp.zst", 50, kTestCone);
  ASSERT_EQ(validateFileHeader(h), ValidateResult::kOk);

  // Corrupt one scale entry: the stored CRC no longer matches.
  h.scales[24] *= 2.0f;
  EXPECT_EQ(validateFileHeader(h), ValidateResult::kBadScaleCrc);

  // Corrupt the CRC itself over an intact table: same loud failure.
  FileHeader h2;
  initFileHeader(h2, fw, wt, "test:program/gen0000.dmp.zst", 50, kTestCone);
  h2.scale_table_crc ^= 0xDEADBEEF;
  EXPECT_EQ(validateFileHeader(h2), ValidateResult::kBadScaleCrc);
}

TEST(FlightLogFormat, SaturationNeverWraps) {
  ScaleTableFixture t;

#ifdef AUTOC_MODE_TRACKER
  const int kWideSlot = static_cast<int>(TrackerInput::SPAN_RATE);
  const int kUnitSlot = static_cast<int>(TrackerInput::QUAT_W);
#else
  const int kWideSlot = static_cast<int>(PathgenInput::DIST_TM5);
  const int kUnitSlot = static_cast<int>(PathgenInput::TARGET_X_TM5);
#endif
  const float rail = 32767.0f / t.scales[kWideSlot];
  int16_t enc = encodeScaled(5000.0f, t.scales[kWideSlot]);
  EXPECT_EQ(enc, INT16_MAX);
  EXPECT_FLOAT_EQ(decodeScaled(enc, t.scales[kWideSlot]), rail);

  int16_t encNeg = encodeScaled(-5000.0f, t.scales[kWideSlot]);
  EXPECT_EQ(encNeg, -INT16_MAX);  // symmetric clamp: -32767, not -32768
  EXPECT_FLOAT_EQ(decodeScaled(encNeg, t.scales[kWideSlot]), -rail);

  // Unit-bounded slot: 1.0001 saturates to exactly the +1 rail.
  int16_t encUnit = encodeScaled(1.0001f, t.scales[kUnitSlot]);
  EXPECT_EQ(encUnit, INT16_MAX);
  EXPECT_FLOAT_EQ(decodeScaled(encUnit, t.scales[kUnitSlot]), 1.0f);
}

TEST(FlightLogFormat, StreamWalkSkipsPaddingAndFailsLoudOnUnknownType) {
  uint8_t fw[8] = {0xAA}, wt[8] = {0xBB};
  FileHeader fh;
  initFileHeader(fh, fw, wt, "test:program/gen0000.dmp.zst", 50, kTestCone);

  EngageHeader eh;
  std::memset(&eh, 0, sizeof(eh));
  eh.type = kEngageHeader;
  eh.engage_timestamp_ms = 120000;
  eh.span_id = 1;
  eh.origin_ned[0] = 1.5f; eh.origin_ned[1] = -2.5f; eh.origin_ned[2] = -30.0f;
  eh.floor_z_ned = 17.5f;
  eh.ceiling_z_ned = -77.5f;
  eh.path_index = 3;
  eh.wind_snapshot_ned[0] = -4.25f;
  eh.wind_snapshot_ned[1] = 2.75f;
  eh.wind_snapshot_flags = kWindSnapLatched | kWindSnapFreshThisSpan | kWindSnapInavValid;
  eh.source_scenario_index = 272;
  const uint8_t libId[8] = {0xde, 0xad, 0xbe, 0xef, 0x01, 0x23, 0x45, 0x67};
  std::memcpy(eh.source_library_id, libId, 8);

  ScaleTableFixture t;
  float in[kNumInputs] = {0}, out[kNumOutputs] = {0.1f, -0.2f, 0.3f};
  float pos[3] = {1.0f, 2.0f, -30.0f}, vel[3] = {12.0f, 0.0f, -1.0f},
        rabbit[3] = {5.0f, 6.0f, -32.0f};
  TickRecord tick;
  std::memset(&tick, 0, sizeof(tick));
  tick.type = kTick;
  tick.timestamp_ms = 120050;
  tick.tick_counter = 0;
  tick.recurrent_reset = 1;
  encodeTick(in, out, pos, vel, rabbit, /*step_score=*/0.375f, t.scales, tick);

  EventRecord ev;
  ev.type = kEvent;
  ev.timestamp_ms = 130000;
  ev.code = kEventDisengage;
  ev.value = 0;

  SpanSummary ss;
  std::memset(&ss, 0, sizeof(ss));
  ss.type = kSpanSummary;
  ss.timestamp_ms = 130001;
  ss.span_id = 1;
  ss.ticks = 42;

  // Armed-not-engaged breadcrumb (raw frame), pre-span.
  FlightStateRecord fs;
  std::memset(&fs, 0, sizeof(fs));
  fs.type = kFlightState;
  fs.timestamp_ms = 119000;
  fs.pos_raw[0] = encodeScaled(3.5f, t.scales[kScalePosBase]);
  fs.quat[0] = encodeScaled(1.0f, kScaleUnit);

  // Assemble a stream with word-alignment padding (0x00) between records,
  // exactly what the flash buffer staging produces at buffer boundaries.
  std::vector<uint8_t> blob;
  auto append = [&blob](const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    blob.insert(blob.end(), b, b + n);
  };
  append(&fh, sizeof(fh));
  blob.insert(blob.end(), 3, 0x00);  // padding
  append(&fs, sizeof(fs));
  append(&fs, sizeof(fs));
  append(&eh, sizeof(eh));
  for (int i = 0; i < 3; i++) {
    tick.tick_counter = static_cast<uint16_t>(i);
    tick.recurrent_reset = (i == 0) ? 1 : 0;
    append(&tick, sizeof(tick));
  }
  blob.insert(blob.end(), 5, 0x00);  // padding
  append(&ev, sizeof(ev));
  append(&ss, sizeof(ss));
  blob.insert(blob.end(), 7, 0x00);  // trailing pad

  // Walk: expect exactly the record sequence back.
  StreamWalker w(blob.data(), blob.size());
  const FileHeader* gotFh = nullptr;
  const EngageHeader* gotEh = nullptr;
  int tickCount = 0, eventCount = 0, summaryCount = 0, flightStateCount = 0;
  RecordView v;
  while (w.next(v)) {
    switch (v.type) {
      case kFileHeader: gotFh = v.as<FileHeader>(); break;
      case kEngageHeader: gotEh = v.as<EngageHeader>(); break;
      case kFlightState: {
        const FlightStateRecord* fr = v.as<FlightStateRecord>();
        EXPECT_FLOAT_EQ(decodeScaled(fr->pos_raw[0], gotFh->scales[kScalePosBase]), 3.5f);
        flightStateCount++;
        break;
      }
      case kTick: {
        const TickRecord* tr = v.as<TickRecord>();
        EXPECT_EQ(tr->tick_counter, tickCount);
        EXPECT_EQ(tr->recurrent_reset, tickCount == 0 ? 1 : 0);
        tickCount++;
        break;
      }
      case kEvent: eventCount++; break;
      case kSpanSummary: summaryCount++; break;
      default: FAIL() << "unexpected record type " << (int)v.type;
    }
  }
  EXPECT_FALSE(w.failed()) << "clean stream must not report a parse error";
  ASSERT_NE(gotFh, nullptr);
  EXPECT_EQ(validateFileHeader(*gotFh), ValidateResult::kOk);
  ASSERT_NE(gotEh, nullptr);
  EXPECT_EQ(gotEh->span_id, 1);
  EXPECT_FLOAT_EQ(gotEh->floor_z_ned, 17.5f);
  EXPECT_FLOAT_EQ(gotEh->wind_snapshot_ned[0], -4.25f);
  EXPECT_FLOAT_EQ(gotEh->wind_snapshot_ned[1],  2.75f);
  EXPECT_EQ(gotEh->wind_snapshot_flags,
            kWindSnapLatched | kWindSnapFreshThisSpan | kWindSnapInavValid);
  EXPECT_EQ(gotEh->source_scenario_index, 272);
  EXPECT_EQ(0, std::memcmp(gotEh->source_library_id, libId, 8));
  EXPECT_EQ(tickCount, 3);
  EXPECT_EQ(eventCount, 1);
  EXPECT_EQ(summaryCount, 1);
  EXPECT_EQ(flightStateCount, 2);

  // Unknown record type: loud parse failure (never a silent skip).
  std::vector<uint8_t> bad(blob);
  bad.push_back(0x7F);  // garbage type byte after trailing pad
  bad.push_back(0x01);
  StreamWalker wb(bad.data(), bad.size());
  while (wb.next(v)) {}
  EXPECT_TRUE(wb.failed());

  // Truncated mid-record: also loud.
  std::vector<uint8_t> trunc(blob.begin(), blob.begin() + sizeof(fh) + 3 + 10);
  StreamWalker wt2(trunc.data(), trunc.size());
  while (wt2.next(v)) {}
  EXPECT_TRUE(wt2.failed());
}

// ---------------------------------------------------------------------------
// 044 FR-016 (b)/(c) — v6: the layout travels WITH the log. The header carries
// the input/output counts, the layout version, the layout signature and the
// ordered slot-name table, so a decoder builds its columns from the file and
// never from a compiled-in or hand-copied list. A same-count reorder changes
// the signature; validateFileHeader refuses a header from another layout.
// ---------------------------------------------------------------------------

TEST(FlightLogFormatV6, HeaderCarriesTheLayout_044) {
  EXPECT_EQ(kFormatVersion, 9);
  EXPECT_EQ(kMinSupportedVersion, 6);
  uint8_t fw[8] = {0}, wt[8] = {0};
  FileHeader h;
  initFileHeader(h, fw, wt, "test:program/gen0000.dmp.zst", 50, kTestCone);
  ASSERT_EQ(validateFileHeader(h), ValidateResult::kOk);
  EXPECT_EQ(h.num_inputs, kNumInputs);
  EXPECT_EQ(h.num_outputs, kNumOutputs);
  EXPECT_EQ(h.layout_version, kNNHistoryLayoutVersion);
  EXPECT_EQ(h.layout_signature, kLayoutSignature);
  const SensorInputMeta* meta = kInputMeta();
  for (int i = 0; i < kNumInputs; i++) {
    EXPECT_STREQ(h.input_names[i], meta[i].name) << "slot " << i;
    EXPECT_EQ(h.input_names[i][kNNSlotNameLen - 1], '\0');
  }
  // The names hash back to the signature (a decoder can verify the table).
  EXPECT_EQ(headerLayoutSignature(h), h.layout_signature);
}

TEST(FlightLogFormatV7, DualVersionV6AndV7ValidationAndStreamWalk) {
  uint8_t fw[8] = {1}, wt[8] = {2};
  FileHeader h6;
  initFileHeader(h6, fw, wt, "fixture:045/dual_v6", 50, kTestCone);
  h6.format_version = 6;
  EXPECT_EQ(validateFileHeader(h6, /*allow_legacy=*/false), ValidateResult::kBadVersion);
  EXPECT_EQ(validateFileHeader(h6, /*allow_legacy=*/true), ValidateResult::kOk);

  // Build a genuine v6 stream using TickRecordV6 and verify StreamWalker
  // auto-detects v6 from FileHeader and sizes TickRecordV6 cleanly.
  std::vector<uint8_t> v6blob;
  auto putV6 = [&v6blob](const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    v6blob.insert(v6blob.end(), b, b + n);
  };
  putV6(&h6, sizeof(h6));
  EngageHeaderV7 e{};
  e.type = kEngageHeader; e.engage_timestamp_ms = 2000; e.span_id = 1; e.path_index = 1;
  putV6(&e, sizeof(e));
  TickRecordV6 t6{};
  t6.type = kTick;
  t6.timestamp_ms = 2050;
  t6.tick_counter = 0;
  t6.rc_sent[0] = 1600;
  t6.rc_sent[1] = 1300;
  t6.rc_sent[2] = 1750;
#ifdef AUTOC_MODE_TRACKER
  const int airspeed_slot = static_cast<int>(TrackerInput::AIRSPEED);
#else
  const int airspeed_slot = static_cast<int>(PathgenInput::AIRSPEED);
#endif
  t6.inputs[airspeed_slot] = encodeScaled(1.25f, h6.scales[airspeed_slot]);
  putV6(&t6, sizeof(t6));

  StreamWalker w6(v6blob.data(), v6blob.size());
  RecordView rv;
  int v6ticks = 0;
  while (w6.next(rv)) {
    if (rv.type == kTick) {
      const TickRecordV6* got = rv.as<TickRecordV6>();
      ASSERT_NE(got, nullptr);
      EXPECT_EQ(rv.as<TickRecord>(), nullptr);  // distinct size from v9
      EXPECT_EQ(got->timestamp_ms, 2050u);
      EXPECT_EQ(got->rc_sent[1], 1300u);
      float in[kNumInputs], out[kNumOutputs], pos[3], vel[3], rab[3];
      decodeTick(*got, h6.scales, in, out, pos, vel, rab);
      EXPECT_NEAR(in[airspeed_slot], 1.25f, 1e-3f);
      v6ticks++;
    }
  }
  EXPECT_FALSE(w6.failed());
  EXPECT_EQ(v6ticks, 1);

  // Build a genuine v7 stream (EngageHeaderV7 + TickRecordV7) and verify
  // inav_timestamp_us + status_flags round-trip under multi-version StreamWalker.
  FileHeader h7;
  initFileHeader(h7, fw, wt, "fixture:045/dual_v7", 50, kTestCone);
  h7.format_version = 7;
  ASSERT_EQ(validateFileHeader(h7, /*allow_legacy=*/true), ValidateResult::kOk);
  std::vector<uint8_t> v7blob;
  auto putV7 = [&v7blob](const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    v7blob.insert(v7blob.end(), b, b + n);
  };
  putV7(&h7, sizeof(h7));
  putV7(&e, sizeof(e));
  TickRecordV7 t7{};
  t7.type = kTick;
  t7.timestamp_ms = 2050;
  t7.tick_counter = 0;
  t7.inav_timestamp_us = 123456789u;
  t7.status_flags = kStatusArmed | kStatusMspRcOverride | kStatusRxLinkOk | kStatusNavPosXyValid;
  putV7(&t7, sizeof(t7));

  StreamWalker w7(v7blob.data(), v7blob.size());
  int v7ticks = 0;
  while (w7.next(rv)) {
    if (rv.type == kTick) {
      const TickRecordV7* got = rv.as<TickRecordV7>();
      ASSERT_NE(got, nullptr);
      EXPECT_EQ(got->inav_timestamp_us, 123456789u);
      EXPECT_EQ(got->status_flags,
                kStatusArmed | kStatusMspRcOverride | kStatusRxLinkOk | kStatusNavPosXyValid);
      v7ticks++;
    }
  }
  EXPECT_FALSE(w7.failed());
  EXPECT_EQ(v7ticks, 1);
}

TEST(FlightLogFormatV6, HeaderFromAnotherLayoutIsRefused_044) {
  uint8_t fw[8] = {0}, wt[8] = {0};
  FileHeader h;
  initFileHeader(h, fw, wt, "test:program/gen0000.dmp.zst", 50, kTestCone);
  FileHeader sig = h;  sig.layout_signature ^= 1;               // same count, other layout
  EXPECT_EQ(validateFileHeader(sig), ValidateResult::kBadLayout);
  FileHeader cnt = h;  cnt.num_inputs = static_cast<uint16_t>(kNumInputs + 1);
  EXPECT_EQ(validateFileHeader(cnt), ValidateResult::kBadLayout);
  FileHeader swapped = h;                                      // a reordered name table
  std::swap(swapped.input_names[0], swapped.input_names[1]);
  EXPECT_EQ(validateFileHeader(swapped), ValidateResult::kBadLayout);
}

// Writes BOTH the v6 and v7 fixtures the Python decoder's ctest
// (flightlog_decode_py) reads: header, one span of 5 ticks with a known
// pattern, a summary. Inputs are i/100 + tick/1000 so a decoder that mis-maps
// a column reads a wrong value.
TEST(FlightLogFormatV6, WritesTheDecoderFixture_044) {
  uint8_t fw[8] = {1}, wt[8] = {2};
  const std::string dir = FLIGHTLOG_FIXTURE_DIR;
  std::string mk = "mkdir -p '" + dir + "'";
  ASSERT_EQ(std::system(mk.c_str()), 0);

  // --- v9 fixture (M1 or M2 depending on AUTOC_MODE_TRACKER) ---
  {
    FileHeader h;
#ifdef AUTOC_MODE_TRACKER
    const std::string v9file = dir + "/flightlog_v9_m2.bin";
    initFileHeader(h, fw, wt, "fixture:047/flightlog_v9_m2", 50, kTestCone);
#else
    const std::string v9file = dir + "/flightlog_v9.bin";
    initFileHeader(h, fw, wt, "fixture:047/flightlog_v9", 50, kTestCone);
#endif
    std::vector<uint8_t> out;
    auto put = [&out](const void* p, size_t n) {
      const uint8_t* b = static_cast<const uint8_t*>(p);
      out.insert(out.end(), b, b + n);
    };
    put(&h, sizeof(h));
    EngageHeader e{};
    e.type = kEngageHeader; e.engage_timestamp_ms = 1000; e.span_id = 1; e.path_index = 2;
#ifdef AUTOC_MODE_TRACKER
    e.source_scenario_index = 33;
    const uint8_t lid[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    std::memcpy(e.source_library_id, lid, 8);
#else
    e.source_scenario_index = -1;
#endif
    put(&e, sizeof(e));
    for (int k = 0; k < 5; k++) {
      float in[kNumInputs], o[kNumOutputs] = {0.1f, -0.2f, 0.3f};
      float pos[3] = {1.0f, 2.0f, -3.0f}, vel[3] = {10.0f, 0.0f, 0.0f}, rab[3] = {5.0f, 0.0f, -3.0f};
      float tq[4] = {0.9239f, 0.0f, 0.3827f, 0.0f};
      for (int i = 0; i < kNumInputs; i++) in[i] = 0.01f * i + 0.001f * k;
      TickRecord t{};
      t.type = kTick; t.timestamp_ms = 1000 + 50u * k; t.tick_counter = static_cast<uint16_t>(k);
      t.inav_timestamp_us = 5000000u + 50000u * k;
      t.status_flags = kStatusArmed | kStatusMspRcOverride | kStatusRxLinkOk |
                       (k == 2 ? kStatusVirtualHullContact : 0u);
      encodeTick(in, o, pos, vel, rab, 0.0f, h.scales, t);
      encodeTargetQuat(tq, t);
      put(&t, sizeof(t));
    }
    SpanSummary ss{};
    ss.type = kSpanSummary; ss.timestamp_ms = 1300; ss.span_id = 1; ss.ticks = 5; ss.ticks_logged = 5;
    put(&ss, sizeof(ss));

    StreamWalker w(out.data(), out.size());
    RecordView rv; int n = 0;
    while (w.next(rv)) n++;
    EXPECT_FALSE(w.failed());
    EXPECT_EQ(n, 1 + 1 + 5 + 1);

    FILE* f = std::fopen(v9file.c_str(), "wb");
    ASSERT_NE(f, nullptr);
    ASSERT_EQ(std::fwrite(out.data(), 1, out.size(), f), out.size());
    std::fclose(f);
  }

#ifndef AUTOC_MODE_TRACKER
  // --- v7 fixture (backward-compat verification) ---
  {
    FileHeader h;
    initFileHeader(h, fw, wt, "fixture:045/flightlog_v7", 50, kTestCone);
    h.format_version = 7;
    std::vector<uint8_t> out;
    auto put = [&out](const void* p, size_t n) {
      const uint8_t* b = static_cast<const uint8_t*>(p);
      out.insert(out.end(), b, b + n);
    };
    put(&h, sizeof(h));
    EngageHeaderV7 e{};
    e.type = kEngageHeader; e.engage_timestamp_ms = 1000; e.span_id = 1; e.path_index = 2;
    put(&e, sizeof(e));
    for (int k = 0; k < 5; k++) {
      float in[kNumInputs], o[kNumOutputs] = {0.1f, -0.2f, 0.3f};
      float pos[3] = {1.0f, 2.0f, -3.0f}, vel[3] = {10.0f, 0.0f, 0.0f}, rab[3] = {5.0f, 0.0f, -3.0f};
      for (int i = 0; i < kNumInputs; i++) in[i] = 0.01f * i + 0.001f * k;
      TickRecord t9{};
      t9.type = kTick; t9.timestamp_ms = 1000 + 50u * k; t9.tick_counter = static_cast<uint16_t>(k);
      t9.inav_timestamp_us = 5000000u + 50000u * k;
      t9.status_flags = kStatusArmed | kStatusMspRcOverride | kStatusRxLinkOk;
      encodeTick(in, o, pos, vel, rab, 0.5f, h.scales, t9);
      TickRecordV7 t7{};
      std::memcpy(&t7, &t9, sizeof(TickRecordV7));
      put(&t7, sizeof(t7));
    }
    SpanSummary ss{};
    ss.type = kSpanSummary; ss.timestamp_ms = 1300; ss.span_id = 1; ss.ticks = 5; ss.ticks_logged = 5;
    put(&ss, sizeof(ss));

    StreamWalker w(out.data(), out.size());
    RecordView rv; int n = 0;
    while (w.next(rv)) n++;
    EXPECT_FALSE(w.failed());
    EXPECT_EQ(n, 1 + 1 + 5 + 1);

    FILE* f = std::fopen((dir + "/flightlog_v7.bin").c_str(), "wb");
    ASSERT_NE(f, nullptr);
    ASSERT_EQ(std::fwrite(out.data(), 1, out.size(), f), out.size());
    std::fclose(f);
  }

  // --- v6 fixture (backward-compat verification) ---
  {
    FileHeader h;
    initFileHeader(h, fw, wt, "fixture:044/flightlog_v6", 50, kTestCone);
    h.format_version = 6;
    std::vector<uint8_t> out;
    auto put = [&out](const void* p, size_t n) {
      const uint8_t* b = static_cast<const uint8_t*>(p);
      out.insert(out.end(), b, b + n);
    };
    put(&h, sizeof(h));
    EngageHeaderV7 e{};
    e.type = kEngageHeader; e.engage_timestamp_ms = 1000; e.span_id = 1; e.path_index = 2;
    put(&e, sizeof(e));
    for (int k = 0; k < 5; k++) {
      float in[kNumInputs], o[kNumOutputs] = {0.1f, -0.2f, 0.3f};
      float pos[3] = {1.0f, 2.0f, -3.0f}, vel[3] = {10.0f, 0.0f, 0.0f}, rab[3] = {5.0f, 0.0f, -3.0f};
      for (int i = 0; i < kNumInputs; i++) in[i] = 0.01f * i + 0.001f * k;
      TickRecord t9{};
      t9.type = kTick; t9.timestamp_ms = 1000 + 50u * k; t9.tick_counter = static_cast<uint16_t>(k);
      encodeTick(in, o, pos, vel, rab, 0.5f, h.scales, t9);
      TickRecordV6 t6{};
      std::memcpy(&t6, &t9, sizeof(TickRecordV6));
      put(&t6, sizeof(t6));
    }
    SpanSummary ss{};
    ss.type = kSpanSummary; ss.timestamp_ms = 1300; ss.span_id = 1; ss.ticks = 5; ss.ticks_logged = 5;
    put(&ss, sizeof(ss));

    StreamWalker w(out.data(), out.size());
    RecordView rv; int n = 0;
    while (w.next(rv)) n++;
    EXPECT_FALSE(w.failed());
    EXPECT_EQ(n, 1 + 1 + 5 + 1);

    FILE* f = std::fopen((dir + "/flightlog_v6.bin").c_str(), "wb");
    ASSERT_NE(f, nullptr);
    ASSERT_EQ(std::fwrite(out.data(), 1, out.size(), f), out.size());
    std::fclose(f);
  }
#endif
}

}  // namespace
