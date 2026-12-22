#pragma once

// 039 US3 / T012 — versioned binary flight log, v1 (int16-quantized packed).
//
// THE single shared format definition (FR-009): compiled by BOTH the xiao
// firmware (writer, flight_log.cpp) and the desktop test target
// (tests/flightlog_roundtrip_tests.cc). The python decoder
// (src/analytics/flightlog_decode.py) and the web decoder
// (xiao/web/flight_logger.html) implement this same contract
// (specs/039-xiao-20hz-flight/contracts/flight-log-format.md) — no third
// format definition beyond contract + this header.
//
// Self-contained: stdint/string.h only — no Arduino, no Eigen, no autoc
// headers (must compile on arm-none-eabi and desktop gcc identically).
//
// Stream layout (per flight file, byte stream on QSPI flash):
//   FileHeader (once) → { EngageHeader → TickRecord×N → SpanSummary }* with
//   EventRecords interleaved. Records are packed structs, each starting with
//   a nonzero type byte. 0x00 bytes BETWEEN records are buffer word-alignment
//   padding (flash staging pads to 4-byte words) — decoders skip them.
//   Records decode independently (stateless, contract req. 5): a corrupted
//   page costs those ticks only; tick_counter gaps are REPORTED, never
//   silently interpolated.
//
// Constitution V: format_version in the FileHeader; every decoder loud-fails
// on unknown version or scale-CRC mismatch. Changing ANY scale value ⇒
// format_version bump (the scale table travels in the header, CRC-guarded,
// so the decoder never depends on compiled-in scales — Constitution VII).

#include <stdint.h>
#include <string.h>

// 041 P5-3 — the log's input block IS the NN's input block. Including the
// layout (rather than restating its width) is what makes the static_asserts
// below possible; before this, kNumInputs was a hand-maintained 37 against a
// 45-slot NNInputs and NOTHING caught it. See the SLOT ORDER note below.
#include "autoc/nn/nn_inputs.h"

namespace flightlog {

// ---------------------------------------------------------------------------
// Identity + framing
// ---------------------------------------------------------------------------

// "AFL1" little-endian in the file ('A'=0x41 first byte on the wire).
constexpr uint32_t kMagic = 0x314C4641u;
// v2 (2026-07-11, pre-first-flight): TickRecord gains craft telemetry —
// pos (virtual NED), vel, rabbit (ground-truth target) — so the flight log is
// self-contained for the renderer (-x) and trajectory analysis without an
// INAV-blackbox join. v1 existed only for the 039 bench (T010 record).
// v3 (2026-07-12, arm→disarm self-containment for the INAV correlation run):
// FileHeader gains program[96] (nn2cpp program-source string — the human-
// readable identity behind weight_id); EventCodes 8-11 add disengage reason,
// failsafe + servo-switch transitions, and INAV-clock anchor pairs
// (EventRecord.timestamp_ms = xiao clock, value = INAV ms — fit offset/drift
// against blackbox time).
// v4 (041 P5-3): the NN input block grew 37 -> 45 slots (ACCEL_X/Y/Z,
// SPECIFIC_ENERGY, BOUNDARY_CLOSURE_RATE, SCORE_GRAD_X/Y/Z) and the scale
// table's telemetry bases moved with it. TickRecord and FileHeader both change
// width, so a v3 file MUST NOT be parsed by a v4 reader — the version check in
// validateFileHeader is what enforces that.
// v5 (043): cone constants + per-tick step_score.
// v6 (044 FR-016): the INPUT LAYOUT travels with the log — FileHeader gains, right
// after format_version, the input/output counts, the layout version, the layout
// signature and the ordered slot-name table. Every variable-width part of the
// stream (the header's scale table, every TickRecord) is sized by num_inputs /
// num_outputs, so a decoder reads the fixed prefix, then the names, then sizes
// everything else FROM THE FILE — no compiled-in or hand-copied slot list.
// v7 (045 M1 cleanup): TickRecord appends per-tick inav_timestamp_us (u32, exact
// INAV microsecond clock for command transport-delay join) and semantic
// status_flags (u32, F-01 AUTOC_STATUS_* bitmask replacing truncated box bits).
// v8 (046 Phase 5B): EngageHeader appends the Xiao-latched horizontal wind
// snapshot (float wind_snapshot_ned[2] m/s + uint8_t wind_snapshot_flags = +9 B
// per span, 0 per-tick overhead) so post-flight analysis can replay both the
// exact online snapshot estimator and any offline re-derived estimator against
// the recorded raw 3D vel[3] + inav_timestamp_us.
// v9 (047): self-contained M1 & M2 virtual-target format.
//   - Mode-parameterized kNumInputs / kLayoutSignature / kInputMeta / defaultScaleTable
//     via AUTOC_MODE_TRACKER (70 inputs) vs default AUTOC_MODE_PATHGEN (49 inputs).
//   - EngageHeader appends int32_t source_scenario_index (-1 in M1; 0..293 in M2)
//     + uint8_t source_library_id[8] (zeros in M1; SHA-256[0..7] of .srctraj.zst in M2)
//     (38 -> 50 B; frozen EngageHeaderV7=29 B and EngageHeaderV8=38 B kept for decoding).
//   - TickRecord appends int16_t target_quat[4] (Hamilton w,x,y,z scaled by kScaleUnit;
//     identity in M1, exact virtual target attitude in M2; rabbit[3] is shared virtual
//     target NED pos in both modes). Frozen TickRecordV6 & TickRecordV7 kept for decoding.
//   - status_flags bit 25 (kStatusVirtualHullContact) flags <1.0 m virtual hull contact.
constexpr uint8_t kFormatVersion = 9;
constexpr uint8_t kMinSupportedVersion = 6;

// EngageHeader::wind_snapshot_flags bits (v8)
constexpr uint8_t kWindSnapLatched       = (1u << 0);  // LOITER snapshot active on this span (else 0,0)
constexpr uint8_t kWindSnapFreshThisSpan = (1u << 1);  // freshly latched on THIS span's LOITER->AUTOC edge
constexpr uint8_t kWindSnapInavValid     = (1u << 2);  // INAV reported AUTOC_STATUS_WIND_VALID at engage

// Semantic status_flags bits carried in TickRecord::status_flags (v7) and
// MSP2_AUTOC_STATE::status_flags (0x210E v2). Must match INAV fc_msp.c and MSP.h.
constexpr uint32_t kStatusArmed              = (1u << 0);
constexpr uint32_t kStatusFailsafeActive     = (1u << 1);
constexpr uint32_t kStatusAngleMode          = (1u << 2);
constexpr uint32_t kStatusMspRcOverride      = (1u << 3);
constexpr uint32_t kStatusRxLinkOk           = (1u << 4);
constexpr uint32_t kStatusNavPosXyValid      = (1u << 5);
constexpr uint32_t kStatusNavPosZValid       = (1u << 6);
constexpr uint32_t kStatusGpsXyValid         = (1u << 7);
constexpr uint32_t kStatusGpsZValid          = (1u << 8);
constexpr uint32_t kStatusManualMode         = (1u << 9);
constexpr uint32_t kStatusNavRth             = (1u << 10);
constexpr uint32_t kStatusNavPoshold         = (1u << 11);
constexpr uint32_t kStatusNavAlthold         = (1u << 12);
constexpr uint32_t kStatusFailsafePhaseShift = 16u;
constexpr uint32_t kStatusFailsafePhaseMask  = (0x0Fu << kStatusFailsafePhaseShift);
constexpr uint32_t kStatusIwdgReset          = (1u << 24);  // reserved (0 while INAV IWDG / L9 is deferred)
constexpr uint32_t kStatusVirtualHullContact = (1u << 25);  // 047 FR-024: M2 virtual target range < crash hull radius (non-terminating)

enum RecordType : uint8_t {
  kPad = 0x00,          // buffer word-alignment filler — skipped, never emitted
  kFileHeader = 0x01,
  kEngageHeader = 0x02,
  kTick = 0x03,
  kEvent = 0x04,
  kSpanSummary = 0x05,
  kFlightState = 0x06,  // armed-but-not-engaged breadcrumb (continuous 'a' trace)
};

// EventRecord codes (console-class events mirrored into the log, FR-014).
enum EventCode : uint8_t {
  kEventArm = 1,           // value: flight number
  kEventDisarm = 2,        // value: 0
  kEventEngage = 3,        // value: span_id (EngageHeader follows separately)
  kEventDisengage = 4,     // value: span_id
  kEventFetchTimeout = 5,  // value: consecutive-failure count
  kEventLogDrop = 6,       // value: records dropped under buffer pressure (FR-008)
  kEventFlashFull = 7,     // value: bytes written when full hit
  // v3 arm→disarm self-containment:
  kEventDisengageReason = 8,  // value: DisengageReason — written right after kEventDisengage
  kEventFailsafe = 9,         // value: 1 = entered failsafe, 0 = cleared (while armed;
                              //   initial state emitted right after kEventArm)
  kEventServoSwitch = 10,     // value: 1 = servo/autoc switch active, 0 = released
                              //   (initial state emitted right after kEventArm)
  kEventInavClock = 11,       // value: INAV clock ms (autoc_state.timestamp_us/1000) sampled
                              //   at this record's timestamp_ms (xiao clock) — correlation
                              //   anchor pair; emitted at arm/engage/disengage/disarm
  // 045 L2: in-flight reboot detected while FC already armed; engage blocked
  // until a full disarm -> arm cycle is observed. value = nRF52840 RESETREAS.
  kEventRebootBlocked = 12,
};

// kEventDisengageReason values (mirrors stopAutoc console strings).
enum DisengageReason : uint8_t {
  kReasonUnknown = 0,
  kReasonServoSwitch = 1,      // pilot released the autoc switch
  kReasonFailsafe = 2,
  kReasonDisarmed = 3,
  kReasonTimeout = 4,          // test-run duration elapsed
  kReasonPathComplete = 5,
  kReasonMspStateFailure = 6,  // MSP2_AUTOC_STATE fetch failed while engaged
  kReasonMissingLocalState = 7,
  kReasonAutocCancelled = 8,
  kReasonNnOutputInvalid = 9,  // 045 L3: NaN/Inf or out-of-range NN input/output
  kReasonMspStale = 10,        // 045 L3: INAV timestamp_us stalled / stale state
};

// ---------------------------------------------------------------------------
// Quantization scale table (contract §4)
// ---------------------------------------------------------------------------
// One float scale per quantized field: encoded = round(value * scale),
// saturated to ±32767 (symmetric — INT16_MIN is never produced, so
// decode(-encode(x)) == -decode(encode(x))). decoded = raw / scale.
//
// Slot order = PathgenInput enum order (autoc/nn/nn_inputs.h), then the 3 NN
// outputs, then the v2 telemetry triples.
//
// ⚠️ SLOT ORDER IS NOT A CONSTANT — it is whatever PathgenInput says today.
// This width is DERIVED, and defaultScaleTable() below indexes by enum NAME
// rather than by literal position, so inserting a slot mid-enum relocates the
// scales automatically instead of silently mis-scaling every field after it.
// That is not hypothetical: the 041 layout put ACCEL_X/Y/Z at 33-35, exactly
// where the old hand-written table had dist_to_boundary and inward_body.

#ifdef AUTOC_MODE_TRACKER
constexpr int kNumInputs = static_cast<int>(TrackerInput::COUNT);
constexpr int kNumOutputs = 3;
constexpr uint64_t kLayoutSignature = kTrackerInputLayoutSignature;
inline const SensorInputMeta* kInputMeta() { return kTrackerInputMeta; }
#else
constexpr int kNumInputs = NN_INPUT_COUNT;
constexpr int kNumOutputs = 3;
constexpr uint64_t kLayoutSignature = kNNInputLayoutSignature;
inline const SensorInputMeta* kInputMeta() { return kPathgenInputMeta; }

static_assert(kNumInputs == static_cast<int>(PathgenInput::COUNT),
              "flight-log input block must be the WHOLE M1 pathgen NN input vector; a "
              "short block silently truncates the tail channels from every "
              "flight log (041: 8 channels, incl. all of SCORE_GRAD_*)");
#endif
// v2 telemetry triples appended after the NN block (slot order below):
// pos (virtual/engage-relative NED m), vel (NED m/s), rabbit (ground-truth
// target position, virtual NED m — the path-follow "rabbit" the dir/dist
// inputs were computed against).
constexpr int kNumScaledFields = kNumInputs + kNumOutputs + 10;
// DERIVED — these were literals (40/43/46) sized for a 37-slot input block,
// which put them 8 fields inside the input region once the NN grew.
constexpr int kScalePosBase = kNumInputs + kNumOutputs;  // pos_n/e/d
constexpr int kScaleVelBase = kScalePosBase + 3;         // vel_n/e/d
constexpr int kScaleRabbitBase = kScaleVelBase + 3;      // rabbit_n/e/d
constexpr int kScaleStepScoreBase = kScaleRabbitBase + 3;  // v5: step_score

static_assert(kScaleStepScoreBase + 1 == kNumScaledFields,
              "telemetry bases must tile the scale table exactly");

constexpr float kScaleUnit = 32767.0f;  // [-1,1]-bounded: unit vecs, quat, tanh, outputs
constexpr float kScaleDistM = 32.0f;    // raw metres, ±1023.97 m, 1/32 m resolution
constexpr float kScaleSpeed = 256.0f;   // m/s (closing rate, airspeed, vel), ±128 m/s
constexpr float kScaleGyro = 900.0f;    // rad/s, ±36.4 rad/s (~2085 dps), ~0.0011 rad/s res
constexpr float kScalePosM = 16.0f;     // position m, ±2047.9 m, 6.25 cm resolution
                                        // (engage-relative; 60 s span cap bounds excursion)
// 041: NN-unit channels that are NOT bounded to [-1,1]. kScaleUnit would clip
// them — ACCEL_* reaches 1.4 NN units at the 11.2 g flight record, and the MSP
// wire itself carries ±32 g (= 4.0 NN units at kAccelScale_g). ±4 with 1/8192
// resolution covers the wire's full range without saturating the log.
constexpr float kScaleNN4 = 8192.0f;    // ±4.0 NN units, 1/8192 resolution
constexpr float kScaleNN8 = 4096.0f;    // ±8.0 NN units, for slots whose tail
                                        // can run long (a 2000 dps snap is 5.8
                                        // NN units of gyro; a head-on closure
                                        // is ~3.8) — clipping those would edit
                                        // the record of the exact excursion
                                        // the log exists to capture.

// v2 writer scale table. The FileHeader CARRIES this table; decoders use the
// header copy (CRC-verified), not a compiled-in copy.
// ⚠️ INDEXED BY ENUM NAME, NEVER BY LITERAL POSITION. The previous version of
// this function assigned by hardcoded index ranges and went silently wrong the
// moment the NN layout changed underneath it. A slot inserted mid-enum now
// relocates its scale automatically.
inline void defaultScaleTable(float out[kNumScaledFields]) {
#ifdef AUTOC_MODE_TRACKER
  // --- M2 tracker beacon & derived representation (46 slots) ---
  for (int i = static_cast<int>(TrackerInput::BEACON_L_X_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_L_Y_NOW); i++)
    out[i] = kScaleNN4;                               // bearings ±4 rad (0.007° res)
  for (int i = static_cast<int>(TrackerInput::BEACON_L_CEP_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_L_CEP_NOW); i++)
    out[i] = kScaleNN4;                               // CEP [0, 1.5]
  for (int i = static_cast<int>(TrackerInput::BEACON_R_X_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_R_Y_NOW); i++)
    out[i] = kScaleNN4;                               // bearings ±4 rad
  for (int i = static_cast<int>(TrackerInput::BEACON_R_CEP_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_R_CEP_NOW); i++)
    out[i] = kScaleNN4;                               // CEP [0, 1.5]
  for (int i = static_cast<int>(TrackerInput::BEACON_PAIR_SPAN_TM5);
       i <= static_cast<int>(TrackerInput::BEACON_PAIR_SPAN_NOW); i++)
    out[i] = kScaleNN4;                               // normalized log-span
  out[static_cast<int>(TrackerInput::SPAN_RATE)] = kScaleNN8;
  out[static_cast<int>(TrackerInput::TARGET_TILT_SIN)] = kScaleUnit;
  out[static_cast<int>(TrackerInput::TARGET_TILT_COS)] = kScaleUnit;
  out[static_cast<int>(TrackerInput::TIME_SINCE_SEEN)] = kScaleUnit;

  // --- shared craft common tail (24 slots) ---
  for (int i = static_cast<int>(TrackerInput::QUAT_W);
       i <= static_cast<int>(TrackerInput::QUAT_Z); i++)
    out[i] = kScaleUnit;
  out[static_cast<int>(TrackerInput::AIRSPEED)] = kScaleNN8;
  for (int i = static_cast<int>(TrackerInput::GYRO_P_TM2);
       i <= static_cast<int>(TrackerInput::GYRO_R); i++)
    out[i] = kScaleNN8;
  for (int i = static_cast<int>(TrackerInput::ACCEL_X);
       i <= static_cast<int>(TrackerInput::ACCEL_Z); i++)
    out[i] = kScaleNN4;
  out[static_cast<int>(TrackerInput::BOUNDARY_CLOSURE_RATE)] = kScaleNN4;
  out[static_cast<int>(TrackerInput::DIST_TO_BOUNDARY)] = kScaleUnit;
  for (int i = static_cast<int>(TrackerInput::INWARD_BODY_X);
       i <= static_cast<int>(TrackerInput::INWARD_BODY_Z); i++)
    out[i] = kScaleUnit;
#else
  const int kIn = static_cast<int>(PathgenInput::TARGET_X_TM5);  // = 0, the block base

  // --- M1 target representation (25 slots) ---
  for (int i = kIn; i < static_cast<int>(PathgenInput::DIST_TM5); i++)
    out[i] = kScaleUnit;                              // target_x/y/z[6] unit vecs
  for (int i = static_cast<int>(PathgenInput::DIST_TM5);
       i < static_cast<int>(PathgenInput::CLOSING_RATE); i++)
    out[i] = kScaleNN8;                               // dist[6], m / 26
  out[static_cast<int>(PathgenInput::CLOSING_RATE)] = kScaleNN8;

  // --- shared craft common tail (24 slots) ---
  for (int i = static_cast<int>(PathgenInput::QUAT_W);
       i <= static_cast<int>(PathgenInput::QUAT_Z); i++)
    out[i] = kScaleUnit;                              // quat w,x,y,z
  out[static_cast<int>(PathgenInput::AIRSPEED)] = kScaleNN8;   // m/s / kCruiseSpeed_mps
  for (int i = static_cast<int>(PathgenInput::GYRO_P_TM2);
       i <= static_cast<int>(PathgenInput::GYRO_R); i++)
    out[i] = kScaleNN8;                               // rad/s / 6, now and history
  for (int i = static_cast<int>(PathgenInput::ACCEL_X);
       i <= static_cast<int>(PathgenInput::ACCEL_Z); i++)
    out[i] = kScaleNN4;
  out[static_cast<int>(PathgenInput::BOUNDARY_CLOSURE_RATE)] = kScaleNN4;
  out[static_cast<int>(PathgenInput::DIST_TO_BOUNDARY)] = kScaleUnit;
  for (int i = static_cast<int>(PathgenInput::INWARD_BODY_X);
       i <= static_cast<int>(PathgenInput::INWARD_BODY_Z); i++)
    out[i] = kScaleUnit;                              // unit vector
#endif

  // --- NN outputs, then v2 telemetry triples ---
  for (int i = 0; i < kNumOutputs; i++) out[kNumInputs + i] = kScaleUnit;  // tanh
  for (int i = 0; i < 3; i++) {
    out[kScalePosBase + i] = kScalePosM;              // pos (virtual NED m)
    out[kScaleVelBase + i] = kScaleSpeed;             // vel (NED m/s)
    out[kScaleRabbitBase + i] = kScalePosM;           // rabbit / virtual target pos (virtual NED m)
  }
  out[kScaleStepScoreBase] = kScaleUnit;
}

// Hardening: every slot must be assigned. A zero scale encodes every sample to
// 0 and decodes to 0 — a channel that reads as "sensor silent" rather than as
// a missing table entry, which is the failure this whole file exists to avoid.
inline bool scaleTableComplete(const float scales[kNumScaledFields]) {
  for (int i = 0; i < kNumScaledFields; i++)
    if (!(scales[i] > 0.0f)) return false;
  return true;
}

// CRC-32 (IEEE 802.3, poly 0xEDB88320, init/final-xor 0xFFFFFFFF). Bitwise —
// runs once per flight over 160 B; no table needed on the embedded side.
inline uint32_t crc32(const void* data, size_t len) {
  const uint8_t* p = static_cast<const uint8_t*>(data);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

// ---------------------------------------------------------------------------
// Records — wire format, little-endian, packed.
// raw-ok: hardware byte layout (Constitution VI) — the desktop reader
// converts to gp_scalar domain at the decode boundary.
// ---------------------------------------------------------------------------

#pragma pack(push, 1)

struct FileHeader {
  uint8_t type;                        // kFileHeader
  uint32_t magic;                      // kMagic
  uint8_t format_version;              // kFormatVersion; reader loud-fails on mismatch
  // v6 (044 FR-016) — the layout, before anything whose width depends on it.
  uint16_t num_inputs;                 // input-block width (kNumInputs)
  uint16_t num_outputs;                // output-block width (kNumOutputs)
  uint16_t layout_version;             // kNNHistoryLayoutVersion
  uint64_t layout_signature;           // kNNInputLayoutSignature (recomputable from the names)
  char input_names[kNumInputs][kNNSlotNameLen];  // slot (enum) names in slot order, NUL-padded
  uint8_t firmware_id[8];              // SHA-256[0..7] of generated NN source (nn2cpp)
  uint8_t weight_id[8];                // SHA-256[0..7] of the weight file (nn2cpp)
  char program[96];                    // v3: nn2cpp program-source string (NUL-padded,
                                       //   truncated if longer) — human-readable identity
                                       //   behind weight_id, e.g. "default:autoc-m1/.../genNNNN.dmp.zst"
  uint16_t tick_ms;                    // control tick (50 at 20 Hz) — rate self-describing
  // v5 (043): the fitness cone, so a flight log replays its own score without
  // reading the live autoc.ini. Same reason the dmp carries RecordedRunConfig
  // (038 P0-B): an ini that drifted after the flight would silently rescore it.
  // ⚠️ These are the constants BAKED INTO THE FIRMWARE by nn2cpp
  // (generatedNNProgramConeConstants), i.e. the ones the flown genome trained
  // against — not whatever autoc.ini says today.
  float cone_dist_scale_behind;        // m
  float cone_dist_scale_ahead;         // m
  float cone_angle_deg;                // half-decay angle from the tail-chase line
  float cone_streak_threshold;         // min stepPoints to hold a streak
  float cone_streak_ramp_sec;          // seconds to the max multiplier
  float cone_streak_multiplier_max;
  float scales[kNumScaledFields];      // the quantization table used by THIS file
  uint32_t scale_table_crc;            // crc32 over `scales` bytes
};

// Frozen v5–v7 EngageHeader layout (29 B) — retained for multi-version readers.
struct EngageHeaderV7 {
  uint8_t type;                  // kEngageHeader
  uint32_t engage_timestamp_ms;  // boot-relative millis at span activation
  uint16_t span_id;              // flight-unique, monotonically increasing from 1
  float origin_ned[3];           // raw INAV-frame NED engage point (arena anchor + virtual origin)
  float floor_z_ned;             // RESOLVED: z_engage + K  (raw NED, down-positive)
  float ceiling_z_ned;           // RESOLVED: z_engage − K
  int16_t path_index;            // selected path at engage
};

// Frozen v8 EngageHeader layout (38 B) — retained for multi-version readers.
struct EngageHeaderV8 {
  uint8_t type;                  // kEngageHeader
  uint32_t engage_timestamp_ms;  // boot-relative millis at span activation
  uint16_t span_id;              // flight-unique, monotonically increasing from 1
  float origin_ned[3];           // raw INAV-frame NED engage point (arena anchor + virtual origin)
  float floor_z_ned;             // RESOLVED: z_engage + K  (raw NED, down-positive)
  float ceiling_z_ned;           // RESOLVED: z_engage − K
  int16_t path_index;            // selected path at engage
  float wind_snapshot_ned[2];    // [0]=North m/s, [1]=East m/s
  uint8_t wind_snapshot_flags;   // kWindSnap* bitmask
};

struct EngageHeader {
  uint8_t type;                  // kEngageHeader
  uint32_t engage_timestamp_ms;  // boot-relative millis at span activation
  uint16_t span_id;              // flight-unique, monotonically increasing from 1
  float origin_ned[3];           // raw INAV-frame NED engage point (arena anchor + virtual origin)
  float floor_z_ned;             // RESOLVED: z_engage + K  (raw NED, down-positive)
  float ceiling_z_ned;           // RESOLVED: z_engage − K
  int16_t path_index;            // selected path at engage
  // v8 (046 Phase 5B, +9 B per span): active Xiao horizontal wind snapshot for
  // this span (NED m/s, z=0; 0,0 if never engaged from LOITER) + latch flags.
  float wind_snapshot_ned[2];    // [0]=North m/s, [1]=East m/s
  uint8_t wind_snapshot_flags;   // kWindSnap* bitmask
  // v9 (047 FR-021, +12 B per span): virtual target scenario & source library
  // provenance. In M1: source_scenario_index = -1, source_library_id = {0}.
  // In M2: exact M1 scenario/arena ID (0..293) and SHA-256[0..7] of .srctraj.zst.
  int32_t source_scenario_index;
  uint8_t source_library_id[8];
};

// Frozen v6 TickRecord layout (148 B at N=53) — retained so dual-version
// readers (e.g. tools/renderer.cc) can decode both v6 and v7 logs cleanly.
struct TickRecordV6 {
  uint8_t type;                    // kTick
  uint32_t timestamp_ms;           // boot-relative millis at tick start
  uint16_t tick_counter;           // per-span, from 0; gaps ⇒ dropped ticks (reported)
  int16_t inputs[kNumInputs];      // post-gather values ACTUALLY fed to the NN (honest)
  int16_t outputs[kNumOutputs];    // NN outputs (pitch, roll, throttle), pre-RC-conversion
  int16_t pos[3];                  // craft position, virtual NED m (scale kScalePosM)
  int16_t vel[3];                  // craft velocity, NED m/s (scale kScaleSpeed)
  int16_t rabbit[3];               // ground-truth target position, virtual NED m
  uint8_t recurrent_reset;         // 1 exactly on the first tick after span activation
  int8_t path_index;               // selected path (0-5) this span
  uint16_t rc_sent[3];             // raw MSP channel values sent (roll, pitch, throttle)
  uint8_t state_valid;             // MSP2_AUTOC_STATE fetch success this tick
  int16_t step_score;              // v5: firmware-computed step score
};

// Frozen v7/v8 TickRecord layout (148 B at N=49) — retained for multi-version readers.
struct TickRecordV7 {
  uint8_t type;                    // kTick
  uint32_t timestamp_ms;           // boot-relative millis at tick start
  uint16_t tick_counter;           // per-span, from 0; gaps ⇒ dropped ticks (reported)
  int16_t inputs[kNumInputs];      // post-gather values ACTUALLY fed to the NN (honest)
  int16_t outputs[kNumOutputs];    // NN outputs (pitch, roll, throttle), pre-RC-conversion
  int16_t pos[3];                  // craft position, virtual NED m (scale kScalePosM)
  int16_t vel[3];                  // craft velocity, NED m/s (scale kScaleSpeed)
  int16_t rabbit[3];               // virtual target position, virtual NED m (both M1 & M2)
  uint8_t recurrent_reset;         // 1 exactly on the first tick after span activation
  int8_t path_index;               // selected path (0-5) this span
  uint16_t rc_sent[3];             // raw MSP channel values sent (roll, pitch, throttle)
  uint8_t state_valid;             // MSP2_AUTOC_STATE fetch success this tick
  int16_t step_score;              // v5: firmware-computed step score (0 in M2)
  uint32_t inav_timestamp_us;      // v7: INAV microsecond sample timestamp
  uint32_t status_flags;           // v7: semantic AUTOC_STATUS_* bitmask
};

struct TickRecord {
  uint8_t type;                    // kTick
  uint32_t timestamp_ms;           // boot-relative millis at tick start
  uint16_t tick_counter;           // per-span, from 0; gaps ⇒ dropped ticks (reported)
  int16_t inputs[kNumInputs];      // post-gather values ACTUALLY fed to the NN (honest)
  int16_t outputs[kNumOutputs];    // NN outputs (pitch, roll, throttle), pre-RC-conversion
  // v2 telemetry (renderer/trajectory self-containment): virtual = engage-
  // relative NED; raw NED = virtual + EngageHeader.origin_ned.
  int16_t pos[3];                  // craft position, virtual NED m (scale kScalePosM)
  int16_t vel[3];                  // craft velocity, NED m/s (scale kScaleSpeed)
  int16_t rabbit[3];               // shared virtual target NED position (m) for BOTH M1 & M2
  uint8_t recurrent_reset;         // 1 exactly on the first tick after span activation
  int8_t path_index;               // selected path (0-5) this span
  uint16_t rc_sent[3];             // raw MSP channel values sent (roll, pitch, throttle)
  uint8_t state_valid;             // MSP2_AUTOC_STATE fetch success this tick
  int16_t step_score;              // v5: firmware-computed step score (0.0 in M1/M2 post-047)
  uint32_t inav_timestamp_us;      // v7: INAV microsecond timestamp
  uint32_t status_flags;           // v7+v9: semantic AUTOC_STATUS_* + bit 25 kStatusVirtualHullContact
  // v9 (047 FR-021, +8 B/tick): virtual target body->world Hamilton quaternion
  // (w, x, y, z) scaled by kScaleUnit (32767). Identity (32767,0,0,0) in M1;
  // exact virtual target orientation in M2 for self-contained 3D replay.
  int16_t target_quat[4];
};

struct EventRecord {
  uint8_t type;           // kEvent
  uint32_t timestamp_ms;
  uint8_t code;           // EventCode
  uint32_t value;         // code-specific payload
};

// Armed-but-not-engaged flight breadcrumb, written every control tick outside
// autoc spans (the old text log's whole-flight "Nav State" role): keeps the
// arm→disarm trace CONTINUOUS for the renderer's all-flight view. RAW INAV
// frame (home/arm origin) — no engage offset applies. Reuses the tick scale
// slots: pos → kScalePosBase, vel → kScaleVelBase, quat → kScaleUnit.
struct FlightStateRecord {
  uint8_t type;           // kFlightState
  uint32_t timestamp_ms;
  int16_t pos_raw[3];     // raw NED m (scale kScalePosM)
  int16_t vel[3];         // NED m/s (scale kScaleSpeed)
  int16_t quat[4];        // q_EB w,x,y,z (scale kScaleUnit)
};

// Span-summary at disengage: today's `loopStats` + MSP pipeline stats — the
// latency memo's flight-side numbers come from these (contract "Loop-health
// stats" clause; the console line they used to print is demoted by FR-014).
struct SpanSummary {
  uint8_t type;            // kSpanSummary
  uint32_t timestamp_ms;   // disengage time
  uint16_t span_id;
  // loopStats (main.h LoopStats)
  uint32_t ticks, overruns, resyncs, max_late_ms, total_late_ms;
  // PipelineStats (msplink.cpp) — µs; avg = sum/samples computed at write
  uint32_t samples;
  uint32_t fetch_min_us, fetch_avg_us, fetch_max_us;
  uint32_t eval_min_us, eval_avg_us, eval_max_us;
  uint32_t send_min_us, send_avg_us, send_max_us;
  uint32_t total_min_us, total_avg_us, total_max_us;
  uint32_t interval_min_us, interval_avg_us, interval_max_us;
  // logging health (FR-008): ticks written vs dropped/coalesced under pressure
  uint32_t ticks_logged, ticks_dropped;
  // T019: DWT cycle count of one unrolled NN eval (0 until measured; one
  // number per firmware image, captured at the first eval after boot)
  uint32_t dwt_eval_cycles;
};

#pragma pack(pop)

// Budget arithmetic (contract "Tests" + FR-008), stated as the CONSTRAINT
// rather than as a magic byte count, so the next slot addition is judged
// against flight duration instead of against a number nobody can re-derive.
//
// 045 v7 recomputation (contracts/flight-log-v7.md §4): at N=53 inputs +
// v7 (inav_timestamp_us + status_flags = +8 B), TickRecord is 156 B.
// Two 3-minute spans (6 min = 6 full 60 s max-timeout spans, or ~21 typical
// 17 s flight spans) at 20 Hz = 7200 ticks = 1.07 MB (53.6% of 2 MB region).
constexpr uint32_t kFlashLogRegionBytes = 2u * 1024u * 1024u;  // FLASH_TOTAL_SIZE
constexpr uint32_t kBudgetTicks = 2u * 3u * 60u * 20u;         // 2 spans x 3 min @ 20 Hz
static_assert(sizeof(TickRecord) * kBudgetTicks <= (kFlashLogRegionBytes * 7u) / 10u,
              "TickRecord too large: two 3-minute spans at 20 Hz must fit in "
              "70% of the flash log region. Either shrink the record or "
              "re-argue the flight-duration budget — do NOT just raise this.");
static_assert(sizeof(TickRecordV6) ==
                  1 + 4 + 2 + 2 * kNumInputs + 2 * kNumOutputs + 18 + 1 + 1 + 6 + 1
                  + 2 /* v5 step_score */,
              "TickRecordV6 must match frozen v6 layout (no compiler padding)");
static_assert(sizeof(TickRecordV7) == sizeof(TickRecordV6)
                  + 4 /* v7 inav_timestamp_us */
                  + 4 /* v7 status_flags */,
              "TickRecordV7 must match frozen v7/v8 layout (no compiler padding)");
static_assert(sizeof(TickRecord) == sizeof(TickRecordV7)
                  + 8 /* v9 target_quat[4] */,
              "TickRecord (v9) must be packed (156 B M1 / 198 B M2, no compiler padding)");
static_assert(sizeof(FileHeader) == 1 + 4 + 1
                  + 2 + 2 + 2 + 8 + kNumInputs * kNNSlotNameLen /* v6 layout */
                  + 8 + 8 + 96 + 2
                  + 6 * 4 /* v5 cone constants */
                  + 4 * kNumScaledFields + 4,
              "FileHeader must be packed");
static_assert(sizeof(EngageHeaderV7) == 1 + 4 + 2 + 12 + 4 + 4 + 2,
              "EngageHeaderV7 must match frozen v5-v7 layout (29 B)");
static_assert(sizeof(EngageHeaderV8) == sizeof(EngageHeaderV7) + 8 + 1,
              "EngageHeaderV8 must match frozen v8 layout (38 B)");
static_assert(sizeof(EngageHeader) == sizeof(EngageHeaderV8) + 4 + 8,
              "EngageHeader (v9) must be packed (50 B)");
static_assert(sizeof(EventRecord) == 1 + 4 + 1 + 4, "EventRecord must be packed");
static_assert(sizeof(FlightStateRecord) == 1 + 4 + 6 + 6 + 8,
              "FlightStateRecord must be packed (25 B — ~500 B/s at 20 Hz outside spans)");

// ---------------------------------------------------------------------------
// Encode / decode helpers
// ---------------------------------------------------------------------------

// Saturating round-to-nearest. Symmetric clamp to ±32767 (never INT16_MIN)
// so saturation decodes to the exact rail value with sign preserved.
inline int16_t encodeScaled(float v, float scale) {
  float x = v * scale;
  if (x >= 32767.0f) return 32767;
  if (x <= -32767.0f) return -32767;
  return static_cast<int16_t>(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

inline float decodeScaled(int16_t raw, float scale) {
  return static_cast<float>(raw) / scale;
}

struct ConeConstantsLog {
  float distScaleBehind, distScaleAhead, coneAngleDeg;
  float streakThreshold, streakRampSec, streakMultiplierMax;
};

inline void initFileHeader(FileHeader& h, const uint8_t firmware_id[8],
                           const uint8_t weight_id[8], const char* program,
                           uint16_t tick_ms, const ConeConstantsLog& cone) {
  memset(&h, 0, sizeof(h));
  h.type = kFileHeader;
  h.magic = kMagic;
  h.format_version = kFormatVersion;
  h.num_inputs = static_cast<uint16_t>(kNumInputs);
  h.num_outputs = static_cast<uint16_t>(kNumOutputs);
  h.layout_version = static_cast<uint16_t>(kNNHistoryLayoutVersion);
  h.layout_signature = kLayoutSignature;
  const SensorInputMeta* meta = kInputMeta();
  for (int i = 0; i < kNumInputs; i++)   // NUL-padded via the memset
    strncpy(h.input_names[i], meta[i].name, kNNSlotNameLen - 1);
  memcpy(h.firmware_id, firmware_id, 8);
  memcpy(h.weight_id, weight_id, 8);
  // NUL-padded via the memset; silently truncated to 95 chars + NUL.
  strncpy(h.program, program, sizeof(h.program) - 1);
  h.tick_ms = tick_ms;
  h.cone_dist_scale_behind    = cone.distScaleBehind;
  h.cone_dist_scale_ahead     = cone.distScaleAhead;
  h.cone_angle_deg            = cone.coneAngleDeg;
  h.cone_streak_threshold     = cone.streakThreshold;
  h.cone_streak_ramp_sec      = cone.streakRampSec;
  h.cone_streak_multiplier_max= cone.streakMultiplierMax;
  defaultScaleTable(h.scales);
  h.scale_table_crc = crc32(h.scales, sizeof(h.scales));
}

// 044 FR-016 — the signature a header's OWN name table + layout version hash to
// (same FNV-1a 64 as nnLayoutSignature in nn_inputs.h), so a decoder holding
// only the file can verify the table it is about to build columns from.
inline uint64_t headerLayoutSignature(const FileHeader& h) {
  uint64_t s = 0xcbf29ce484222325ull;
  const int n = h.num_inputs < kNumInputs ? h.num_inputs : kNumInputs;
  for (int i = 0; i < n; i++) {
    for (size_t k = 0; k < kNNSlotNameLen && h.input_names[i][k] != '\0'; k++) {
      s ^= static_cast<uint8_t>(h.input_names[i][k]);
      s *= 0x100000001b3ull;
    }
    s *= 0x100000001b3ull;   // NUL separator (xor 0, multiply)
  }
  const uint32_t v = h.layout_version;
  for (int b = 0; b < 4; b++) {
    s ^= static_cast<uint8_t>((v >> (8 * b)) & 0xFFu);
    s *= 0x100000001b3ull;
  }
  return s;
}

enum class ValidateResult { kOk, kBadMagic, kBadVersion, kBadScaleCrc, kBadLayout };

inline ValidateResult validateFileHeader(const FileHeader& h, bool allow_legacy = false) {
  if (h.magic != kMagic) return ValidateResult::kBadMagic;
  const bool version_ok = (h.format_version == kFormatVersion) ||
                          (allow_legacy && h.format_version >= kMinSupportedVersion &&
                           h.format_version < kFormatVersion);
  if (!version_ok) return ValidateResult::kBadVersion;
  // v6/v7 — a log from another input layout (count, order, names or version).
  if (h.num_inputs != kNumInputs || h.num_outputs != kNumOutputs ||
      h.layout_version != kNNHistoryLayoutVersion ||
      h.layout_signature != kLayoutSignature ||
      headerLayoutSignature(h) != h.layout_signature)
    return ValidateResult::kBadLayout;
  if (crc32(h.scales, sizeof(h.scales)) != h.scale_table_crc)
    return ValidateResult::kBadScaleCrc;
  // A CRC-clean table can still be WRONG: an unassigned slot is 0, which
  // decodes every sample of that channel to 0.0 — indistinguishable from a
  // dead sensor when reading the log months later.
  if (!scaleTableComplete(h.scales)) return ValidateResult::kBadScaleCrc;
  return ValidateResult::kOk;
}

// Quantize the NN I/O + telemetry block of a TickRecord (caller fills aux).
inline void encodeTick(const float inputs[kNumInputs],
                       const float outputs[kNumOutputs], const float pos[3],
                       const float vel[3], const float rabbit[3],
                       float step_score,
                       const float scales[kNumScaledFields], TickRecord& rec) {
  for (int i = 0; i < kNumInputs; i++)
    rec.inputs[i] = encodeScaled(inputs[i], scales[i]);
  for (int i = 0; i < kNumOutputs; i++)
    rec.outputs[i] = encodeScaled(outputs[i], scales[kNumInputs + i]);
  for (int i = 0; i < 3; i++) {
    rec.pos[i] = encodeScaled(pos[i], scales[kScalePosBase + i]);
    rec.vel[i] = encodeScaled(vel[i], scales[kScaleVelBase + i]);
    rec.rabbit[i] = encodeScaled(rabbit[i], scales[kScaleRabbitBase + i]);
  }
  rec.step_score = encodeScaled(step_score, scales[kScaleStepScoreBase]);
}

inline void encodeTargetQuat(const float target_quat_wxyz[4], TickRecord& rec) {
  for (int i = 0; i < 4; i++) {
    rec.target_quat[i] = encodeScaled(target_quat_wxyz[i], kScaleUnit);
  }
}

inline void decodeTargetQuat(const TickRecord& rec, float target_quat_wxyz[4]) {
  for (int i = 0; i < 4; i++) {
    target_quat_wxyz[i] = decodeScaled(rec.target_quat[i], kScaleUnit);
  }
}

inline void decodeTick(const TickRecordV6& rec, const float scales[kNumScaledFields],
                       float inputs[kNumInputs], float outputs[kNumOutputs],
                       float pos[3], float vel[3], float rabbit[3]) {
  for (int i = 0; i < kNumInputs; i++)
    inputs[i] = decodeScaled(rec.inputs[i], scales[i]);
  for (int i = 0; i < kNumOutputs; i++)
    outputs[i] = decodeScaled(rec.outputs[i], scales[kNumInputs + i]);
  for (int i = 0; i < 3; i++) {
    pos[i] = decodeScaled(rec.pos[i], scales[kScalePosBase + i]);
    vel[i] = decodeScaled(rec.vel[i], scales[kScaleVelBase + i]);
    rabbit[i] = decodeScaled(rec.rabbit[i], scales[kScaleRabbitBase + i]);
  }
}

inline void decodeTick(const TickRecordV7& rec, const float scales[kNumScaledFields],
                       float inputs[kNumInputs], float outputs[kNumOutputs],
                       float pos[3], float vel[3], float rabbit[3]) {
  for (int i = 0; i < kNumInputs; i++)
    inputs[i] = decodeScaled(rec.inputs[i], scales[i]);
  for (int i = 0; i < kNumOutputs; i++)
    outputs[i] = decodeScaled(rec.outputs[i], scales[kNumInputs + i]);
  for (int i = 0; i < 3; i++) {
    pos[i] = decodeScaled(rec.pos[i], scales[kScalePosBase + i]);
    vel[i] = decodeScaled(rec.vel[i], scales[kScaleVelBase + i]);
    rabbit[i] = decodeScaled(rec.rabbit[i], scales[kScaleRabbitBase + i]);
  }
}

inline void decodeTick(const TickRecord& rec, const float scales[kNumScaledFields],
                       float inputs[kNumInputs], float outputs[kNumOutputs],
                       float pos[3], float vel[3], float rabbit[3]) {
  for (int i = 0; i < kNumInputs; i++)
    inputs[i] = decodeScaled(rec.inputs[i], scales[i]);
  for (int i = 0; i < kNumOutputs; i++)
    outputs[i] = decodeScaled(rec.outputs[i], scales[kNumInputs + i]);
  for (int i = 0; i < 3; i++) {
    pos[i] = decodeScaled(rec.pos[i], scales[kScalePosBase + i]);
    vel[i] = decodeScaled(rec.vel[i], scales[kScaleVelBase + i]);
    rabbit[i] = decodeScaled(rec.rabbit[i], scales[kScaleRabbitBase + i]);
  }
}

// ---------------------------------------------------------------------------
// Stream walker (decoder side; also exercised by the round-trip tests).
// Skips 0x00 padding between records; stops with failed()=true on an unknown
// type byte or a record truncated by the end of the stream (loud, contract
// "Decoder MUST fail loud ... impossible field counts").
// ---------------------------------------------------------------------------

struct RecordView {
  uint8_t type = kPad;
  const uint8_t* data = nullptr;  // points at the type byte
  size_t size = 0;
  template <typename T>
  const T* as() const {
    return (size == sizeof(T)) ? reinterpret_cast<const T*>(data) : nullptr;
  }
};

inline size_t recordSizeForType(uint8_t type, uint8_t format_version = kFormatVersion) {
  switch (type) {
    case kFileHeader: return sizeof(FileHeader);
    case kEngageHeader:
      if (format_version <= 7) return sizeof(EngageHeaderV7);
      if (format_version == 8) return sizeof(EngageHeaderV8);
      return sizeof(EngageHeader);
    case kTick:
      if (format_version == 6) return sizeof(TickRecordV6);
      if (format_version <= 8) return sizeof(TickRecordV7);
      return sizeof(TickRecord);
    case kEvent: return sizeof(EventRecord);
    case kSpanSummary: return sizeof(SpanSummary);
    case kFlightState: return sizeof(FlightStateRecord);
    default: return 0;  // unknown — parse error
  }
}

class StreamWalker {
 public:
  StreamWalker(const uint8_t* data, size_t len, uint8_t initial_version = kFormatVersion)
      : data_(data), len_(len), pos_(0), format_version_(initial_version), failed_(false) {}

  // Advances to the next record. Returns false at end-of-stream or on error
  // (check failed() to distinguish).
  bool next(RecordView& out) {
    if (failed_) return false;
    while (pos_ < len_ && data_[pos_] == kPad) pos_++;  // skip padding
    if (pos_ >= len_) return false;                      // clean EOF
    const uint8_t type = data_[pos_];
    const size_t sz = recordSizeForType(type, format_version_);
    if (sz == 0 || pos_ + sz > len_) {
      failed_ = true;  // unknown type or truncated record — loud
      return false;
    }
    out.type = type;
    out.data = data_ + pos_;
    out.size = sz;
    if (type == kFileHeader) {
      const FileHeader* fh = reinterpret_cast<const FileHeader*>(out.data);
      if (fh->format_version >= kMinSupportedVersion && fh->format_version <= kFormatVersion) {
        format_version_ = fh->format_version;
      }
    }
    pos_ += sz;
    return true;
  }

  uint8_t formatVersion() const { return format_version_; }
  bool failed() const { return failed_; }
  size_t position() const { return pos_; }

 private:
  const uint8_t* data_;
  size_t len_;
  size_t pos_;
  uint8_t format_version_;
  bool failed_;
};

}  // namespace flightlog
