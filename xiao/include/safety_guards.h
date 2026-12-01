#pragma once

// 045 M1 cleanup — pure, host-testable Xiao safety ladder logic (L2, L3, L4, L6).
// Self-contained C++17 (cmath/stdint only, no Arduino or mbed headers) so both
// the Xiao firmware and desktop host verification tests compile the exact same logic.

#include <cmath>
#include <cstdint>

namespace safety {

// ---------------------------------------------------------------------------
// L2 — In-flight reboot engage latch (B-2a, tasks.md T083–T084)
// ---------------------------------------------------------------------------
// If the very first valid INAV state seen after Xiao boot reports ARMED, the
// Xiao rebooted mid-flight. Block engagement unconditionally (regardless of RC9)
// until a full disarm -> arm cycle is observed. A normal cold boot while
// disarmed never blocks.
struct EngageLatch {
  bool first_state_seen = false;
  bool blocked_until_disarm = false;
  bool just_tripped = false;

  void reset() {
    first_state_seen = false;
    blocked_until_disarm = false;
    just_tripped = false;
  }

  // Feed each valid INAV armed status sample. Returns true if engagement is
  // currently allowed (not blocked by an in-flight reboot).
  bool observe(bool is_armed) {
    just_tripped = false;
    if (!first_state_seen) {
      first_state_seen = true;
      if (is_armed) {
        blocked_until_disarm = true;
        just_tripped = true;
      }
      return !blocked_until_disarm;
    }
    if (!is_armed && blocked_until_disarm) {
      blocked_until_disarm = false;
    }
    return !blocked_until_disarm;
  }

  bool isBlocked() const { return blocked_until_disarm; }
};

// ---------------------------------------------------------------------------
// L3 — NN input/output validity & stale-MSP timestamp guard (B-4 first half)
// ---------------------------------------------------------------------------
// Note: requires -fno-finite-math-only under -Ofast/-ffast-math (F-17).
constexpr float kMaxValidNnOutput = 1.05f;

inline bool nnInputsValid(const float* inputs, int count) {
  if (!inputs || count <= 0) return false;
  for (int i = 0; i < count; ++i) {
    if (!std::isfinite(inputs[i])) return false;
  }
  return true;
}

inline bool nnOutputsValid(float pitch, float roll, float throttle) {
  if (!std::isfinite(pitch) || !std::isfinite(roll) || !std::isfinite(throttle)) {
    return false;
  }
  if (std::fabs(pitch) > kMaxValidNnOutput ||
      std::fabs(roll) > kMaxValidNnOutput ||
      std::fabs(throttle) > kMaxValidNnOutput) {
    return false;
  }
  return true;
}

// Stale-MSP guard: while engaged, INAV's microsecond clock (timestamp_us) must
// advance between 50 ms ticks. If it remains unchanged for kMaxStaleTicks
// consecutive ticks (250 ms at 20 Hz), INAV's main loop or telemetry is frozen.
struct MspStalenessGuard {
  static constexpr uint8_t kMaxStaleTicks = 5;  // 250 ms @ 20 Hz

  bool has_prev = false;
  uint32_t last_inav_ts_us = 0;
  uint8_t stale_count = 0;

  void reset() {
    has_prev = false;
    last_inav_ts_us = 0;
    stale_count = 0;
  }

  // Returns true if the INAV timestamp has stalled (>= kMaxStaleTicks identical).
  bool update(uint32_t inav_ts_us) {
    if (!has_prev) {
      has_prev = true;
      last_inav_ts_us = inav_ts_us;
      stale_count = 0;
      return false;
    }
    if (inav_ts_us == last_inav_ts_us) {
      if (stale_count < 255) stale_count++;
    } else {
      last_inav_ts_us = inav_ts_us;
      stale_count = 0;
    }
    return stale_count >= kMaxStaleTicks;
  }
};

// ---------------------------------------------------------------------------
// L4 — Neutral, motor-off stop-frame burst on disengage (B-1, tasks.md T089)
// ---------------------------------------------------------------------------
// On every disengage from an active autoc span, transmit neutral zero-rate
// (roll = pitch = yaw = 1500) + motor-off (throttle = 1000) MSP_SET_RAW_RC
// frames for >= 3 ticks (4 ticks = 200 ms @ 20 Hz) so INAV latches zero rate
// and motorstop_on_low before Xiao goes quiet.
struct StopFrameSender {
  static constexpr uint8_t kBurstTicks = 4;  // 200 ms @ 20 Hz (>= 3 ticks)
  static constexpr uint16_t kNeutralPwm = 1500;
  static constexpr uint16_t kMotorOffPwm = 1000;

  uint8_t remaining = 0;

  void trigger() { remaining = kBurstTicks; }
  void cancel() { remaining = 0; }
  bool active() const { return remaining > 0; }

  // Returns true if a neutral/motor-off stop frame should be sent this tick
  // and decrements the remaining burst counter.
  bool consumeTick() {
    if (remaining == 0) return false;
    remaining--;
    return true;
  }
};

// ---------------------------------------------------------------------------
// L6 — Control-loop stall watchdog (B-4 second half, tasks.md T093)
// ---------------------------------------------------------------------------
// While engaged, a completed 20 Hz tick must occur at least once per
// kStallTimeoutMs (1000 ms). Checked from a periodic Ticker ISR; on trip,
// firmware records a .noinit breadcrumb and calls NVIC_SystemReset() so L2's
// EngageLatch prevents re-engagement.
struct ControlLoopStallWatchdog {
  static constexpr uint32_t kStallTimeoutMs = 1000u;

  volatile bool engaged = false;
  volatile uint32_t last_tick_ms = 0;

  void onEngage(uint32_t now_ms) {
    last_tick_ms = now_ms;
    engaged = true;
  }

  void markTick(uint32_t now_ms) { last_tick_ms = now_ms; }

  void onDisengage() { engaged = false; }

  bool isStalled(uint32_t now_ms) const {
    if (!engaged) return false;
    return static_cast<uint32_t>(now_ms - last_tick_ms) >= kStallTimeoutMs;
  }
};

}  // namespace safety
