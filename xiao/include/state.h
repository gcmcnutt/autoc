#include <MSP.h>

/*
 * track and prepare state of device
 *
 * a state is a set of values from Inav -- status, rc, attitude, gps, etc.
 * the state is updated periodically by querying Inav via MSP
 */
class State
{
public:
  void resetState()
  {
    autoc_state_valid = false;
    altitude_valid = false;
    waypoint_valid = false;
    inavSampleTimeMsec = 0;
  }

  void setAsOfMsec(unsigned long asOfMsec)
  {
    this->asOfMsec = asOfMsec;
  }

  // Convenience accessors for consolidated autoc_state fields (045 F-01 semantic flags)
  bool isArmed() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_ARMED) != 0; }
  bool isFailsafe() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_FAILSAFE_ACTIVE) != 0; }
  bool isAngleMode() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_ANGLE_MODE) != 0; }
  bool isMspOverride() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_MSPRCOVERRIDE) != 0; }
  bool isRxLinkOk() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_RX_LINK_OK) != 0; }
  bool isNavPosXyValid() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_NAV_POS_XY_VALID) != 0; }
  bool isNavPosZValid() const { return autoc_state_valid && (autoc_state.status_flags & AUTOC_STATUS_NAV_POS_Z_VALID) != 0; }
  bool isNavPosValid() const { return isNavPosXyValid() && isNavPosZValid(); }
  uint8_t failsafePhase() const {
    return autoc_state_valid
               ? static_cast<uint8_t>((autoc_state.status_flags & AUTOC_STATUS_FAILSAFE_PHASE_MASK) >>
                                      AUTOC_STATUS_FAILSAFE_PHASE_SHIFT)
               : 0u;
  }
  uint32_t statusFlags() const { return autoc_state_valid ? autoc_state.status_flags : 0u; }
  uint16_t rcChannel(int ch) const { return ch == 8 ? autoc_state.rcChannel8 : autoc_state.rcChannel9; }

  unsigned long asOfMsec;
  unsigned long inavSampleTimeMsec; // INAV's timestamp in msec (from timestamp_us / 1000)
  bool autoc_state_valid;
  bool altitude_valid;
  bool waypoint_valid;

  // alignas(4): msp_autoc_state_t is packed (align 1), so without this the
  // member lands at offset 11 and q[]/pos[]/vel[] are misaligned. Callers
  // decay those arrays to plain pointers (neuQuaternionToNed et al.), and
  // -Ofast emits VLDR there, which HardFaults on unaligned addresses. All
  // word-sized fields inside the struct sit at 4-byte offsets, so aligning
  // the base is sufficient — keep it that way if fields change.
  alignas(4) msp_autoc_state_t autoc_state;  // consolidated nav + status + rc
  msp_altitude_t altitude;
  msp_waypoint_t waypoint;

  int autoc_countdown;
  bool autoc_enabled;
  msp_set_raw_rc_t command_buffer;

private:
};

extern State state;
