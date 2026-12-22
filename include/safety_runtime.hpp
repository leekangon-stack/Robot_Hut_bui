#pragma once
#include "safety_interlock.hpp"
#include "straight_hold.hpp"
#include <Arduino.h>

namespace robot {
// 2026-12-22 straight driving (straight_hold.hpp): limits of one wheel cut, whatever the caller
// asks. A cut ends after kTrimMaxCutUs at the latest (also by the 5 ms timer if the loop hangs),
// then both wheels run for at least kTrimMinDriveUs. StraightHold itself asks for at most
// 12.5 ms in 50 ms.
constexpr uint32_t kTrimMaxCutUs = 20000UL;
constexpr uint32_t kTrimMinDriveUs = 20000UL;

// The only path from a requested movement to motor GPIO writes.
class SafetyRuntime {
 public:
  void begin();
  void serviceWatchdog();
  Decision observeIr();
  // Immediate local requests only. Deferred/planned commands must carry issuedUs.
  Decision tick(Motion requested, StopReason inhibit = StopReason::None);
  Decision tick(Motion requested, StopReason inhibit, uint32_t issuedUs,
                bool bounded, uint32_t deadlineUs);
  // Straight driving: cut one wheel for a moment (both its inputs LOW). Only does anything while
  // the applied motion is Forward; the motion itself (and every stop) stays as decided above.
  void trim(WheelCut wanted);
  // Cliff back-off (safety_interlock.hpp): true while the safety layer itself backs off an
  // edge (planner requests are ignored); takeCliff() is true once when a back-off finished.
  bool cliffRecovering();
  bool takeCliff();
  IrFaultWhy irFaultWhy();
  // 2026-12-22 (safety_interlock.hpp A, B): parked = no planner drives (paused / e-stop / DONE);
  // releaseIr() ends a held IR stop when the floor is seen again (false = still held).
  void setParked(bool parked);
  bool irReleasable();
  bool releaseIr();
  uint16_t cliffs();
  uint32_t lastCliffBackOffUs();

 private:
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  uint32_t renewedUs_ = 0;
  bool timedOut_ = false;
  bool bounded_ = false;
  bool deadlineExpired_ = false;
  uint32_t deadlineUs_ = 0;
  Decision guardLocked();
  void apply(Decision decision);
  void setCut(WheelCut cut);
  SafetyInterlock interlock_;
  bool initialized_ = false;
  Motion applied_ = Motion::Stop;
  WheelCut cut_ = WheelCut::None;  // wheel cut now (Forward only)
  uint32_t cutUs_ = 0;             // when the last cut started / ended
};
}  // namespace robot
