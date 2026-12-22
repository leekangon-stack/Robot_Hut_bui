#pragma once
#include "safety_interlock.hpp"
#include <Arduino.h>

namespace robot {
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
  SafetyInterlock interlock_;
  bool initialized_ = false;
  Motion applied_ = Motion::Stop;
};
}  // namespace robot
