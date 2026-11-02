#pragma once

namespace robot {
enum class Motion { Stop, Forward, Reverse, TurnLeft, TurnRight };
enum class DrivePhase { SensorOnly, BootWait, Assess, Running, Reversing, TurningLeft, TurningRight, Settling, SideBlocked, Recovering, WaitForPath, FaultHeld };
enum class StopReason { None, NoFloorOrIrSignalLost, RangeInitializing,
                        RangeRecovering, RangeFault, AssessmentRequired,
                        BootWait, PathBlocked, FrontTooClose, Settling, NoEscape, AvoidanceLimit, ReverseLimit, SideBlocked, ControlTimeout, NavigationWait, SensorWait };
struct Decision {
  Motion motion;
  StopReason reason;
};

class SafetyInterlock {
 public:
  void observeIr(bool high) { fault_ = fault_ || high; }
  Decision decide(Motion requested) const {
    if (fault_) return {Motion::Stop, StopReason::NoFloorOrIrSignalLost};
    return {requested, StopReason::None};
  }
 private:
  bool fault_ = false;
};
}  // namespace robot
