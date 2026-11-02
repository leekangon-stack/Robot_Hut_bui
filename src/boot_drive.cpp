#include "boot_drive.hpp"
namespace robot {
namespace {
constexpr uint32_t kBootHoldUs = 5000000UL;
constexpr float kSideStopCm = 15.0f;
constexpr float kFrontStartCm = 35.0f;
constexpr float kFrontStopCm = 30.0f;
constexpr float kFrontTooCloseCm = 10.0f;
}
void BootDrive::begin(uint32_t nowUs) {
  if (!initialized_) { bootUs_ = nowUs; initialized_ = true; }
}
Decision BootDrive::settle(uint32_t nowUs) {
  settledForEscape_ = true;
  settlingUs_ = nowUs;
  stoppedUs_ = nowUs + kSettleUs;
  needPostStopSamples_ = true;
  phase_ = DrivePhase::Settling;
  return {Motion::Stop, StopReason::Settling};
}
Decision BootDrive::waitForPath(uint32_t nowUs) {
  navigationWaitUs_ = nowUs;
  stoppedUs_ = nowUs + kNavigationRetryUs;
  needPostStopSamples_ = true;
  phase_ = DrivePhase::WaitForPath;
  return {Motion::Stop, StopReason::NavigationWait};
}
Decision BootDrive::reverse(uint32_t nowUs) {
  if (reverseSegments_ >= kMaxReverseSegments) {
    return waitForPath(nowUs);
  }
  ++reverseSegments_;  // An interrupted pulse still consumes its budget.
  turnRequired_ = true;  // Backing creates distance, not a new heading.
  settledForEscape_ = false;
  reverseUs_ = nowUs;
  needPostStopSamples_ = false;
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::Reversing;
  return ranges_.decide(Motion::Reverse, nowUs);
}
Decision BootDrive::tick(bool irFault, uint32_t nowUs) {
  if (!initialized_) begin(nowUs);
  if (irFault) heldReason_ = StopReason::NoFloorOrIrSignalLost;
  if (heldReason_ != StopReason::None) {
    phase_ = DrivePhase::FaultHeld;
    return {Motion::Stop, heldReason_};
  }
  if (!bootFinished_) {
    if (nowUs - bootUs_ < kBootHoldUs) return {Motion::Stop, StopReason::BootWait};
    bootFinished_ = true;
    ranges_.requireReady(nowUs);
    phase_ = DrivePhase::Assess;
  }
  ranges_.poll(nowUs);
  if (ranges_.health() != RangeHealth::Ready) {
    if (phase_ == DrivePhase::Reversing) {
      // Never resume a pulse after sensor recovery or reuse pre-stop samples.
      settle(nowUs);
    }
    if (phase_ == DrivePhase::TurningLeft || phase_ == DrivePhase::TurningRight) {
      // Sweeping sonar beams often lose one echo. Stop as required, but do not let
      // such dropouts burn the normal turn budget; they have their own cap.
      if (turnSegments_ > 0) --turnSegments_;
      if (sensorAbortedTurns_ < 255) ++sensorAbortedTurns_;
    }
    phase_ = DrivePhase::Recovering;
    // Never reuse an interrupted motion or pre-recovery sweep.
    needPostStopSamples_ = true;
    stoppedUs_ = nowUs + kSettleUs;
    settlingUs_ = nowUs;
    if (ranges_.health() == RangeHealth::FaultHeld) {
      if (!sensorRetryPending_) {
        sensorRetryPending_ = true;
        sensorRetryUs_ = nowUs;
      }
      if (nowUs - sensorRetryUs_ >= kSensorRetryUs) {
        ranges_.retryRecovery(nowUs);
        sensorRetryPending_ = false;
      }
      return {Motion::Stop, StopReason::SensorWait};
    }
    return ranges_.decide(Motion::Stop, nowUs);
  }
  sensorRetryPending_ = false;
  if (phase_ == DrivePhase::Recovering) {
    // Begin a full stopped interval once all channels are confirmed again.
    return settle(nowUs);
  }
  const float left = ranges_.sample(0).cm;
  const float front = ranges_.sample(1).cm;
  const float right = ranges_.sample(2).cm;
  if (!enableReverse_ && front <= kFrontTooCloseCm) {
    heldReason_ = StopReason::FrontTooClose;
    phase_ = DrivePhase::FaultHeld;
    return {Motion::Stop, heldReason_};
  }
  // Every motion sweeps part of the body past both sides. Stop even if the
  // obstacle is opposite the pivot direction or appears during a reverse.
  if (!sideBlocked_ && (left <= kSideStopCm || right <= kSideStopCm)) {
    sideBlocked_ = true;
    settle(nowUs);
    return {Motion::Stop, StopReason::SideBlocked};
  }
  if (sideBlocked_) {
    if (nowUs - settlingUs_ < kSettleUs) {
      phase_ = DrivePhase::Settling;
      return {Motion::Stop, StopReason::SideBlocked};
    }
    phase_ = DrivePhase::SideBlocked;
    // Keep this latch through sonar recovery and front-distance changes.
    // Do not let assessment start another pivot/reverse while still too close.
    if (left <= kSideReleaseCm || right <= kSideReleaseCm) {
      // Keep the release epoch recent during an arbitrarily long wait. Signed
      // timestamp ordering is only valid within half the micros() range.
      stoppedUs_ = nowUs;
      return {Motion::Stop, StopReason::SideBlocked};
    }
    for (uint8_t i = 0; i < 3; ++i) {
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0)
        return {Motion::Stop, StopReason::AssessmentRequired};
    }
    sideBlocked_ = false;
    phase_ = DrivePhase::Assess;
  }
  if (phase_ == DrivePhase::Reversing) {
    const bool clearanceSeen = front >= kReverseReleaseCm &&
        static_cast<int32_t>(ranges_.sample(1).triggeredUs - reverseUs_) >= 0;
    if (nowUs - reverseUs_ >= kReverseStopUs || clearanceSeen) {
      backedForTurn_ = true;
      turnsSinceBackup_ = 0;
      return settle(nowUs);
    }
    return ranges_.decide(Motion::Reverse, nowUs);
  }
  // Stop before reversing, including when an obstacle approaches during a turn.
  if (enableReverse_ && front <= kReverseTriggerCm &&
      (phase_ == DrivePhase::Running || phase_ == DrivePhase::TurningLeft ||
       phase_ == DrivePhase::TurningRight)) {
    return settle(nowUs);
  }
  if (phase_ == DrivePhase::TurningLeft || phase_ == DrivePhase::TurningRight) {
    const bool turningLeft = phase_ == DrivePhase::TurningLeft;
    // One clear echo during rotation can be a transient opening/reflection.
    // Count distinct front samples only; a blocked sample breaks the streak.
    // Emergency stops above bypass this confirmation entirely.
    const auto frontSampleUs = ranges_.sample(1).triggeredUs;
    if (static_cast<int32_t>(frontSampleUs - turnUs_) >= 0 &&
        frontSampleUs != turnFrontSampleUs_) {
      turnFrontSampleUs_ = frontSampleUs;
      if (front >= kFrontStartCm) {
        if (turnClearSamples_ < kTurnClearSamples) ++turnClearSamples_;
      } else {
        turnClearSamples_ = 0;
      }
    }
    const bool pathSeen = nowUs - turnUs_ >= kTurnMinUs &&
        turnClearSamples_ >= kTurnClearSamples;
    if (pathSeen || nowUs - turnUs_ >= kTurnMaxUs) {
      turnRequired_ = false;  // Only a normally completed pivot satisfies this step.
      if (!pathSeen && turnsSinceBackup_ >= 2) backedForTurn_ = false;
      return settle(nowUs);
    }
    return ranges_.decide(turningLeft ? Motion::TurnLeft : Motion::TurnRight, nowUs);
  }
  if (phase_ == DrivePhase::WaitForPath) {
    if (nowUs - navigationWaitUs_ < kNavigationRetryUs)
      return {Motion::Stop, StopReason::NavigationWait};
    phase_ = DrivePhase::Assess;
  }
  if (phase_ == DrivePhase::Settling) {
    if (nowUs - settlingUs_ < kSettleUs) return {Motion::Stop, StopReason::Settling};
    phase_ = DrivePhase::Assess;
  }
  const bool wasRunning = phase_ == DrivePhase::Running &&
      ranges_.decide(Motion::Stop, nowUs).reason != StopReason::AssessmentRequired;
  if (wasRunning && nowUs - forwardUs_ >= 2000000UL) {
    turnSegments_ = 0;
    sensorAbortedTurns_ = 0;
    reverseSegments_ = 0;
    turnsSinceBackup_ = 0;
    backedForTurn_ = false;
    turnDirection_ = Motion::Stop;
  }
  if (turnRequired_ || left <= kSideStopCm || right <= kSideStopCm ||
      (wasRunning ? front <= kFrontStopCm : front < kFrontStartCm)) {
    if (wasRunning || !needPostStopSamples_) {
      settledForEscape_ = false;
      stoppedUs_ = nowUs;
      needPostStopSamples_ = true;
      phase_ = DrivePhase::Assess;
      return {Motion::Stop, StopReason::PathBlocked};
    }
    for (uint8_t i = 0; i < 3; ++i) {
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0)
        return {Motion::Stop, StopReason::AssessmentRequired};
    }
    // One bounded backup creates room BEFORE the first pivot of an encounter.
    // After backup, commit to the turn instead of repeatedly choosing reverse.
    if (enableReverse_ && (front <= kReverseTriggerCm ||
        (!backedForTurn_ && front <= kFrontStopCm && reverseSegments_ < kMaxReverseSegments))) {
      if (!settledForEscape_) return settle(nowUs);
      return reverse(nowUs);
    }
    if (left >= 30 || right >= 30) {
      if (turnSegments_ >= kMaxTurnSegments || sensorAbortedTurns_ >= kMaxTurnSegments) {
        return waitForPath(nowUs);
      }
      Motion turn = turnDirection_;
      if (!((turn == Motion::TurnLeft && left >= 30) ||
            (turn == Motion::TurnRight && right >= 30))) {
        turn = left >= 30 && (right < 30 || right - left <= 5)
            ? Motion::TurnLeft : Motion::TurnRight;
      }
      turnDirection_ = turn;
      settledForEscape_ = false;
      ++turnSegments_;
      ++turnsSinceBackup_;
      // After two unsuccessful pivots, try the other eligible direction.
      if (turnsSinceBackup_ > 2 && left >= 30 && right >= 30) {
        turn = turn == Motion::TurnLeft ? Motion::TurnRight : Motion::TurnLeft;
        turnDirection_ = turn;
        turnsSinceBackup_ = 1;
      }
      ranges_.acknowledgeAssessment(nowUs);
      turnUs_ = nowUs;
      turnFrontSampleUs_ = ranges_.sample(1).triggeredUs;
      turnClearSamples_ = 0;
      needPostStopSamples_ = false;
      phase_ = turn == Motion::TurnLeft ? DrivePhase::TurningLeft : DrivePhase::TurningRight;
      return ranges_.decide(turn, nowUs);
    }
    if (turnRequired_ && front >= kFrontStartCm) {
      // There is room ahead but no verified pivot direction: do not drive back
      // into the old heading or back up again just to satisfy a pending turn.
      return waitForPath(nowUs);
    }
    if (enableReverse_) {
      // A blocked pocket needs a stopped interval before changing direction.
      if (!settledForEscape_) return settle(nowUs);
      return reverse(nowUs);
    }
    return waitForPath(nowUs);
  }
  if (needPostStopSamples_) {
    for (uint8_t i = 0; i < 3; ++i) {
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0) {
        phase_ = DrivePhase::Assess;
        return {Motion::Stop, StopReason::AssessmentRequired};
      }
    }
    needPostStopSamples_ = false;
  }
  ranges_.acknowledgeAssessment(nowUs);
  settledForEscape_ = false;
  if (!wasRunning) forwardUs_ = nowUs;
  phase_ = DrivePhase::Running;
  return ranges_.decide(Motion::Forward, nowUs);
}
}  // namespace robot
