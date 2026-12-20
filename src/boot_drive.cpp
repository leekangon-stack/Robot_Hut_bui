#include "boot_drive.hpp"
namespace robot {
namespace {
constexpr uint32_t kBootHoldUs = 5000000UL;
constexpr float kSideStopCm = 15.0f;
constexpr float kFrontStartCm = 35.0f;
constexpr float kFrontStopCm = 30.0f;
constexpr float kFrontTooCloseCm = 10.0f;
// A normal pivot toward a side needs at least this much room on that side.
constexpr float kPivotSideCm = 30.0f;
// A side-lock ESCAPE pivot (short, <= kEscapePivotMaxUs, aborted when the blocked side gets
// kEscapeWorsenCm worse) needs this much on the side it turns to: the CV05 rectangle's front
// corners need ~13 cm beside the body = a 20.5 cm diagonal reading (same measured limit as the
// zigzag's kZzPivotSideCm). v5.2 (2026-11-11): with 30 cm the robot stood in SIDE_BLOCKED for
// the 5 s reverse refill every time the open side read 21..30 cm (dead-end floor log: L 16 /
// R 22.8, L 29.7 / R 16.6, L 21.6 / R 16.6, L 29.4 / R 13.9 -> ~5 s each, ~80 of 110 s idle).
constexpr float kEscapePivotSideCm = 21.0f;
constexpr uint8_t kEscapePivot = 1;
constexpr uint8_t kEscapeReverse = 2;
}
void BootDrive::begin(uint32_t nowUs) {
  if (!initialized_) { bootUs_ = nowUs; initialized_ = true; }
}
void BootDrive::resume(uint32_t nowUs) {
  if (!initialized_) begin(nowUs);
  escaping_ = false;
  reverseFirst_ = false;
  sideBlocked_ = false;
  sensorRetryPending_ = false;
  lastEscape_ = 0;
  turnSegments_ = 0;
  sensorAbortedTurns_ = 0;
  reverseSegments_ = 0;
  turnsSinceBackup_ = 0;
  turnRequired_ = true;
  if (heldReason_ != StopReason::None || !bootFinished_) return;
  ranges_.decide(Motion::Stop, nowUs);
  settle(nowUs);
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
void BootDrive::refillReverseBudget(uint32_t nowUs) {
  // Blind reversing stays rate limited but is never exhausted for good.
  if (reverseSegments_ > 0 && nowUs - reverseRefillUs_ >= kReverseRefillUs) {
    --reverseSegments_;
    reverseRefillUs_ = nowUs;
  }
}
Decision BootDrive::reverse(uint32_t nowUs) {
  if (reverseSegments_ >= kMaxReverseSegments) {
    return waitForPath(nowUs);
  }
  ++reverseSegments_;  // An interrupted pulse still consumes its budget.
  reverseRefillUs_ = nowUs;
  turnRequired_ = true;  // Backing creates distance, not a new heading.
  settledForEscape_ = false;
  reverseUs_ = nowUs;
  needPostStopSamples_ = false;
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::Reversing;
  return ranges_.decide(Motion::Reverse, nowUs);
}
// Called after the stop/settle/fresh-sweep of a side lock while a side is still <= release.
// Picks ONE short bounded segment: pivot away from the blocked side, or back up. The two
// alternate; if neither is safe/available the robot holds only until the next fresh sweep
// (the reverse budget returns with time), it never waits forever.
Decision BootDrive::startEscape(float left, float front, float right, uint32_t nowUs) {
  refillReverseBudget(nowUs);
  const bool leftBlocked = left <= kSideReleaseCm;
  const bool rightBlocked = right <= kSideReleaseCm;
  Motion pivot = Motion::Stop;
  // Never pivot into a too-close front, and only toward a side with room.
  if (front > kReverseTriggerCm) {
    if (rightBlocked && !leftBlocked && left >= kEscapePivotSideCm) pivot = Motion::TurnLeft;
    if (leftBlocked && !rightBlocked && right >= kEscapePivotSideCm) pivot = Motion::TurnRight;
  }
  const bool canReverse = enableReverse_ && reverseSegments_ < kMaxReverseSegments;
  const bool alternate = lastEscape_ == kEscapePivot && canReverse;
  const bool usePivot = pivot != Motion::Stop && !alternate;
  if (!usePivot && !canReverse) {
    stoppedUs_ = nowUs;  // re-evaluate on the next fresh sweep
    return {Motion::Stop, StopReason::SideBlocked};
  }
  reverseFirst_ = false;  // a side-lock escape segment replaces a pending first reverse
  const bool leftWorse = left <= right;
  escapeChannel_ = leftWorse ? 0 : 2;
  escapeStartCm_ = leftWorse ? left : right;
  escapeOtherStartCm_ = leftWorse ? right : left;
  escapeUs_ = nowUs;
  escaping_ = true;
  escapeReverse_ = !usePivot;
  escapeMotion_ = usePivot ? pivot : Motion::Reverse;
  lastEscape_ = usePivot ? kEscapePivot : kEscapeReverse;
  if (!usePivot) {
    ++reverseSegments_;
    reverseRefillUs_ = nowUs;
    turnRequired_ = true;  // same rule as any backup: change heading before going forward
  }
  settledForEscape_ = false;
  needPostStopSamples_ = false;
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::SideBlocked;  // log shows NAV=SIDE_BLOCKED with the moving MOTOR
  return ranges_.decide(escapeMotion_, nowUs);
}
Decision BootDrive::escapeStep(uint32_t nowUs) {
  const auto newer = [this](const RangeSample& s) {
    return static_cast<int32_t>(s.triggeredUs - escapeUs_) >= 0;
  };
  const auto& blocked = ranges_.sample(escapeChannel_);
  const auto& other = ranges_.sample(escapeChannel_ == 0 ? 2 : 0);
  const auto& front = ranges_.sample(1);
  const uint32_t elapsed = nowUs - escapeUs_;
  bool done = elapsed >= (escapeReverse_ ? kReverseStopUs : kEscapePivotMaxUs);
  if (newer(blocked)) {
    // Getting worse: stop at once (no minimum). Clear: only after a minimum movement.
    if (blocked.cm < escapeStartCm_ - kEscapeWorsenCm) done = true;
    if (elapsed >= kEscapeMinUs && blocked.cm > kSideReleaseCm) done = true;
  }
  if (newer(other) && other.cm < escapeOtherStartCm_ - kEscapeWorsenCm) done = true;
  if (!escapeReverse_ && newer(front) && front.cm <= kReverseTriggerCm) done = true;
  if (done) {
    escaping_ = false;
    return settle(nowUs);  // sideBlocked_ stays set: settle, fresh sweep, then release or next step
  }
  return ranges_.decide(escapeMotion_, nowUs);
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
  nudge_.observe(ranges_);
  if (ranges_.health() != RangeHealth::Ready) {
    if (phase_ != DrivePhase::Recovering) nudge_.startRecovery(nowUs);
    if (phase_ == DrivePhase::Reversing) {
      // Never resume a pulse after sensor recovery or reuse pre-stop samples.
      settle(nowUs);
    }
    if (!escaping_ &&
        (phase_ == DrivePhase::TurningLeft || phase_ == DrivePhase::TurningRight)) {
      // Sweeping sonar beams often lose one echo. Stop as required, but do not let
      // such dropouts burn the normal turn budget; they have their own cap.
      if (turnSegments_ > 0) --turnSegments_;
      if (sensorAbortedTurns_ < 255) ++sensorAbortedTurns_;
    }
    escaping_ = false;  // an interrupted escape segment is never resumed
    phase_ = DrivePhase::Recovering;
    // Never reuse an interrupted motion or pre-recovery sweep.
    needPostStopSamples_ = true;
    stoppedUs_ = nowUs + kSettleUs;
    settlingUs_ = nowUs;
    {
      // v1.4: one sonar silent (NO_FALL) for 3 s, the others confirmed: short bounded pivots
      // (sonar_nudge.hpp). Same rule as in the zigzag (19/11 log: 20 s standing still).
      const Decision n = nudge_.tick(ranges_, nowUs);
      if (n.motion != Motion::Stop) return n;
    }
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
  // A side escape segment in progress is supervised by escapeStep (its own abort rules).
  if (escaping_) return escapeStep(nowUs);
  // Every motion sweeps part of the body past both sides. Stop even if the
  // obstacle is opposite the pivot direction or appears during a reverse.
  if (!sideBlocked_ && (left <= kSideStopCm || right <= kSideStopCm)) {
    sideBlocked_ = true;
    lastEscape_ = 0;
    settle(nowUs);
    return {Motion::Stop, StopReason::SideBlocked};
  }
  if (sideBlocked_) {
    if (nowUs - settlingUs_ < kSettleUs) {
      phase_ = DrivePhase::Settling;
      return {Motion::Stop, StopReason::SideBlocked};
    }
    phase_ = DrivePhase::SideBlocked;
    const bool stillBlocked = left <= kSideReleaseCm || right <= kSideReleaseCm;
    // Releasing the lock and starting an escape both need a sweep triggered after the stop.
    for (uint8_t i = 0; i < 3; ++i) {
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0)
        return {Motion::Stop, stillBlocked ? StopReason::SideBlocked
                                           : StopReason::AssessmentRequired};
    }
    if (stillBlocked) return startEscape(left, front, right, nowUs);
    sideBlocked_ = false;
    lastEscape_ = 0;
    phase_ = DrivePhase::Assess;
  }
  if (phase_ == DrivePhase::Reversing) {
    const bool clearanceSeen = front >= kReverseReleaseCm &&
        static_cast<int32_t>(ranges_.sample(1).triggeredUs - reverseUs_) >= 0;
    if (nowUs - reverseUs_ >= kReverseStopUs || clearanceSeen) {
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
      return settle(nowUs);
    }
    return ranges_.decide(turningLeft ? Motion::TurnLeft : Motion::TurnRight, nowUs);
  }
  if (phase_ == DrivePhase::WaitForPath) {
    if (nowUs - navigationWaitUs_ < kNavigationRetryUs)
      return {Motion::Stop, StopReason::NavigationWait};
    // A completed recheck renews the pivot budgets and drops a pending "must turn" flag so a
    // cleared route (or an open front) is used instead of waiting for ever. Pivots stay guarded
    // by sonar, side stop, IR and deadlines. Blind reversing only returns at a limited rate.
    turnSegments_ = 0;
    sensorAbortedTurns_ = 0;
    turnRequired_ = false;
    refillReverseBudget(nowUs);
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
    turnDirection_ = Motion::Stop;
  }
  if (turnRequired_ || left <= kSideStopCm || right <= kSideStopCm ||
      (wasRunning ? front <= kFrontStopCm : front < kFrontStartCm)) {
    if (wasRunning || !needPostStopSamples_) {
      needPostStopSamples_ = true;
      if (enableReverse_) {
        // Brake for the full settle interval right away. The next decision (turn or backup)
        // then only needs a sweep triggered after it, and no second stop.
        settledForEscape_ = true;
        settlingUs_ = nowUs;
        stoppedUs_ = nowUs + kSettleUs;
        phase_ = DrivePhase::Settling;
      } else {
        settledForEscape_ = false;
        stoppedUs_ = nowUs;
        phase_ = DrivePhase::Assess;
      }
      return {Motion::Stop, StopReason::PathBlocked};
    }
    for (uint8_t i = 0; i < 3; ++i) {
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0)
        return {Motion::Stop, StopReason::AssessmentRequired};
    }
    // Turn first: back up only when the front is too close (or no side has room to pivot).
    if (enableReverse_ && front <= kReverseTriggerCm) {
      if (!settledForEscape_) return settle(nowUs);
      reverseFirst_ = false;
      return reverse(nowUs);
    }
    // 2026-12-15: resumeReversing (dead end / NO_MOTION): one straight pulse before pivoting.
    if (enableReverse_ && reverseFirst_) {
      if (!settledForEscape_) return settle(nowUs);
      reverseFirst_ = false;
      return reverse(nowUs);
    }
    if (left >= kPivotSideCm || right >= kPivotSideCm) {
      if (turnSegments_ >= kMaxTurnSegments || sensorAbortedTurns_ >= kMaxTurnSegments) {
        return waitForPath(nowUs);
      }
      Motion turn = turnDirection_;
      if (!((turn == Motion::TurnLeft && left >= kPivotSideCm) ||
            (turn == Motion::TurnRight && right >= kPivotSideCm))) {
        turn = left >= kPivotSideCm && (right < kPivotSideCm || right - left <= 5)
            ? Motion::TurnLeft : Motion::TurnRight;
      }
      turnDirection_ = turn;
      settledForEscape_ = false;
      ++turnSegments_;
      ++turnsSinceBackup_;
      // After two unsuccessful pivots, try the other eligible direction.
      if (turnsSinceBackup_ > 2 && left >= kPivotSideCm && right >= kPivotSideCm) {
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
