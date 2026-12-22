#include "boot_drive.hpp"
#include <cmath>
#include "yaw_tracker.hpp"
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
  deadEnd_ = false;          // resumeDeadEnd sets it again; the pulse budget is NOT renewed here
  deadEndEpisode_ = false;
  rearCheck_ = false;        // the zigzag passes on its own rear check (setRearBlocked)
  rearBlocked_ = false;
  rearNoMove_ = 0;
  stepDir_ = Motion::Stop;
  lockDir_ = Motion::Stop;  // (22/12 C) setTurnLock sets it again
  lockReverses_ = 0;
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
  if (rearCheck_ && !rearPulseEnded_) {  // a reverse pulse just ended (C)
    rearPulseEnded_ = true;
    rearPulseEndUs_ = nowUs;
  }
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
void BootDrive::enterDeadEnd() {
  if (!deadEndEpisode_) {
    deadEndEntryYaw_ = yaw_;
    deadEndEntryValid_ = yawValid_;
  }
  deadEndEpisode_ = true;
  deadEnd_ = true;
}
bool BootDrive::deadEndAngled() const {
  return deadEndEpisode_ && yawValid_ && deadEndEntryValid_ &&
         std::fabs(angleDiffDeg(yaw_, deadEndEntryYaw_)) > kDeadEndBackOutDevDeg;
}
void BootDrive::beginRearCheck() {
  for (uint8_t i = 0; i < 3; ++i) rearStartCm_[i] = ranges_.sample(i).cm;
  rearPulseStartUs_ = escaping_ ? escapeUs_ : reverseUs_;
  rearCheck_ = true;
  rearPulseEnded_ = false;
}
// 2026-12-21 dead-end back-out, see kDeadEndMaxPulses. Called standing still on a fresh sweep.
bool BootDrive::deadEndWanted(float left, float front, float right, uint32_t nowUs) {
  if (!enableReverse_) return false;
  // (C) rear blocked, (B) turned away from the dead end: no straight back-out pulse.
  if (rearBlocked_ || deadEndAngled()) return false;
  if (deadEndUsed_ > 0 && nowUs - deadEndRefillUs_ >= kReverseRefillUs) {
    --deadEndUsed_;
    deadEndRefillUs_ = nowUs;
  }
  if (deadEndUsed_ >= kDeadEndMaxPulses) return false;
  if (left >= kPivotSideCm || right >= kPivotSideCm) return false;  // room to pivot: pivot
  // In an episode the front does not matter any more (backing out raises it).
  return deadEndEpisode_ || front < kFrontStartCm;
}
bool BootDrive::deadEndStep(float left, float right, uint32_t nowUs, Decision& out) {
  if (phase_ == DrivePhase::Reversing) {
    // A full straight pulse (no early end on a clear front: in a passage that means nothing),
    // stopped when a diagonal gets worse (the body is angled into that wall).
    const auto worse = [this](uint8_t ch, float startCm) {
      const RangeSample& s = ranges_.sample(ch);
      if (static_cast<int32_t>(s.triggeredUs - reverseUs_) < 0) return false;
      return s.cm < startCm - kEscapeWorsenCm || (s.cm <= kDeadEndSideStopCm && s.cm < startCm);
    };
    if (nowUs - reverseUs_ >= kReverseStopUs || worse(0, deadEndStartCm_[0]) ||
        worse(2, deadEndStartCm_[1])) {
      out = settle(nowUs);
    } else {
      out = ranges_.decide(Motion::Reverse, nowUs);
    }
    return true;
  }
  if (phase_ == DrivePhase::Settling && nowUs - settlingUs_ < kSettleUs) {
    out = {Motion::Stop, StopReason::Settling};
    return true;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0) {
      out = {Motion::Stop, StopReason::AssessmentRequired};
      return true;
    }
  }
  // Pivot room on a side, seen on kDeadEndOpenSamples distinct sweeps in a row.
  const float cm[2] = {left, right};
  for (uint8_t k = 0; k < 2; ++k) {
    const uint32_t t = ranges_.sample(k == 0 ? 0 : 2).triggeredUs;
    if (t != deadEndSeenUs_[k]) {
      deadEndSeenUs_[k] = t;
      deadEndOpen_[k] = cm[k] >= kPivotSideCm ? static_cast<uint8_t>(deadEndOpen_[k] + 1) : 0;
    }
  }
  const bool openL = deadEndOpen_[0] >= kDeadEndOpenSamples;
  const bool openR = deadEndOpen_[1] >= kDeadEndOpenSamples;
  if (openL || openR) {
    // Pivot that way by the normal rules; the episode (no forward drive) lasts until a pivot
    // is completed, and a pivot cut by a side lock backs out further (see the side lock).
    deadEnd_ = false;
    turnDirection_ = openL && (!openR || left >= right) ? Motion::TurnLeft : Motion::TurnRight;
    return false;
  }
  if (deadEndOpen_[0] > 0 || deadEndOpen_[1] > 0) {
    out = {Motion::Stop, StopReason::AssessmentRequired};  // one more look before pivoting
    return true;
  }
  if (!deadEndWanted(left, 0.0f, right, nowUs)) {
    deadEnd_ = false;  // no pulse left: tick() waits for one to come back (episode goes on)
    return false;
  }
  ++deadEndUsed_;
  deadEndRefillUs_ = nowUs;
  if (backOutPulses_ < 0xFFFF) ++backOutPulses_;
  deadEndStartCm_[0] = left;
  deadEndStartCm_[1] = right;
  deadEndOpen_[0] = deadEndOpen_[1] = 0;
  turnRequired_ = true;
  settledForEscape_ = false;
  reverseUs_ = nowUs;
  needPostStopSamples_ = false;
  beginRearCheck();
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::Reversing;
  out = ranges_.decide(Motion::Reverse, nowUs);
  return true;
}
Decision BootDrive::reverse(uint32_t nowUs) {
  // (C) rear blocked; (B) in a dead end and turned away from it: never back at an angle.
  if (reverseSegments_ >= kMaxReverseSegments || rearBlocked_ || deadEndAngled()) {
    Decision d;  // (C) a short step pivot instead of standing still
    if (lockedStep(ranges_.sample(0).cm, ranges_.sample(1).cm, ranges_.sample(2).cm, nowUs, d))
      return d;  // (22/12 C) under a turn lock: the locked way only
    if (stepPivot(ranges_.sample(0).cm, ranges_.sample(1).cm, ranges_.sample(2).cm, nowUs, d))
      return d;
    return waitForPath(nowUs);
  }
  ++reverseSegments_;  // An interrupted pulse still consumes its budget.
  reverseRefillUs_ = nowUs;
  turnRequired_ = true;  // Backing creates distance, not a new heading.
  settledForEscape_ = false;
  reverseUs_ = nowUs;
  needPostStopSamples_ = false;
  beginRearCheck();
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
  {
    // 2026-12-22 (C): under a turn lock never the escape pivot the other way (log 22/12
    // 00:31:49 76..97 s: -43 <-> +40 deg ~10 times); step on, reverse, or stand.
    Decision d;
    if (lockedStep(left, front, right, nowUs, d)) return d;
  }
  const bool leftBlocked = left <= kSideReleaseCm;
  const bool rightBlocked = right <= kSideReleaseCm;
  Motion pivot = Motion::Stop;
  // Never pivot into a too-close front, and only toward a side with room.
  if (front > kReverseTriggerCm) {
    if (rightBlocked && !leftBlocked && left >= kEscapePivotSideCm) pivot = Motion::TurnLeft;
    if (leftBlocked && !rightBlocked && right >= kEscapePivotSideCm) pivot = Motion::TurnRight;
  }
  // 2026-12-21: in a dead end (no side with the pivot room) the short escape pivots only
  // wiggle the front corners toward the walls (log 21/12 18:13/18:19: 8..15 deg left/right
  // for 15..20 s, corners at 2.6..7 cm): back out only.
  // The back-out pulses (deadEndWanted) are then the only blind reverse: no extra escape reverse.
  // 2026-12-21 (B, C): not when no back-out pulse can come (rear blocked / turned away from the
  // entry heading): then the short escape pivot is the only way left ("stop reversing, turn").
  const bool deadEndOnly = deadEndEpisode_ && left < kPivotSideCm && right < kPivotSideCm &&
                           !rearBlocked_ && !deadEndAngled();
  if (deadEndOnly) pivot = Motion::Stop;
  const bool canReverse = enableReverse_ && !deadEndOnly && !rearBlocked_ && !deadEndAngled() &&
                          reverseSegments_ < kMaxReverseSegments;
  const bool alternate = lastEscape_ == kEscapePivot && canReverse;
  const bool usePivot = pivot != Motion::Stop && !alternate;
  if (usePivot) lockFromTurn(pivot);
  if (!usePivot && !canReverse) {
    Decision d;
    if (stepPivot(left, front, right, nowUs, d)) return d;  // (C) no standing still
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
  escapePivotUs_ = kEscapePivotMaxUs;
  escapeReverse_ = !usePivot;
  escapeMotion_ = usePivot ? pivot : Motion::Reverse;
  lastEscape_ = usePivot ? kEscapePivot : kEscapeReverse;
  if (!usePivot) {
    ++reverseSegments_;
    reverseRefillUs_ = nowUs;
    turnRequired_ = true;  // same rule as any backup: change heading before going forward
    beginRearCheck();
  }
  settledForEscape_ = false;
  needPostStopSamples_ = false;
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::SideBlocked;  // log shows NAV=SIDE_BLOCKED with the moving MOTOR
  return ranges_.decide(escapeMotion_, nowUs);
}
bool BootDrive::stepPivot(float left, float front, float right, uint32_t nowUs, Decision& out) {
  if (front < kStepPivotFrontCm) return false;
  const bool lOk = left >= kStepPivotSideCm, rOk = right >= kStepPivotSideCm;
  Motion dir = stepDir_;  // the same way as the last step while it has room ("cung chieu")
  if (turnLocked()) {
    // 2026-12-22 (C): only the locked way.
    if (!(lockDir_ == Motion::TurnLeft ? lOk : rOk)) return false;
    dir = lockDir_;
  } else {
    if (!lOk && !rOk) return false;
    if (!((dir == Motion::TurnLeft && lOk) || (dir == Motion::TurnRight && rOk)))
      dir = lOk && (!rOk || left >= right) ? Motion::TurnLeft : Motion::TurnRight;
  }
  lockFromTurn(dir);
  stepDir_ = dir;
  const bool toLeft = dir == Motion::TurnLeft;
  escapeChannel_ = toLeft ? 0 : 2;  // the side the front corner swings toward
  escapeStartCm_ = toLeft ? left : right;
  escapeOtherStartCm_ = toLeft ? right : left;
  escapeUs_ = nowUs;
  escaping_ = true;
  escapeReverse_ = false;
  escapePivotUs_ = kStepPivotUs;
  escapeMotion_ = dir;
  lastEscape_ = kEscapePivot;
  settledForEscape_ = false;
  needPostStopSamples_ = false;
  ranges_.acknowledgeAssessment(nowUs);
  phase_ = DrivePhase::SideBlocked;
  out = ranges_.decide(dir, nowUs);
  return true;
}

bool BootDrive::lockedStep(float left, float front, float right, uint32_t nowUs, Decision& out) {
  if (!turnLocked()) return false;
  if (stepPivot(left, front, right, nowUs, out)) return true;  // the locked way, if it has room
  // No room that way (or ahead): one blind reverse pulse at this angle, as done by hand
  // (kLockMaxReverses, rear check; not once turned past kDeadEndExitDeg: the rear then faces
  // the dead end). Bounded like any escape reverse (kReverseStopUs, motionDeadlineUs).
  const bool pastQuarter = yawValid_ && deadEndEntryValid_ &&
                           std::fabs(angleDiffDeg(yaw_, deadEndEntryYaw_)) > kDeadEndExitDeg;
  if (lockReverses_ > 0 && nowUs - lockRefillUs_ >= kReverseRefillUs) {
    --lockReverses_;
    lockRefillUs_ = nowUs;
  }
  if (enableReverse_ && !rearBlocked_ && !pastQuarter && lockReverses_ < kLockMaxReverses) {
    ++lockReverses_;
    lockRefillUs_ = nowUs;
    if (backOutPulses_ < 0xFFFF) ++backOutPulses_;
    reverseFirst_ = false;
    const bool leftWorse = left <= right;
    escapeChannel_ = leftWorse ? 0 : 2;
    escapeStartCm_ = leftWorse ? left : right;
    escapeOtherStartCm_ = leftWorse ? right : left;
    escapeUs_ = nowUs;
    escaping_ = true;
    escapePivotUs_ = kEscapePivotMaxUs;
    escapeReverse_ = true;
    escapeMotion_ = Motion::Reverse;
    lastEscape_ = kEscapeReverse;
    turnRequired_ = true;
    beginRearCheck();
    settledForEscape_ = false;
    needPostStopSamples_ = false;
    ranges_.acknowledgeAssessment(nowUs);
    phase_ = DrivePhase::SideBlocked;
    out = ranges_.decide(Motion::Reverse, nowUs);
    return true;
  }
  // 2026-12-22 review (A): the locked way is used up. The other way if it has the step room (see
  // kLockMaxReverses: standing here had no end without the MPU), else stand and look again.
  const float otherSide = lockDir_ == Motion::TurnLeft ? right : left;
  if (otherSide >= kStepPivotSideCm && front >= kStepPivotFrontCm) {
    lockDir_ = Motion::Stop;
    stepDir_ = Motion::Stop;
    return false;
  }
  out = waitForPath(nowUs);
  return true;
}
Decision BootDrive::escapeStep(uint32_t nowUs) {
  const auto newer = [this](const RangeSample& s) {
    return static_cast<int32_t>(s.triggeredUs - escapeUs_) >= 0;
  };
  const auto& blocked = ranges_.sample(escapeChannel_);
  const auto& other = ranges_.sample(escapeChannel_ == 0 ? 2 : 0);
  const auto& front = ranges_.sample(1);
  const uint32_t elapsed = nowUs - escapeUs_;
  bool done = elapsed >= (escapeReverse_ ? kReverseStopUs : escapePivotUs_);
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
    rearCheck_ = false;  // ...and an interrupted reverse pulse says nothing about the rear (C)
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
  // 2026-12-21 (C): a full reverse pulse ended: on the first sweep after its settle, did the
  // robot move? (front up >= kRearStuckCm, or a diagonal changed that much)
  if (rearCheck_ && rearPulseEnded_ && !escaping_ && phase_ != DrivePhase::Reversing) {
    bool fresh = true;
    for (uint8_t i = 0; i < 3; ++i)
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - (rearPulseEndUs_ + kSettleUs)) < 0)
        fresh = false;
    if (fresh) {
      rearCheck_ = false;
      // (B) short pulses and readings under kRearMinCm are not judged.
      const float now[3] = {left, front, right};
      uint8_t judged = 0;
      bool moved = false;
      if (rearPulseEndUs_ - rearPulseStartUs_ >= kRearMinPulseUs) {
        for (uint8_t i = 0; i < 3; ++i) {
          if (rearStartCm_[i] < kRearMinCm || now[i] < kRearMinCm) continue;
          ++judged;
          const float d = now[i] - rearStartCm_[i];
          if (i == 1 ? d >= kRearStuckCm : std::fabs(d) >= kRearStuckCm) moved = true;
        }
      }
      if (judged > 0 && moved) rearNoMove_ = 0;
      if (judged > 0 && !moved) {
        if (rearStuck_ < 0xFFFF) ++rearStuck_;
        if (++rearNoMove_ >= kRearStuckPulses) {
          rearNoMove_ = 0;
          rearBlocked_ = true;
          rearBlockedUs_ = nowUs;
          deadEnd_ = false;  // the back-out cannot go on (the episode itself stays)
        }
      }
    }
  }
  if (rearBlocked_ && nowUs - rearBlockedUs_ >= kRearRetryUs) rearBlocked_ = false;
  // A side escape segment in progress is supervised by escapeStep (its own abort rules).
  if (escaping_) return escapeStep(nowUs);
  // Dead-end back-out (2026-12-21) in progress: its own side rules, see deadEndStep.
  if (deadEnd_) {
    Decision d;
    if (deadEndStep(left, right, nowUs, d)) return d;
  }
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
    if (stillBlocked) {
      // In a dead end: back straight out instead of the escape segments (2026-12-21).
      if (deadEndWanted(left, front, right, nowUs)) {
        sideBlocked_ = false;
        lastEscape_ = 0;
        enterDeadEnd();
        deadEndOpen_[0] = deadEndOpen_[1] = 0;
        Decision d;
        if (deadEndStep(left, right, nowUs, d)) return d;
        return startEscape(left, front, right, nowUs);  // (not reached: a pulse is left)
      }
      return startEscape(left, front, right, nowUs);
    }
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
      rearBlocked_ = false;   // (C) a new heading: the rear may be free again
      rearNoMove_ = 0;
      // ...and ends a dead-end episode (forward allowed again). 2026-12-21 (B): with a heading,
      // only once the robot faces >= kDeadEndExitDeg away from where it entered; until then it
      // keeps turning (no forward drive, no back-out at an angle).
      if (deadEndEpisode_ && yawValid_ && deadEndEntryValid_ &&
          std::fabs(angleDiffDeg(yaw_, deadEndEntryYaw_)) < kDeadEndExitDeg) {
        turnRequired_ = true;
      } else {
        deadEndEpisode_ = false;
        deadEnd_ = false;
        lockDir_ = Motion::Stop;  // (22/12 C)
        lockReverses_ = 0;
      }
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
    // 2026-12-21: not in a dead-end episode: dropping the flag there let the robot drive
    // forward into the dead end again after each recheck (log 21/12 18:19, at 36/51/74/91 s).
    if (!deadEndEpisode_) turnRequired_ = false;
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
  // 2026-12-22 review (C, user approved): turned >= kDeadEndExitDeg out of a dead end by short
  // step pivots, standing on a fresh sweep with the start room ahead: the way out. Only a normal
  // pivot ended the episode, and in a ~60 cm passage no side ever has its 30 cm: the robot faced
  // the open end and kept stepping round past it.
  if (deadEndEpisode_ && phase_ == DrivePhase::Assess && yawValid_ && deadEndEntryValid_ &&
      front >= kFrontStartCm && left > kSideStopCm && right > kSideStopCm &&
      std::fabs(angleDiffDeg(yaw_, deadEndEntryYaw_)) >= kDeadEndExitDeg) {
    bool fresh = true;
    for (uint8_t i = 0; i < 3; ++i)
      if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - stoppedUs_) < 0) fresh = false;
    if (fresh) {
      turnRequired_ = deadEndEpisode_ = deadEnd_ = false;
      reverseFirst_ = false;
      lockDir_ = Motion::Stop;
      lockReverses_ = 0;
    }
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
    // 2026-12-21: dead end (front blocked, no side with the pivot room): back straight out.
    if (deadEndWanted(left, front, right, nowUs)) {
      if (!settledForEscape_) return settle(nowUs);
      if (!deadEndEpisode_) deadEndOpen_[0] = deadEndOpen_[1] = 0;
      enterDeadEnd();
      reverseFirst_ = false;
      Decision d;
      if (deadEndStep(left, right, nowUs, d)) return d;
    }
    // Still in a dead end with the pulses used up: stand and wait for one to come back (one
    // per kReverseRefillUs, the old blind-reverse rate). Never forward, no other reverse.
    // 2026-12-21 (B, C): no back-out pulse can come (rear blocked, or turned away from the entry
    // heading): a short escape pivot toward a side with kEscapePivotSideCm if there is one.
    if (deadEndEpisode_ && left < kPivotSideCm && right < kPivotSideCm) {
      Decision d;
      if (lockedStep(left, front, right, nowUs, d)) return d;  // (22/12 C) the locked way only
      if (rearBlocked_ || deadEndAngled()) return startEscape(left, front, right, nowUs);
      // (C) back-out pulses used up: a short step pivot instead of standing still
      if (stepPivot(left, front, right, nowUs, d)) return d;
      return waitForPath(nowUs);
    }
    // Turn first: back up only when the front is too close (or no side has room to pivot).
    if (enableReverse_ && front <= kReverseTriggerCm && !rearBlocked_ && !deadEndAngled()) {
      if (!settledForEscape_) return settle(nowUs);
      reverseFirst_ = false;
      return reverse(nowUs);
    }
    // 2026-12-15: resumeReversing (dead end / NO_MOTION): one straight pulse before pivoting.
    if (enableReverse_ && reverseFirst_ && !rearBlocked_ && !deadEndAngled()) {
      if (!settledForEscape_) return settle(nowUs);
      reverseFirst_ = false;
      return reverse(nowUs);
    }
    // 2026-12-22 review: front <= kReverseTriggerCm here means no reverse is allowed (rear blocked,
    // or turned away from the dead end). A normal pivot would be cut on its first tick by the
    // "stop before reversing" rule above, again and again (2D MODEL, furnished room: L 17, C 17,
    // R 35, ~32 s standing). Short checked steps instead, as everywhere else without a reverse.
    if (enableReverse_ && front <= kReverseTriggerCm) {
      Decision d;
      if (lockedStep(left, front, right, nowUs, d)) return d;
      if (stepPivot(left, front, right, nowUs, d)) return d;
      return waitForPath(nowUs);
    }
    if (left >= kPivotSideCm || right >= kPivotSideCm) {
      // 2026-12-22 (C): under a turn lock only the locked side counts; no pivot room there ->
      // a short step that way, a reverse pulse, or stand.
      if (turnLocked() && (lockDir_ == Motion::TurnLeft ? left : right) < kPivotSideCm) {
        Decision d;
        if (lockedStep(left, front, right, nowUs, d)) return d;
      }
      if (turnSegments_ >= kMaxTurnSegments || sensorAbortedTurns_ >= kMaxTurnSegments) {
        return waitForPath(nowUs);
      }
      Motion turn = turnLocked() ? lockDir_ : turnDirection_;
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
      if (!turnLocked() && turnsSinceBackup_ > 2 && left >= kPivotSideCm &&
          right >= kPivotSideCm) {
        turn = turn == Motion::TurnLeft ? Motion::TurnRight : Motion::TurnLeft;
        turnDirection_ = turn;
        turnsSinceBackup_ = 1;
      }
      lockFromTurn(turn);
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
  rearBlocked_ = false;  // (C) driving forward leaves whatever was behind
  rearNoMove_ = 0;
  stepDir_ = Motion::Stop;
  phase_ = DrivePhase::Running;
  return ranges_.decide(Motion::Forward, nowUs);
}
}  // namespace robot
