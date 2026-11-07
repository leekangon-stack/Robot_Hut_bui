#include "zigzag.hpp"
#include "yaw_tracker.hpp"
#include <cmath>

namespace robot {
namespace {
float norm(float deg) { return angleDiffDeg(deg, 0.0f); }  // -> (-180, 180]
}

const char* zigPhaseName(ZigPhase phase) {
  switch (phase) {
    case ZigPhase::Boot: return "BOOT";
    case ZigPhase::Settle: return "SETTLE";
    case ZigPhase::Lane: return "LANE";
    case ZigPhase::Reverse: return "REVERSE";
    case ZigPhase::Turn: return "TURN";
    case ZigPhase::Shift: return "SHIFT";
    case ZigPhase::Recover: return "RECOVER";
    case ZigPhase::Fallback: return "FALLBACK";
    case ZigPhase::ReactiveOnly: return "REACTIVE_ONLY";
    case ZigPhase::FaultHeld: return "FAULT_HELD";
  }
  return "UNKNOWN";
}
const char* zigStepName(ZigStep step) {
  switch (step) {
    case ZigStep::LaneStart: return "LANE_START";
    case ZigStep::EndAssess: return "END_ASSESS";
    case ZigStep::ShiftAssess: return "SHIFT_ASSESS";
    case ZigStep::AfterShift: return "AFTER_SHIFT";
  }
  return "UNKNOWN";
}

void ZigzagDrive::begin(uint32_t nowUs) {
  if (initialized_) return;
  initialized_ = true;
  bootUs_ = nowUs;
  fallback_.begin(nowUs);
}

bool ZigzagDrive::motionBounded() const {
  switch (phase_) {
    case ZigPhase::Turn: return turn_.bounded();
    case ZigPhase::Reverse:
    case ZigPhase::Shift: return true;
    case ZigPhase::Fallback:
    case ZigPhase::ReactiveOnly: return fallback_.motionBounded();
    default: return false;
  }
}

uint32_t ZigzagDrive::motionDeadlineUs() const {
  switch (phase_) {
    case ZigPhase::Turn: return turn_.deadlineUs();
    case ZigPhase::Reverse: return motionUs_ + kZzReverseUs + 20000u - kTurnDeadlineMarginUs;
    case ZigPhase::Shift: return motionUs_ + kZzShiftUs + 20000u - kTurnDeadlineMarginUs;
    case ZigPhase::Fallback:
    case ZigPhase::ReactiveOnly: return fallback_.motionDeadlineUs();
    default: return motionUs_;
  }
}

DrivePhase ZigzagDrive::drivePhase() const {
  switch (phase_) {
    case ZigPhase::Boot: return DrivePhase::BootWait;
    case ZigPhase::Settle: return DrivePhase::Settling;
    case ZigPhase::Lane:
    case ZigPhase::Shift: return DrivePhase::Running;
    case ZigPhase::Reverse: return DrivePhase::Reversing;
    case ZigPhase::Turn:
      return turn_.direction() > 0 ? DrivePhase::TurningLeft : DrivePhase::TurningRight;
    case ZigPhase::Recover: return DrivePhase::Recovering;
    case ZigPhase::FaultHeld: return DrivePhase::FaultHeld;
    case ZigPhase::Fallback:
    case ZigPhase::ReactiveOnly: return fallback_.phase();
  }
  return DrivePhase::Assess;
}

Motion ZigzagDrive::turnDirection() const {
  if (phase_ == ZigPhase::Fallback || phase_ == ZigPhase::ReactiveOnly)
    return fallback_.turnDirection();
  return Motion::Stop;
}

uint8_t ZigzagDrive::turnSegments() const {
  if (phase_ == ZigPhase::Fallback || phase_ == ZigPhase::ReactiveOnly)
    return fallback_.turnSegments();
  return static_cast<uint8_t>(lanes_ & 0xff);
}

bool ZigzagDrive::sweepAfter(uint32_t us) const {
  for (uint8_t i = 0; i < 3; ++i)
    if (static_cast<int32_t>(ranges_.sample(i).triggeredUs - us) < 0) return false;
  return true;
}

void ZigzagDrive::forgetSides(uint32_t nowUs) {
  for (int i = 0; i < 2; ++i) sideCur_[i] = sidePrev_[i] = 200;
  sideBucketUs_ = nowUs;
}

void ZigzagDrive::rememberSides(float l, float c, float r, uint32_t nowUs) {
  if (nowUs - sideBucketUs_ >= kZzSideMemoryUs) {
    for (int i = 0; i < 2; ++i) { sidePrev_[i] = sideCur_[i]; sideCur_[i] = 200; }
    sideBucketUs_ = nowUs;
  }
  if (c <= kZzSideMemoryFrontCm) return;  // diagonal sonars may be seeing the end wall
  if (l < sideCur_[0]) sideCur_[0] = l;
  if (r < sideCur_[1]) sideCur_[1] = r;
}

float ZigzagDrive::sideMemory(bool left) const {
  const int i = left ? 0 : 1;
  return sideCur_[i] < sidePrev_[i] ? sideCur_[i] : sidePrev_[i];
}

Decision ZigzagDrive::settle(ZigStep next, uint32_t nowUs) {
  phase_ = ZigPhase::Settle;
  step_ = next;
  settleUs_ = nowUs;
  return stop(StopReason::Settling);
}

Decision ZigzagDrive::startMotion(Motion m, uint32_t nowUs) {
  ranges_.acknowledgeAssessment(nowUs);
  motionUs_ = nowUs;
  return ranges_.decide(m, nowUs);
}

Decision ZigzagDrive::startTurn(float target, ZigStep next, float yaw, float rate,
                                uint32_t nowUs) {
  const float l = ranges_.sample(0).cm, r = ranges_.sample(2).cm;
  float delta = angleDiffDeg(target, yaw);
  if (std::fabs(delta) > kTurnToleranceDeg) {  // even a small pivot swings the front corners
    const bool leftOk = l >= kZzPivotNowCm, rightOk = r >= kZzPivotNowCm;
    const bool left = delta > 0;
    if (!(left ? leftOk : rightOk)) {
      // A half turn can go either way; anything else needs that side.
      if (std::fabs(delta) >= 170.0f && (left ? rightOk : leftOk)) {
        target = norm(yaw + (left ? -179.0f : 179.0f));
        delta = angleDiffDeg(target, yaw);
      } else {
        ++pivotBlocked_;
        return handOver("NO_PIVOT_ROOM", nowUs);
      }
    }
  }
  turnTarget_ = target;
  step_ = next;
  ranges_.acknowledgeAssessment(nowUs);
  turn_.start(target, yaw, nowUs);
  phase_ = ZigPhase::Turn;
  const Motion m = turn_.tick(yaw, rate, true, nowUs);
  if (!turn_.active()) return settle(next, nowUs);  // already on target
  return ranges_.decide(m, nowUs);
}

bool ZigzagDrive::flipSweep() {
  ++flips_;
  if (++flipsInRegion_ >= kZzFlipsPerRegion) return false;
  flippedThisEnd_ = true;
  sweepHeading_ = norm(sweepHeading_ + 180.0f);
  return true;
}

Decision ZigzagDrive::backOff(ZigStep next, uint32_t nowUs) {
  if (reverses_ >= kZzMaxReverses) return settle(next, nowUs);
  ++reverses_;
  reverseNext_ = next;
  phase_ = ZigPhase::Reverse;
  // Motors were just stopped by the aborted turn; the reverse is the same bounded 200 ms pulse.
  return startMotion(Motion::Reverse, nowUs);
}

Decision ZigzagDrive::turnTrouble(const char* why, uint32_t nowUs) {
  ++turnTroubles_;
  handOverWhy_ = why;  // shown in the ZZ line even when no hand-over follows
  const bool sweepTurn = step_ == ZigStep::ShiftAssess;
  if (sweepTurn && !flippedThisEnd_) {
    // Could not turn toward this sweep side: try the other side (pivot the other way).
    if (!flipSweep()) return handOver("REGION_DONE", nowUs, kZzExploreUs);
    return backOff(ZigStep::EndAssess, nowUs);
  }
  if (reverses_ < kZzMaxReverses) return backOff(sweepTurn ? ZigStep::EndAssess : step_, nowUs);
  return handOver(why, nowUs);
}

Decision ZigzagDrive::handOver(const char* why, uint32_t nowUs, uint32_t minUs) {
  handOverWhy_ = why;
  fallbackMinUs_ = minUs;
  flipsInRegion_ = 0;
  ++fallbacks_;
  phase_ = ZigPhase::Fallback;
  fallbackUs_ = nowUs;
  fallbackForward_ = false;
  fallback_.resume(nowUs);
  return stop(StopReason::Settling);
}

Decision ZigzagDrive::tick(bool irFault, uint32_t nowUs, bool imuOk, float yaw, float rate) {
  if (!initialized_) begin(nowUs);
  if (phase_ == ZigPhase::FaultHeld || irFault) {
    if (turn_.active()) turn_.abort();
    phase_ = ZigPhase::FaultHeld;
    fallback_.tick(true, nowUs);  // keep the reactive planner latched too
    return stop(StopReason::NoFloorOrIrSignalLost);
  }
  if (phase_ == ZigPhase::Boot) {
    if (nowUs - bootUs_ < kZzBootHoldUs) return stop(StopReason::BootWait);
    if (!imuOk) {
      handOverWhy_ = "NO_IMU";
      phase_ = ZigPhase::ReactiveOnly;
      return fallback_.tick(false, nowUs);  // plain autonomy-v4
    }
    ranges_.requireReady(nowUs);
    h0_ = norm(yaw);
    laneHeading_ = h0_;
    sweepHeading_ = norm(h0_ - 90.0f);
    lanes_ = 1;
    return settle(ZigStep::LaneStart, nowUs);
  }
  if (phase_ == ZigPhase::ReactiveOnly) return fallback_.tick(false, nowUs);
  if (!imuOk) {  // MPU lost after boot: reactive until reset
    if (turn_.active()) turn_.abort();
    handOverWhy_ = "IMU_LOST";
    ++fallbacks_;
    phase_ = ZigPhase::ReactiveOnly;
    fallback_.resume(nowUs);
    return stop(StopReason::SensorWait);
  }
  if (phase_ == ZigPhase::Fallback) {
    const Decision d = fallback_.tick(false, nowUs);
    if (d.motion == Motion::Forward) {
      if (!fallbackForward_) { fallbackForward_ = true; forwardSinceUs_ = nowUs; }
    } else {
      fallbackForward_ = false;
    }
    const bool freed = fallbackForward_ && nowUs - fallbackUs_ >= fallbackMinUs_ &&
                       nowUs - forwardSinceUs_ >= kZzFallbackForwardUs;
    // Only leave between motions (BootDrive bounded segments are never cut short).
    const bool timedOut = nowUs - fallbackUs_ >= kZzFallbackMaxUs && d.motion == Motion::Stop;
    if (freed || timedOut) {
      // Back to lanes on the nearest grid heading of the original frame (walls stay parallel).
      const float k = std::round(angleDiffDeg(yaw, h0_) / 90.0f);
      laneHeading_ = norm(h0_ + 90.0f * k);
      const float rel = std::fabs(angleDiffDeg(sweepHeading_, laneHeading_));
      if (rel < 45.0f || rel > 135.0f) sweepHeading_ = norm(laneHeading_ - 90.0f);
      ++lanes_;
      ++regions_;
      blockedStarts_ = 0;
      return settle(ZigStep::LaneStart, nowUs);
    }
    return d;
  }

  // Sonar health: never move on unconfirmed ranges (same rules as BootDrive).
  ranges_.poll(nowUs);
  if (ranges_.health() != RangeHealth::Ready) {
    if (phase_ != ZigPhase::Recover) {
      // An interrupted turn is redone by the next step (LaneStart / ShiftAssess re-aim first).
      afterRecover_ = phase_ == ZigPhase::Lane ? ZigStep::LaneStart
                    : phase_ == ZigPhase::Shift ? ZigStep::AfterShift
                    : phase_ == ZigPhase::Reverse ? ZigStep::EndAssess : step_;
      if (turn_.active()) turn_.abort();
      phase_ = ZigPhase::Recover;
      recoverPending_ = false;
    }
    if (ranges_.health() == RangeHealth::FaultHeld) {
      if (!recoverPending_) { recoverPending_ = true; recoverUs_ = nowUs; }
      if (nowUs - recoverUs_ >= kZzSensorRetryUs) {
        ranges_.retryRecovery(nowUs);
        recoverPending_ = false;
      }
      return stop(StopReason::SensorWait);
    }
    return ranges_.decide(Motion::Stop, nowUs);
  }
  if (phase_ == ZigPhase::Recover) {
    realignPending_ = false;
    return settle(afterRecover_, nowUs);
  }

  const float l = ranges_.sample(0).cm, c = ranges_.sample(1).cm, r = ranges_.sample(2).cm;
  switch (phase_) {
    case ZigPhase::Lane: {
      rememberSides(l, c, r, nowUs);
      if (c <= kZzFrontStopCm || l <= kZzSideStopCm || r <= kZzSideStopCm)
        return settle(ZigStep::EndAssess, nowUs);
      const float dev = angleDiffDeg(yaw, laneHeading_);
      if (std::fabs(dev) > kZzRealignDeg) {
        // Stop, re-aim slightly past the lane heading, continue the same lane.
        ++realigns_;
        float over = -0.5f * dev;
        if (over > kZzRealignOverDeg) over = kZzRealignOverDeg;
        if (over < -kZzRealignOverDeg) over = -kZzRealignOverDeg;
        turnTarget_ = norm(laneHeading_ + over);
        phase_ = ZigPhase::Settle;
        step_ = ZigStep::LaneStart;
        settleUs_ = nowUs;
        realignPending_ = true;
        return stop(StopReason::Settling);
      }
      return ranges_.decide(Motion::Forward, nowUs);
    }
    case ZigPhase::Shift: {
      if (c <= kZzFrontStopCm || l <= kZzShiftSideStopCm || r <= kZzShiftSideStopCm ||
          nowUs - motionUs_ >= kZzShiftUs)
        return settle(ZigStep::AfterShift, nowUs);
      return ranges_.decide(Motion::Forward, nowUs);
    }
    case ZigPhase::Reverse: {
      if (nowUs - motionUs_ >= kZzReverseUs - 2000u) return settle(reverseNext_, nowUs);
      return ranges_.decide(Motion::Reverse, nowUs);
    }
    case ZigPhase::Turn: {
      // Sonars sampled after the turn started; anything nearly touching: hand over.
      const auto after = [&](uint8_t ch) {
        return static_cast<int32_t>(ranges_.sample(ch).triggeredUs - motionUs_) >= 0;
      };
      const uint8_t turnSide = turn_.direction() > 0 ? 0 : 2;
      for (uint8_t ch = 0; ch < 3; ++ch) {
        const float limit = ch == turnSide ? kZzPivotAbortCm : kZzTurnAbortCm;
        if (after(ch) && ranges_.sample(ch).cm <= limit) {
          turn_.abort();
          return turnTrouble("TURN_TOO_CLOSE", nowUs);
        }
      }
      const Motion m = turn_.tick(yaw, rate, true, nowUs);
      if (turn_.state() == TurnState::Failed) return turnTrouble("TURN_FAILED", nowUs);
      if (!turn_.active()) return settle(step_, nowUs);
      return ranges_.decide(m, nowUs);
    }
    case ZigPhase::Settle: {
      if (nowUs - settleUs_ < kZzSettleUs) return stop(StopReason::Settling);
      if (!sweepAfter(settleUs_ + kZzSettleUs)) return stop(StopReason::AssessmentRequired);
      return decideStep(l, c, r, yaw, nowUs);
    }
    default:
      return stop(StopReason::Settling);
  }
}

Decision ZigzagDrive::decideStep(float l, float c, float r, float yaw, uint32_t nowUs) {
  if (realignPending_) {
    realignPending_ = false;
    motionUs_ = nowUs;
    return startTurn(turnTarget_, ZigStep::LaneStart, yaw, 0, nowUs);
  }
  switch (step_) {
    case ZigStep::LaneStart: {
      // Not facing the lane heading (after recovery or hand-over): turn to it first.
      if (std::fabs(angleDiffDeg(yaw, laneHeading_)) > kZzRealignDeg + kTurnToleranceDeg) {
        motionUs_ = nowUs;
        return startTurn(laneHeading_, ZigStep::LaneStart, yaw, 0, nowUs);
      }
      if (c >= kZzFrontStartCm && l > kZzSideStopCm && r > kZzSideStopCm) {
        blockedStarts_ = 0;
        reverses_ = 0;
        flippedThisEnd_ = false;
        phase_ = ZigPhase::Lane;
        forgetSides(nowUs);
        rememberSides(l, c, r, nowUs);
        return startMotion(Motion::Forward, nowUs);
      }
      if (++blockedStarts_ > kZzMaxBlockedStarts) return handOver("LANES_BLOCKED", nowUs);
      step_ = ZigStep::EndAssess;
      return decideStep(l, c, r, yaw, nowUs);
    }
    case ZigStep::EndAssess: {
      if (c <= kZzReverseTriggerCm) {
        if (reverses_ >= kZzMaxReverses) return handOver("TOO_CLOSE", nowUs);
        ++reverses_;
        reverseNext_ = ZigStep::EndAssess;
        phase_ = ZigPhase::Reverse;
        return startMotion(Motion::Reverse, nowUs);
      }
      // Room for the front corners on the side the robot turns to (see kZzPivotSideCm)?
      const bool toLeft = angleDiffDeg(sweepHeading_, yaw) > 0;
      // (Current diagonal readings are not used: at the lane end they see the end wall.)
      const auto room = [&](bool left) { return sideMemory(left) >= kZzPivotSideCm; };
      if (!room(toLeft)) {
        ++pivotBlocked_;
        // A wall right beside us on the sweep side: the room ends there, sweep back.
        if (!flippedThisEnd_ && room(!toLeft)) {
          if (!flipSweep()) return handOver("REGION_DONE", nowUs, kZzExploreUs);
        } else {
          return handOver("NO_PIVOT_ROOM", nowUs);
        }
      }
      motionUs_ = nowUs;
      return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
    }
    case ZigStep::ShiftAssess: {
      if (std::fabs(angleDiffDeg(yaw, sweepHeading_)) > kZzRealignDeg + kTurnToleranceDeg) {
        motionUs_ = nowUs;
        return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
      }
      if (c >= kZzShiftMinFrontCm && l > kZzShiftSideStopCm && r > kZzShiftSideStopCm) {
        phase_ = ZigPhase::Shift;
        return startMotion(Motion::Forward, nowUs);
      }
      if (!flippedThisEnd_) {
        // Far wall reached in the sweep direction: sweep back the other way from now on.
        if (!flipSweep()) return handOver("REGION_DONE", nowUs, kZzExploreUs);
        motionUs_ = nowUs;
        return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
      }
      return handOver("SWEEP_BLOCKED", nowUs);
    }
    case ZigStep::AfterShift: {
      laneHeading_ = norm(laneHeading_ + 180.0f);
      ++lanes_;
      motionUs_ = nowUs;
      return startTurn(laneHeading_, ZigStep::LaneStart, yaw, 0, nowUs);
    }
  }
  return stop(StopReason::Settling);
}
}  // namespace robot
