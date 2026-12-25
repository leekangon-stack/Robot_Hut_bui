#include "zigzag.hpp"
#include <cmath>
#include <cstring>

namespace robot {
namespace {
float norm(float deg) { return angleDiffDeg(deg, 0.0f); }  // -> (-180, 180]
constexpr float kDegToRad = 3.14159265f / 180.0f;
}

float pivotRoomCm(float turnDeg) {
  float a = std::fabs(turnDeg);
  if (a >= 60.0f) return kZzPivotNowCm;  // the corner's sideways travel peaks at ~60 deg
  a *= kDegToRad;
  const float travel = 26.0f * std::sin(a) - 15.0f * (1.0f - std::cos(a));
  float need = (travel + kZzPivotMarginCm + 1.5f) / 0.7071f;
  if (need < kZzPivotMinCm) need = kZzPivotMinCm;
  if (need > kZzPivotNowCm) need = kZzPivotNowCm;
  return need;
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
    case ZigPhase::Done: return "DONE";
  }
  return "UNKNOWN";
}
const char* zigStepName(ZigStep step) {
  switch (step) {
    case ZigStep::LaneStart: return "LANE_START";
    case ZigStep::EndAssess: return "END_ASSESS";
    case ZigStep::ShiftAssess: return "SHIFT_ASSESS";
    case ZigStep::AfterShift: return "AFTER_SHIFT";
    case ZigStep::UTurn: return "UTURN";
  }
  return "UNKNOWN";
}

void ZigzagDrive::begin(uint32_t nowUs) {
  if (initialized_) return;
  initialized_ = true;
  bootUs_ = nowUs;
  forgetSides();
  fallback_.begin(nowUs);
}

bool ZigzagDrive::motionBounded() const {
  switch (phase_) {
    case ZigPhase::Turn: return turn_.bounded();
    case ZigPhase::Recover: return nudge_.active();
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
    case ZigPhase::Recover: return nudge_.deadlineUs();
    case ZigPhase::Reverse: return motionUs_ + reversePulseUs_ + 20000u - kTurnDeadlineMarginUs;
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
    case ZigPhase::Done: return DrivePhase::WaitForPath;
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

void ZigzagDrive::forgetSides() {
  for (auto& b : side_) b[0] = b[1] = 200;
  sideForwardUs_ = 0;
  sidesSeenUs_ = 0;
}

void ZigzagDrive::ageSides(bool forward, uint32_t nowUs) {
  uint32_t dt = nowUs - laneTickUs_;
  laneTickUs_ = nowUs;
  if (!forward) return;  // standing / pivoting does not move the window
  if (dt > kZzMaxForwardStepUs) dt = kZzMaxForwardStepUs;
  laneForwardUs_ += dt;
  sidesSeenUs_ += dt;
  sideForwardUs_ += dt;
  while (sideForwardUs_ >= kZzSideBucketUs) {  // newest bucket full: shift, drop the oldest
    sideForwardUs_ -= kZzSideBucketUs;
    for (uint8_t i = kZzSideBuckets - 1; i > 0; --i) {
      side_[i][0] = side_[i - 1][0];
      side_[i][1] = side_[i - 1][1];
    }
    side_[0][0] = side_[0][1] = 200;
  }
}

void ZigzagDrive::rememberSides(float l, float c, float r, bool atLaneStart) {
  // Far from the end wall every reading is a side. Closer, only while standing at the lane start
  // and only a reading too short to be the end wall (see kZzSideNotEndWallRatio); while driving
  // toward the end wall the old rule stays (a corner seen at an angle reads short too).
  const bool far = c > kZzSideMemoryFrontCm;
  const float endWallMin =
      (atLaneStart ? kZzSideNotEndWallRatio : kZzSideNotEndWallDrivingRatio) * c;
  if ((far || l < endWallMin) && l < side_[0][0]) side_[0][0] = l;
  if ((far || r < endWallMin) && r < side_[0][1]) side_[0][1] = r;
}

void ZigzagDrive::popSides(float cm) {
  // One bucket is kZzSideBucketUs of forward driving (~10 cm). The newest bucket (the strip now
  // in front of the robot) is dropped; the slot freed at the old end stands for ground more
  // than ~60 cm behind the robot, which a pivot never reaches, so it does not limit (200).
  // (The escape is capped at kZzEscapeMaxCm < the window, so real buckets always remain.)
  const float bucketCm = kZzSideBucketUs * 1e-6f * kZzForwardCmPerS;
  popCm_ += cm;
  while (popCm_ >= bucketCm) {
    popCm_ -= bucketCm;
    for (uint8_t i = 0; i + 1 < kZzSideBuckets; ++i) {
      side_[i][0] = side_[i + 1][0];
      side_[i][1] = side_[i + 1][1];
    }
    side_[kZzSideBuckets - 1][0] = side_[kZzSideBuckets - 1][1] = 200;
    sideForwardUs_ = 0;
  }
}

void ZigzagDrive::startClosingWatch() {
  for (uint8_t i = 0; i < 2; ++i) {
    const auto& s = ranges_.sample(i == 0 ? 0 : 2);
    closePrevCm_[i] = s.cm;
    closePrevUs_[i] = s.triggeredUs;
    closeSuspect_[i] = false;
  }
}

bool ZigzagDrive::sideClosingFast() {
  bool closing = false;
  const auto& fs = ranges_.sample(1);
  const bool frontValid = fs.kind == RangeKind::Valid;
  for (uint8_t i = 0; i < 2; ++i) {
    const auto& s = ranges_.sample(i == 0 ? 0 : 2);
    if (s.triggeredUs == closePrevUs_[i]) continue;  // no new sample of this sonar yet
    const float drop = closePrevCm_[i] - s.cm;
    const bool suspect = closeSuspect_[i];
    closeSuspect_[i] = false;
    closePrevCm_[i] = s.cm;
    closePrevUs_[i] = s.triggeredUs;
    if (s.cm > kZzClosingMaxCm) continue;  // (also ends a suspect jump: it bounced back up)
    // 2026-12-17 (1): the wall straight ahead seen by this diagonal; the front stop handles it.
    // Only with a valid front reading (an invalid one is not "the wall ahead").
    if (frontValid && s.cm >= kZzClosingEndWallRatio * fs.cm) continue;
    // 2026-12-17 (2): the previous sample jumped down > kZzClosingJumpCm and this one is still
    // close: a real object, stop now.
    if (suspect) { closing = true; continue; }
    if (drop >= kZzClosingMinDropCm && s.cm - 2.0f * drop <= kZzClosingPredictCm) {
      if (drop > kZzClosingJumpCm) closeSuspect_[i] = true;  // one sample only: confirm first
      else closing = true;
    }
  }
  return closing;
}

uint8_t ZigzagDrive::sideBlockedBuckets(bool left) const {
  const int i = left ? 0 : 1;
  uint8_t n = 0;
  for (const auto& b : side_)
    if (b[i] < kZzPivotSideCm) ++n;
  return n;
}

float ZigzagDrive::sideMemory(bool left) const {
  const int i = left ? 0 : 1;
  float m = 200;
  for (const auto& b : side_)
    if (b[i] < m) m = b[i];
  return m;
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
  const float delta = angleDiffDeg(target, yaw);
  halfTurn_ = false;
  if (std::fabs(delta) > kTurnToleranceDeg) {  // even a small pivot swings the front corners
    // Room needed grows with the angle turned that way (v1.4, see pivotRoomCm).
    const float leftDeg = delta > 0 ? delta : delta + 360.0f;
    const float rightDeg = delta < 0 ? -delta : 360.0f - delta;
    const bool leftOk = l >= pivotRoomCm(leftDeg), rightOk = r >= pivotRoomCm(rightDeg);
    const bool shortLeft = delta > 0;
    bool left = shortLeft;
    halfTurn_ = std::fabs(delta) >= kZzHalfTurnDeg;
    if (halfTurn_) {
      // A half turn can go either way: toward the side with more room.
      if (leftOk && rightOk) left = l >= r;
      else if (leftOk != rightOk) left = leftOk;
    }
    // A half turn just got too close on this side: go the other way round.
    if (avoidTurnDir_ != 0 && (left ? 1 : -1) == avoidTurnDir_ && (left ? rightOk : leftOk))
      left = !left;
    if (!(left ? leftOk : rightOk)) {
      ++pivotBlocked_;
      // 2026-12-22 (user approved): the side memory of this lane had room, only the reading now
      // is short (often the end wall itself: ~1.4 x a front of 12..15 cm): back out ONE pulse
      // along the lane, then EndAssess pivots in one go. Still short after it: as below.
      if (next == ZigStep::ShiftAssess && !escaping_ && !rearBlocked_ &&
          sidesSeenUs_ >= kZzSidesUnknownUs && escapeBudgetLeft(yaw))
        return tryEscape("NO_PIVOT_ROOM", yaw, nowUs);
      // 2026-12-21 (A): at a lane end with the front blocked (e.g. set down inside a dead end,
      // side memory still empty: log 21/12 18:19 front 13, diagonals ~17): turn round in steps.
      if (next == ZigStep::ShiftAssess && ranges_.sample(1).cm < kZzFrontStartCm) {
        Decision d;
        if (tryUTurn(0, false, l, ranges_.sample(1).cm, r, yaw, nowUs, d)) return d;
      }
      // At a lane end (still facing the lane) back out first; otherwise hand over.
      return next == ZigStep::ShiftAssess ? tryEscape("NO_PIVOT_ROOM", yaw, nowUs)
                                          : handOver("NO_PIVOT_ROOM", nowUs);
    }
    if (left != shortLeft || halfTurn_) {
      // Turn the chosen way, at most 179 deg at once (TurnController takes the short way);
      // the next step (LaneStart / ShiftAssess) re-aims for the rest.
      float want = left == shortLeft ? delta : delta + (left ? 360.0f : -360.0f);
      if (want > 179.0f) want = 179.0f;
      if (want < -179.0f) want = -179.0f;
      target = norm(yaw + want);
    }
  }
  return beginTurn(target, next, yaw, rate, nowUs);
}

Decision ZigzagDrive::beginTurn(float target, ZigStep next, float yaw, float rate,
                                uint32_t nowUs) {
  turnTarget_ = target;
  step_ = next;
  motionUs_ = nowUs;
  ranges_.acknowledgeAssessment(nowUs);
  turn_.start(target, yaw, nowUs);
  phase_ = ZigPhase::Turn;
  turnPulseDir_ = turn_.direction();
  const Motion m = turn_.tick(yaw, rate, true, nowUs);
  if (!turn_.active()) return settle(next, nowUs);  // already on target
  return ranges_.decide(m, nowUs);
}

Decision ZigzagDrive::startReverse(uint32_t us, ZigStep next, uint32_t nowUs) {
  reversePulseUs_ = us;
  reverseNext_ = next;
  for (uint8_t i = 0; i < 3; ++i) revStartCm_[i] = ranges_.sample(i).cm;
  phase_ = ZigPhase::Reverse;
  return startMotion(Motion::Reverse, nowUs);
}

bool ZigzagDrive::flipSweep() {
  ++flips_;
  if (startedAtEdge_) return false;  // lane 1 ran along the far-side wall: nothing to sweep back
  if (++flipsInRegion_ >= kZzFlipsPerRegion) return false;
  flippedThisEnd_ = true;
  sweepStepping_ = false;  // (D) the steps toward the old side say nothing about the new one
  farWall_ = false;  // that wall is behind the new sweep direction
  farCliff_ = false;
  sweepHeading_ = norm(sweepHeading_ + 180.0f);
  return true;
}

Decision ZigzagDrive::backOff(ZigStep next, uint32_t nowUs) {
  // 2026-12-21 (C): the rear is blocked (a pulse did not move): no blind reverse.
  if (reverses_ >= kZzMaxReverses || rearBlocked_) return settle(next, nowUs);
  ++reverses_;
  reverseNext_ = next;
  // v1.4 (2026-11-23): stop first, reverse after the settle. Before, the reverse was issued in
  // the same tick as the aborted / failed pivot: one wheel switched from forward to backward at
  // full voltage (no PWM), a current peak of ~2 x the stall current. Floor logs 16/11 and 19/11
  // show 23 such TURN -> REVERSE switches; 19/11 also had 2 BROWNOUT resets.
  brakeReverse_ = true;
  return settle(next, nowUs);
}

bool ZigzagDrive::escapeBudgetLeft(float yaw) const {
  const float laneCm = laneForwardUs_ * 1e-6f * kZzForwardCmPerS;
  const float stepCm = kZzReverseUs * 1e-6f * kZzReverseCmPerS;
  const bool facingLane = std::fabs(angleDiffDeg(yaw, laneHeading_)) <= kZzEscapeMaxDevDeg;
  // v1.4: the budget is only known-clear floor along the heading it was driven (a lane, or the
  // free forward run that ended the reactive mode); the robot may have turned up to 45 deg to
  // the lane grid since.
  return facingLane && std::fabs(angleDiffDeg(yaw, escapeHeading_)) <= kZzEscapeMaxDevDeg &&
         escapedCm_ + stepCm <= kZzEscapeMaxCm && escapedCm_ + stepCm <= laneCm - kZzEscapeMarginCm;
}

Decision ZigzagDrive::tryEscape(const char* why, float yaw, uint32_t nowUs) {
  const float stepCm = kZzReverseUs * 1e-6f * kZzReverseCmPerS;
  if (rearBlocked_ || !escapeBudgetLeft(yaw)) return handOver(why, nowUs);
  if (!escaping_) ++escapes_;
  escaping_ = true;
  handOverWhy_ = "ESCAPE";
  escapedCm_ += stepCm;
  return startReverse(kZzReverseUs, ZigStep::EndAssess, nowUs);
}

Decision ZigzagDrive::turnTrouble(const char* why, float yaw, uint32_t nowUs) {
  ++turnTroubles_;
  handOverWhy_ = why;  // shown in the ZZ line even when no hand-over follows
  const bool sweepTurn = step_ == ZigStep::ShiftAssess;
  // 2026-12-15: the pivot out of a dead end got too close and the escape budget allows more:
  // stop, then EndAssess backs out further (one budgeted pulse per try, so this ends). A
  // TURN_FAILED (no rotation: friction, see the 15/12 log) keeps the old handling.
  if (escaping_ && sweepTurn && std::strcmp(why, "TURN_TOO_CLOSE") == 0 && escapeBudgetLeft(yaw))
    return settle(ZigStep::EndAssess, nowUs);
  // 2026-12-21 (A): a sweep pivot at a lane end with the front blocked got too close: turn round
  // in steps the SAME way (kZzUTurnStepDeg). The flip that was here pivoted the other way from
  // the angled position: log 21/12, 4 times, cut at 12..26 deg with the diagonal at 2.0..4.6 cm
  // (reversing at an angle had moved the robot 6..8 cm toward that side).
  if (sweepTurn && std::strcmp(why, "TURN_TOO_CLOSE") == 0 && laneEndCm_[1] < kZzFrontStartCm) {
    const float off = angleDiffDeg(yaw, laneHeading_);
    const int8_t dir = std::fabs(off) > kTurnToleranceDeg ? (off > 0 ? 1 : -1)
                                                          : (turnPulseDir_ > 0 ? 1 : -1);
    Decision d;
    if (tryUTurn(dir, true, ranges_.sample(0).cm, ranges_.sample(1).cm, ranges_.sample(2).cm,
                 yaw, nowUs, d))
      return d;
    // No U-turn and the other side is narrow too: no flip from this angled position (its room
    // check reads past the wall); the reactive mode takes over (dead end remembered).
    if (sideEstimateCm(dir < 0) < kZzPivotSideCm) return handOver(why, nowUs);
  }
  if (sweepTurn && !flippedThisEnd_) {
    // Could not turn toward this sweep side: try the other side (pivot the other way).
    if (!flipSweep()) return regionDone(nowUs);
    return backOff(ZigStep::EndAssess, nowUs);
  }
  if (reverses_ < kZzMaxReverses) return backOff(sweepTurn ? ZigStep::EndAssess : step_, nowUs);
  return handOver(why, nowUs);
}

Decision ZigzagDrive::handOver(const char* why, uint32_t nowUs, uint32_t minUs) {
  handOverWhy_ = why;
  exploring_ = std::strcmp(why, "REGION_DONE") == 0;
  stallBackOff_ = false;
  brakeReverse_ = false;
  fallbackMinUs_ = minUs;
  flipsInRegion_ = 0;
  startedAtEdge_ = false;
  farWall_ = false;
  farCliff_ = false;
  cliffAhead_ = false;
  avoidTurnDir_ = 0;
  escaping_ = false;
  escapedCm_ = popCm_ = 0;
  uturnsSinceShift_ = 0;
  ++fallbacks_;
  phase_ = ZigPhase::Fallback;
  fallbackUs_ = nowUs;
  fallbackForward_ = false;
  // 2026-12-15: a dead end (no room to pivot, escape budget used up): the reactive mode starts
  // with a straight reverse pulse instead of pivoting at the limit (log 12/12 16:00: ~35
  // pivots and ~6 reverses in ~50 s). Its own reverse rate limit still applies afterwards.
  // 2026-12-21: it backs straight out (BootDrive::resumeDeadEnd, kDeadEndMaxPulses) and the
  // lanes do not restart toward this heading (kZzDeadEndAvoidDeg).
  // 2026-12-21 (B): the dead-end heading is remembered for EVERY hand-over made in a dead end
  // (front < kZzFrontStartCm, both diagonals < kZzPivotSideCm) and for a U-turn given up (its
  // lane heading). Log 21/12 21:24 38.4 s: after a TURN_TOO_CLOSE hand-over the next lane drove
  // into the dead end again (front 42.8 -> 15.2 cm). The straight back-out only starts with the
  // front blocked and the robot within kZzEscapeMaxDevDeg of the grid (backing at an angle
  // would swing the blind rear into a side wall).
  const float hl = ranges_.sample(0).cm, hc = ranges_.sample(1).cm, hr = ranges_.sample(2).cm;
  const bool frontBlocked = hc < kZzFrontStartCm;
  const bool inDeadEnd = frontBlocked && hl < kZzPivotSideCm && hr < kZzPivotSideCm;
  bool deadEnd = false;
  // 2026-12-22 review (B, user approved): the dead end's heading, not the way the robot happens to
  // stand. Floor log 21/12 21:24 (41.4 s) and 22/12 (39.2 s): SWEEP_BLOCKED after the ~90 deg sweep
  // pivot (yaw -92.5 / 87.1, lane 0): that yaw was taken as the way into the dead end, so the
  // reactive mode backed SIDEWAYS toward the passage wall for ~12 s, or turned back in (87 -> 76
  // deg). Known already (kept until a lane starts) -> that one; at a lane end that was blocked
  // ahead -> the lane heading; else the nearest grid heading (the walls).
  const float off = angleDiffDeg(yaw_, laneHeading_);
  const bool laneEndBlocked = (step_ == ZigStep::ShiftAssess || step_ == ZigStep::EndAssess) &&
                              laneEndCm_[1] < kZzFrontStartCm;
  float heading = deadEndKnown_ ? deadEndHeading_
                  : laneEndBlocked
                      ? laneHeading_
                      : norm(h0_ + 90.0f * std::round(angleDiffDeg(yaw_, h0_) / 90.0f));
  // Turned well away from a blocked lane end and blocked there too: keep turning the same way.
  const bool lockTurn = !uturn_ && laneEndBlocked && std::fabs(off) >= kZzDeadEndAvoidDeg &&
                        (std::strcmp(why, "SWEEP_BLOCKED") == 0 ||
                         std::strcmp(why, "NO_PIVOT_ROOM") == 0);
  if (uturn_) {
    deadEnd = true;
    heading = uturnGrid_;
  } else if (lockTurn) {
    deadEnd = true;
    heading = laneHeading_;
  } else if (frontBlocked && (std::strcmp(why, "NO_PIVOT_ROOM") == 0 || inDeadEnd)) {
    deadEnd = true;
  }
  const bool backOut = deadEnd && frontBlocked && (uturn_ || std::strcmp(why, "NO_PIVOT_ROOM") == 0);
  uturn_ = false;
  sweepStepping_ = false;
  if (deadEnd) {
    deadEndKnown_ = true;
    deadEndHeading_ = heading;
  }
  // Backing straight out is only along the dead end (its heading), never across the passage.
  if (backOut && std::fabs(angleDiffDeg(yaw_, heading)) <= kZzEscapeMaxDevDeg) {
    fallback_.resumeDeadEnd(nowUs);
  } else {
    fallback_.resume(nowUs);
  }
  if (deadEnd) fallback_.setDeadEndEntry(heading);
  if (lockTurn) fallback_.setTurnLock(off > 0 ? Motion::TurnLeft : Motion::TurnRight, heading);
  // 2026-12-21 (C): the reactive mode does not try the blocked rear again at once either.
  if (rearBlocked_) fallback_.setRearBlocked(nowUs);
  return stop(StopReason::Settling);
}

float ZigzagDrive::uturnProgress(float yaw) const {
  float p = angleDiffDeg(yaw, uturnGrid_) * static_cast<float>(uturnDir_);
  if (p < -90.0f) p += 360.0f;  // just past 180 deg
  return p;
}

float ZigzagDrive::sideEstimateCm(bool left) const {
  const float m = sideMemory(left);
  return m < 200.0f ? m : laneEndCm_[left ? 0 : 2];
}

bool ZigzagDrive::tryUTurn(int8_t dir, bool settleFirst, float l, float c, float r, float yaw,
                           uint32_t nowUs, Decision& out) {
  if (uturnsSinceShift_ >= kZzUTurnMaxRepeat) return false;
  // Direction from the side estimates only when facing the lane (the dead end).
  if (dir == 0 && std::fabs(angleDiffDeg(yaw, laneHeading_)) > kZzAimDeg + kTurnToleranceDeg)
    return false;
  const float estL = sideEstimateCm(true), estR = sideEstimateCm(false);
  if (dir == 0) dir = estL >= estR ? 1 : -1;
  const float estO = dir > 0 ? estR : estL;
  // Rear corners: swing kZzUTurnRearCm beyond the far side (only checked here, 22/12 A).
  const float budget = estO * 0.7071f - 1.5f - kZzUTurnRearCm - kZzUTurnRearMarginCm;
  if (budget < 0.0f) return false;
  uturnGrid_ = laneHeading_;
  uturnDir_ = dir;
  const float p = uturnProgress(yaw);
  if (p < -(kZzAimDeg + kTurnToleranceDeg)) return false;  // turned the other way
  // First step from the lane heading: the front corner needs room on the turning side (side
  // memory, or the reading standing at the lane end when the memory is empty).
  if (p < kZzUTurnStepDeg * 0.5f && sideEstimateCm(dir > 0) < pivotRoomCm(kZzUTurnFirstDeg))
    return false;
  uturn_ = true;
  uturnWhy_ = "";
  uturnReverses_ = uturnSteps_ = 0;
  sweepStepping_ = false;
  ++uturns_;
  ++uturnsSinceShift_;
  handOverWhy_ = "UTURN";
  escaping_ = false;
  escapedCm_ = popCm_ = 0;
  brakeReverse_ = false;
  avoidTurnDir_ = 0;
  out = settleFirst ? settle(ZigStep::UTurn, nowUs) : decideUTurn(l, c, r, yaw, nowUs);
  return true;
}

Decision ZigzagDrive::decideUTurn(float l, float c, float r, float yaw, uint32_t nowUs) {
  if (!uturn_) return settle(ZigStep::LaneStart, nowUs);
  const float p = uturnProgress(yaw);
  const bool left = uturnDir_ > 0;
  const float turnSide = left ? l : r, otherSide = left ? r : l;
  const float need = p < kZzUTurnStepDeg * 0.5f ? kZzPivotMinCm : kZzUTurnSideCm;
  const bool stepOk = turnSide >= need && c >= kZzUTurnFrontCm && otherSide >= kZzUTurnFrontCm;
  // Done: turned >= kZzUTurnDoneDeg with room ahead. Below ~173 deg one more step to 180 if it
  // has room, so the lane start does not need a larger aim pivot (checked like any pivot).
  if (p >= kZzUTurnDoneDeg && c >= kZzFrontStartCm &&
      (p >= 180.0f - kZzAimDeg - kTurnToleranceDeg || !stepOk))
    return uturnDone(yaw, nowUs);
  if (p >= 180.0f - kTurnToleranceDeg - 1.0f) return uturnGiveUp("UTURN_BLOCKED", yaw, nowUs);
  if (++uturnSteps_ > kZzUTurnMaxSteps) return uturnGiveUp("UTURN_STEPS", yaw, nowUs);
  if (stepOk) {
    // Next absolute target (lane heading + 15, 30, ... 180), always more than the tolerance away.
    float next = kZzUTurnStepDeg *
                 (std::floor((p + kTurnToleranceDeg + 1.0f) / kZzUTurnStepDeg) + 1.0f);
    if (next > 180.0f) next = 180.0f;
    return beginTurn(norm(uturnGrid_ + static_cast<float>(uturnDir_) * next), ZigStep::UTurn, yaw,
                     0, nowUs);
  }
  // No room for the next step: one short blind reverse pulse at this angle (moves the axle away
  // from the turning-side wall), then the next step the same way, as done by hand (22/12 A:
  // up to kZzUTurnMaxReverses, no sideways budget any more).
  if (rearBlocked_ || uturnReverses_ >= kZzUTurnMaxReverses || p > kZzUTurnMaxReverseDeg)
    return uturnGiveUp("UTURN_BLOCKED", yaw, nowUs);
  ++uturnReverses_;
  return startReverse(kZzUTurnReverseUs, ZigStep::UTurn, nowUs);
}

Decision ZigzagDrive::sweepStep(float l, float c, float r, float yaw, uint32_t nowUs) {
  const float delta = angleDiffDeg(sweepHeading_, yaw);
  const bool left = delta > 0;
  const float turnSide = left ? l : r, otherSide = left ? r : l;
  const bool first = !sweepStepping_;
  // First step from the lane heading: room for 15 deg + 5 deg overshoot (as the U-turn's first
  // step; the side memory was checked against kZzPivotSideCm before). Later steps: the U-turn
  // step rule (kZzUTurnSideCm on the turning side, kZzUTurnFrontCm ahead and on the other side).
  const bool ok = turnSide >= (first ? pivotRoomCm(kZzUTurnFirstDeg) : kZzUTurnSideCm) &&
                  c >= kZzUTurnFrontCm && otherSide >= kZzUTurnFrontCm;
  if (!ok) {
    if (first) return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);  // old checks
    step_ = ZigStep::ShiftAssess;
    return turnTrouble("TURN_TOO_CLOSE", yaw, nowUs);  // -> U-turn the same way (reverse, go on)
  }
  if (first) sweepSteps_ = 0;
  if (++sweepSteps_ > kZzSweepMaxSteps) {
    step_ = ZigStep::ShiftAssess;
    return turnTrouble("TURN_FAILED", yaw, nowUs);
  }
  sweepStepping_ = true;
  const float target = std::fabs(delta) <= kZzUTurnStepDeg + kTurnToleranceDeg
                           ? sweepHeading_
                           : norm(yaw + (left ? kZzUTurnStepDeg : -kZzUTurnStepDeg));
  motionUs_ = nowUs;
  return beginTurn(target, ZigStep::ShiftAssess, yaw, 0, nowUs);
}

Decision ZigzagDrive::uturnGiveUp(const char* why, float, uint32_t nowUs) {
  // 2026-12-22 (B, user approved): no U-turn the other way (UTURN_FLIP, 21/12 E) and no turn
  // back to the dead-end heading any more. Floor log 22/12 00:29..00:37: 6 flips at 42..73 deg,
  // none got out; each swung the front corners back across the dead end (left corner down to
  // 3.9 cm at 00:37:16) and the reactive mode then wiggled between -43 and +40 deg (00:31:49,
  // 76..97 s). The user gets out by turning on the SAME way. Hand over as it stands; the
  // reactive mode keeps turning that way (BootDrive::setTurnLock).
  return uturnHandOver(why, nowUs);
}

Decision ZigzagDrive::uturnHandOver(const char* why, uint32_t nowUs) {
  uturnWhy_ = why;
  const Motion dir = uturnDir_ > 0 ? Motion::TurnLeft : Motion::TurnRight;
  const float grid = uturnGrid_;  // handOver clears the U-turn state
  const Decision d = handOver(why, nowUs);
  fallback_.setTurnLock(dir, grid);
  return d;
}

Decision ZigzagDrive::uturnDone(float, uint32_t nowUs) {
  ++uturnsDone_;
  uturn_ = false;
  handOverWhy_ = "UTURN_DONE";
  deadEndKnown_ = true;  // a hand-over before the next lane starts still avoids the dead end
  deadEndHeading_ = uturnGrid_;
  laneHeading_ = norm(uturnGrid_ + 180.0f);
  const float rel = std::fabs(angleDiffDeg(sweepHeading_, laneHeading_));
  if (rel < 45.0f || rel > 135.0f) sweepHeading_ = norm(laneHeading_ - 90.0f);
  ++lanes_;
  forgetSides();
  laneForwardUs_ = 0;  // behind the robot is the dead end: nothing to back out along
  escapeHeading_ = laneHeading_;
  reverses_ = blockedStarts_ = 0;
  flippedThisEnd_ = false;
  avoidTurnDir_ = 0;
  escaping_ = false;
  escapedCm_ = popCm_ = 0;
  farWall_ = farCliff_ = cliffAhead_ = false;
  for (auto& v : laneEndCm_) v = 200;
  return settle(ZigStep::LaneStart, nowUs);
}

Decision ZigzagDrive::regionDone(uint32_t nowUs) {
  if (startedAtEdge_) return finish("EDGE_DONE");
  if (regions_ >= kZzDoneRegions) return finish("REGION_DONE");
  return handOver("REGION_DONE", nowUs, kZzExploreUs);  // wander to another region
}

void ZigzagDrive::onCliff(uint32_t nowUs, uint32_t backedUs) {
  if (!initialized_) begin(nowUs);
  ++cliffs_;
  switch (phase_) {
    case ZigPhase::Boot:
    case ZigPhase::Done:
    case ZigPhase::FaultHeld:
      return;
    case ZigPhase::Fallback:
    case ZigPhase::ReactiveOnly:
      handOverWhy_ = "CLIFF";
      fallbackForward_ = false;
      fallback_.onCliff(nowUs);
      return;
    default:
      break;
  }
  handOverWhy_ = "CLIFF";
  if (turn_.active()) turn_.abort();
  stallBaseCm_ = -1;
  stallUs_ = 0;
  stallForward_ = false;
  stallBackOff_ = false;
  brakeReverse_ = false;
  realignPending_ = false;
  uturn_ = false;  // (a U-turn never drives forward; only for safety)
  rearCheck_ = false;
  const bool shift = phase_ == ZigPhase::Shift ||
                     ((phase_ == ZigPhase::Settle || phase_ == ZigPhase::Recover) &&
                      (phase_ == ZigPhase::Settle ? step_ : afterRecover_) == ZigStep::AfterShift);
  // The back-off went back along the lane: less known floor left behind for an escape.
  const uint32_t back = static_cast<uint32_t>(static_cast<float>(backedUs) * kZzReverseCmPerS /
                                              kCliffForwardCmPerS);
  laneForwardUs_ = laneForwardUs_ > back ? laneForwardUs_ - back : 0;
  const ZigStep next = shift ? ZigStep::AfterShift : ZigStep::EndAssess;
  if (shift) cliffAhead_ = true;
  // Side memory is kept: it only makes the pivot-room checks stricter.
  if (phase_ == ZigPhase::Recover) {
    afterRecover_ = next;  // the sonar recovery goes on; the lane end follows it
    return;
  }
  settle(next, nowUs);
}

void ZigzagDrive::pause(uint32_t) {
  if (turn_.active()) turn_.abort();
  runTicked_ = false;  // the paused time is not run time
}

void ZigzagDrive::resume(uint32_t nowUs) {
  runTicked_ = false;
  stallBaseCm_ = -1;
  stallUs_ = 0;
  stallForward_ = false;
  rearCheck_ = false;  // an interrupted pulse says nothing about the rear
  switch (phase_) {
    case ZigPhase::Lane: settle(ZigStep::LaneStart, nowUs); return;
    case ZigPhase::Shift: settle(ZigStep::AfterShift, nowUs); return;
    case ZigPhase::Reverse:
      brakeReverse_ = false;
      settle(reverseNext_ == ZigStep::UTurn ? ZigStep::UTurn : ZigStep::EndAssess, nowUs);
      return;
    case ZigPhase::Turn:
    case ZigPhase::Settle: settle(step_, nowUs); return;
    case ZigPhase::Fallback:
      fallbackForward_ = false;
      // 2026-12-21: a pause does not end a dead-end back-out (no forward drive back in).
      if (fallback_.backingOut()) fallback_.resumeDeadEnd(nowUs);
      else fallback_.resume(nowUs);
      return;
    case ZigPhase::ReactiveOnly:
      if (fallback_.backingOut()) fallback_.resumeDeadEnd(nowUs);
      else fallback_.resume(nowUs);
      return;
    default: return;  // Boot, Recover, Done, FaultHeld go on as they were
  }
}

void ZigzagDrive::clearFault(uint32_t nowUs) {
  if (phase_ != ZigPhase::FaultHeld) return;
  fallback_.clearFloorHold(nowUs);
  finish("UNLOCKED");
}

bool ZigzagDrive::restart(uint32_t nowUs, float yaw, ImuStatus imu) {
  if (!initialized_) begin(nowUs);
  if (phase_ == ZigPhase::FaultHeld) return false;
  if (phase_ == ZigPhase::Done && std::strcmp(handOverWhy_, "BROWNOUT") == 0) return false;
  runUs_ = 0;
  runTicked_ = false;
  if (phase_ == ZigPhase::Boot) return true;  // the boot hold / MPU calibration goes on
  if (turn_.active()) turn_.abort();
  handOverWhy_ = "";
  stallBackOff_ = brakeReverse_ = realignPending_ = recoverPending_ = false;
  stallBaseCm_ = -1;
  stallUs_ = 0;
  stalls_ = 0;
  flippedThisEnd_ = false;
  flipsInRegion_ = 0;
  regions_ = 1;
  exploring_ = false;
  startedAtEdge_ = farWall_ = farCliff_ = cliffAhead_ = false;
  escaping_ = false;
  escapedCm_ = popCm_ = 0;
  avoidTurnDir_ = 0;
  reverses_ = blockedStarts_ = 0;
  laneForwardUs_ = 0;  // the floor behind is unknown after driving by hand
  deadEndKnown_ = false;
  uturn_ = false;
  uturnsSinceShift_ = 0;
  rearBlocked_ = rearCheck_ = false;
  rearNoMove_ = 0;
  sweepStepping_ = false;
  for (auto& v : laneEndCm_) v = 200;
  if (imu == ImuStatus::Calibrating) {  // 2026-12-22 (C): stand still until the MPU is ready
    phase_ = ZigPhase::Boot;
    lanes_ = 0;
    fallback_.startFresh(nowUs);  // (BOOT may end in the reactive mode)
    return true;
  }
  if (reactiveChosen_ || imu != ImuStatus::Ready) {
    handOverWhy_ = reactiveChosen_ ? "AVOID_MODE" : "NO_IMU";
    lanes_ = 0;
    phase_ = ZigPhase::ReactiveOnly;
    if (reactiveChosen_) fallback_.startFresh(nowUs);
    else fallback_.resume(nowUs);
    return true;
  }
  ranges_.requireReady(nowUs);
  h0_ = norm(yaw);
  laneHeading_ = h0_;
  sweepHeading_ = norm(h0_ - 90.0f);
  escapeHeading_ = h0_;
  lanes_ = 1;
  forgetSides();
  settle(ZigStep::LaneStart, nowUs);
  return true;
}

void ZigzagDrive::hold(const char* why) {
  if (phase_ == ZigPhase::FaultHeld) return;
  finish(why);
}

Decision ZigzagDrive::finish(const char* why) {
  if (turn_.active()) turn_.abort();
  handOverWhy_ = why;
  phase_ = ZigPhase::Done;
  return stop(StopReason::NavigationWait);
}

Decision ZigzagDrive::tick(bool irFault, uint32_t nowUs, ImuStatus imu, float yaw, float rate) {
  if (!initialized_) begin(nowUs);
  // Run clock: planner time only (a long gap = paused by the phone, counted as one loop).
  if (runTicked_) {
    uint32_t dt = nowUs - runTickUs_;
    if (dt > kZzMaxForwardStepUs) dt = kZzMaxForwardStepUs;
    runUs_ += dt;
  }
  runTicked_ = true;
  runTickUs_ = nowUs;
  // Run time limit (an IR fault keeps its priority: plan() latches FAULT_HELD).
  if (!irFault && phase_ != ZigPhase::FaultHeld && phase_ != ZigPhase::Done && maxRunUs_ != 0 &&
      runUs_ >= maxRunUs_)
    return finish("TIME_LIMIT");
  return watchStall(plan(irFault, nowUs, imu, yaw, rate), nowUs);
}

Decision ZigzagDrive::watchStall(Decision d, uint32_t nowUs) {
  const bool wasForward = stallForward_;
  uint32_t dt = nowUs - stallTickUs_;
  stallTickUs_ = nowUs;
  stallForward_ = false;
  if (phase_ == ZigPhase::Boot || phase_ == ZigPhase::Done || phase_ == ZigPhase::FaultHeld ||
      (d.motion != Motion::Forward && d.motion != Motion::Stop)) {
    stallBaseCm_ = -1;  // a pivot / reverse changes what the front sonar looks at
    stallUs_ = 0;
    return d;
  }
  if (d.motion != Motion::Forward) return d;  // standing: the window just pauses
  stallForward_ = true;
  const float c = ranges_.sample(1).cm;
  if (c > kZzStallMaxFrontCm) {
    stallBaseCm_ = -1;
    stallUs_ = 0;
    return d;
  }
  if (stallBaseCm_ < 0 || std::fabs(c - stallBaseCm_) >= kZzStallProgressCm) {
    if (stallBaseCm_ >= 0) {  // real progress: enough of it and the robot is clearly free
      stallProgressCm_ += std::fabs(c - stallBaseCm_);
      if (stallProgressCm_ >= kZzStallResetCm) { stalls_ = 0; stallProgressCm_ = 0; }
    }
    stallBaseCm_ = c;  // moved (or first reading in the band): measure from here
    stallUs_ = 0;
    return d;
  }
  if (!wasForward) dt = 0;
  if (dt > kZzMaxForwardStepUs) dt = kZzMaxForwardStepUs;
  stallUs_ += dt;
  if (stallUs_ < kZzStallUs) return d;
  // Stuck.
  stallBaseCm_ = -1;
  stallUs_ = 0;
  stallForward_ = false;
  ++stallsTotal_;
  stallProgressCm_ = 0;
  handOverWhy_ = "NO_MOTION";
  if (++stalls_ >= kZzMaxStalls) return finish("NO_MOTION");
  if (phase_ == ZigPhase::Lane) {
    stallBackOff_ = true;  // stop first, then back off one pulse and start the lane again
    return settle(ZigStep::LaneStart, nowUs);
  }
  if (phase_ == ZigPhase::Shift) return settle(ZigStep::AfterShift, nowUs);
  // Reactive mode (2026-12-15): stop, settle, then one bounded reverse pulse before it plans
  // on (it used to just plan on and drive forward into the same spot again).
  if (phase_ == ZigPhase::Fallback || phase_ == ZigPhase::ReactiveOnly)
    fallback_.resumeReversing(nowUs);
  return stop(StopReason::Settling);
}

Decision ZigzagDrive::plan(bool irFault, uint32_t nowUs, ImuStatus imu, float yaw, float rate) {
  const bool imuOk = imu == ImuStatus::Ready;
  yaw_ = yaw;  // heading of a NO_PIVOT_ROOM hand-over (kZzDeadEndAvoidDeg)
  // 2026-12-21 (B): the reactive mode ends a dead-end episode only after turning >= 90 deg.
  fallback_.setYaw(yaw, imuOk);
  if (phase_ == ZigPhase::FaultHeld || irFault) {
    if (turn_.active()) turn_.abort();
    phase_ = ZigPhase::FaultHeld;
    fallback_.tick(true, nowUs);  // keep the reactive planner latched too
    return stop(StopReason::NoFloorOrIrSignalLost);
  }
  // Swept: motors stay stopped until reset (the IR check above still latches FAULT_HELD).
  if (phase_ == ZigPhase::Done) return stop(StopReason::NavigationWait);
  if (phase_ == ZigPhase::Boot) {
    if (nowUs - bootUs_ < kZzBootHoldUs) return stop(StopReason::BootWait);
    // MPU recalibrating after a failed attempt: keep standing still, do not drive reactively.
    if (imu == ImuStatus::Calibrating) return stop(StopReason::BootWait);
    if (reactiveChosen_ || !imuOk) {
      handOverWhy_ = reactiveChosen_ ? "AVOID_MODE" : "NO_IMU";
      lanes_ = 0;
      phase_ = ZigPhase::ReactiveOnly;
      return fallback_.tick(false, nowUs);  // plain autonomy-v4
    }
    ranges_.requireReady(nowUs);
    h0_ = norm(yaw);
    laneHeading_ = h0_;
    sweepHeading_ = norm(h0_ - 90.0f);
    lanes_ = 1;
    forgetSides();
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
    const float fc = ranges_.sample(1).cm;
    if (d.motion == Motion::Forward) {
      if (!fallbackForward_) {
        fallbackForward_ = true;
        forwardSinceUs_ = nowUs;
        fallbackBaseCm_ = fc;
        fallbackMoved_ = false;
      }
      // 2026-12-15: "freed" needs real motion. Dead-end log 12/12 16:00: twice the reactive
      // mode drove "forward" 1.5 s while the front read 36.9 / 37.5 cm the whole time (not
      // moving), was taken as freed and a new lane started into the same pocket. Same rule as
      // NO_MOTION: the front changes kZzStallProgressCm, or reads beyond kZzStallMaxFrontCm
      // (too far to judge). A stuck run is caught by watchStall after kZzStallUs instead.
      if (fc > kZzStallMaxFrontCm || std::fabs(fc - fallbackBaseCm_) >= kZzStallProgressCm)
        fallbackMoved_ = true;
    } else {
      fallbackForward_ = false;
    }
    const bool freed = fallbackForward_ && fallbackMoved_ && nowUs - fallbackUs_ >= fallbackMinUs_ &&
                       nowUs - forwardSinceUs_ >= kZzFallbackForwardUs;
    // Only leave between motions (BootDrive bounded segments are never cut short).
    const bool timedOut = nowUs - fallbackUs_ >= kZzFallbackMaxUs && d.motion == Motion::Stop &&
                          !fallback_.backingOut();
    if (freed || timedOut) {
      // Back to lanes on the nearest grid heading of the original frame (walls stay parallel).
      const float k = std::round(angleDiffDeg(yaw, h0_) / 90.0f);
      laneHeading_ = norm(h0_ + 90.0f * k);
      // 2026-12-21: not back into the dead end that caused the hand-over: turn round first
      // (LaneStart checks the pivot room; none = a new NO_PIVOT_ROOM hand-over, backing on).
      if (deadEndKnown_ &&
          std::fabs(angleDiffDeg(laneHeading_, deadEndHeading_)) < kZzDeadEndAvoidDeg)
        laneHeading_ = norm(laneHeading_ + 180.0f);
      const float rel = std::fabs(angleDiffDeg(sweepHeading_, laneHeading_));
      if (rel < 45.0f || rel > 135.0f) sweepHeading_ = norm(laneHeading_ - 90.0f);
      ++lanes_;
      if (exploring_) ++regions_;  // a stuck hand-over is the same region (see kZzDoneRegions)
      exploring_ = false;
      blockedStarts_ = 0;
      forgetSides();
      // Escape budget (see kZzEscapeMaxCm): the free forward run that ended the reactive mode
      // is known-clear floor behind the robot; after a time-out nothing is.
      laneForwardUs_ = freed ? nowUs - forwardSinceUs_ : 0;
      escapeHeading_ = yaw;  // that run went straight ahead along the current heading (v1.4)
      return settle(ZigStep::LaneStart, nowUs);
    }
    return d;
  }

  // Sonar health: never move on unconfirmed ranges (same rules as BootDrive).
  ranges_.poll(nowUs);
  nudge_.observe(ranges_);  // last real distance of each sonar (for NUDGE)
  if (ranges_.health() != RangeHealth::Ready) {
    if (phase_ != ZigPhase::Recover) {
      // An interrupted turn is redone by the next step (LaneStart / ShiftAssess re-aim first).
      afterRecover_ = phase_ == ZigPhase::Lane ? ZigStep::LaneStart
                    : phase_ == ZigPhase::Shift ? ZigStep::AfterShift
                    : phase_ == ZigPhase::Reverse
                        ? (reverseNext_ == ZigStep::UTurn ? ZigStep::UTurn : ZigStep::EndAssess)
                        : step_;
      rearCheck_ = false;  // an interrupted pulse says nothing about the rear
      if (turn_.active()) turn_.abort();
      phase_ = ZigPhase::Recover;
      recoverPending_ = false;
      brakeReverse_ = false;  // a pending reverse is re-decided after the recovery
      nudge_.startRecovery(nowUs);
    }
    {
      const Decision n = nudge_.tick(ranges_, nowUs);
      if (n.motion != Motion::Stop) {
        handOverWhy_ = "NUDGE";
        return n;
      }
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
    realignPending_ = false;  // the side memory is kept: same lane, same walls
    return settle(afterRecover_, nowUs);
  }

  const float l = ranges_.sample(0).cm, c = ranges_.sample(1).cm, r = ranges_.sample(2).cm;
  switch (phase_) {
    case ZigPhase::Lane: {
      ageSides(laneForward_, nowUs);
      laneForward_ = false;
      rememberSides(l, c, r);
      if (c <= kZzFrontStopCm || l <= kZzSideStopCm || r <= kZzSideStopCm) {
        if (c <= kZzFrontStopCm) stalls_ = 0;  // the lane reached its end: the robot does move
        return settle(ZigStep::EndAssess, nowUs);
      }
      if (sideClosingFast()) {  // an object coming in fast at a front corner (v1.1)
        ++closingStops_;
        handOverWhy_ = "SIDE_CLOSING";
        return settle(ZigStep::EndAssess, nowUs);
      }
      const float dev = angleDiffDeg(yaw, laneHeading_);
      if (std::fabs(dev) > kZzRealignDeg) {
        // Stop, re-aim exactly at the lane heading, continue the same lane (memory kept).
        ++realigns_;
        turnTarget_ = laneHeading_;
        phase_ = ZigPhase::Settle;
        step_ = ZigStep::LaneStart;
        settleUs_ = nowUs;
        realignPending_ = true;
        return stop(StopReason::Settling);
      }
      const Decision d = ranges_.decide(Motion::Forward, nowUs);
      laneForward_ = d.motion == Motion::Forward;
      return d;
    }
    case ZigPhase::Shift: {
      if (c <= kZzFrontStopCm || l <= kZzShiftSideStopCm || r <= kZzShiftSideStopCm ||
          nowUs - motionUs_ >= kZzShiftUs)
        return settle(ZigStep::AfterShift, nowUs);
      if (sideClosingFast()) {  // v1.4: same fast-closing stop as in a lane
        ++closingStops_;
        handOverWhy_ = "SIDE_CLOSING";
        return settle(ZigStep::AfterShift, nowUs);
      }
      return ranges_.decide(Motion::Forward, nowUs);
    }
    case ZigPhase::Reverse: {
      if (nowUs - motionUs_ >= reversePulseUs_ - 2000u) {
        if (escaping_) popSides(reversePulseUs_ * 1e-6f * kZzReverseCmPerS);
        // the next decision checks that it moved (C); short pulses are not judged (B)
        rearCheck_ = reversePulseUs_ >= kZzRearMinPulseUs;
        return settle(reverseNext_, nowUs);
      }
      return ranges_.decide(Motion::Reverse, nowUs);
    }
    case ZigPhase::Turn: {
      // Sonars sampled after the turn started; anything nearly touching: hand over.
      const auto after = [&](uint8_t ch) {
        return static_cast<int32_t>(ranges_.sample(ch).triggeredUs - motionUs_) >= 0;
      };
      const uint8_t turnSide = turn_.direction() > 0 ? 0 : 2;
      // 2026-12-21 (A): a U-turn step was checked before it started (kZzUTurnSideCm): only the
      // nearly-touching limit applies during it; the turn back after giving up is a normal pivot.
      const bool uturnTurn = step_ == ZigStep::UTurn && uturn_;
      const bool uturnStep = uturnTurn;
      // (D) a sweep step was checked before it started the same way.
      const bool sweepStepTurn = step_ == ZigStep::ShiftAssess && sweepStepping_;
      for (uint8_t ch = 0; ch < 3; ++ch) {
        const float limit =
            ch == turnSide && !uturnStep && !sweepStepTurn ? kZzPivotAbortCm : kZzTurnAbortCm;
        if (after(ch) && ranges_.sample(ch).cm <= limit) {
          if (sweepStepTurn) {
            turn_.abort();
            return settle(ZigStep::ShiftAssess, nowUs);  // the next step check decides
          }
          if (uturnTurn) {
            turn_.abort();
            return settle(ZigStep::UTurn, nowUs);  // stop; the next check reverses or gives up
          }
          // A half turn too close on its turning side: the retry goes the other way round.
          if (ch == turnSide && halfTurn_) avoidTurnDir_ = turn_.direction();
          turn_.abort();
          return turnTrouble("TURN_TOO_CLOSE", yaw, nowUs);
        }
      }
      const Motion m = turn_.tick(yaw, rate, true, nowUs);
      if (turn_.state() == TurnState::Failed) {
        if (uturnTurn) return uturnHandOver("TURN_FAILED", nowUs);
        return turnTrouble("TURN_FAILED", yaw, nowUs);
      }
      if (!turn_.active()) return settle(step_, nowUs);
      if (m != Motion::Stop && turn_.direction() != turnPulseDir_) {
        // v1.4: a correction / retry pulse the OTHER way: that side was never checked.
        const float side = turn_.direction() > 0 ? l : r;
        if (side < pivotRoomCm(angleDiffDeg(turnTarget_, yaw))) {
          turn_.abort();  // keep the heading reached; the next step re-aims if it must
          return settle(step_, nowUs);
        }
        turnPulseDir_ = turn_.direction();
      }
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
  // 2026-12-21 (C): did the last reverse pulse move the robot? (fresh sweep after the settle)
  if (rearCheck_) {
    rearCheck_ = false;
    // (B) readings under kZzRearMinCm are not used; no usable channel = not judged.
    const float now[3] = {l, c, r};
    uint8_t judged = 0;
    bool moved = false;
    for (uint8_t i = 0; i < 3; ++i) {
      if (revStartCm_[i] < kZzRearMinCm || now[i] < kZzRearMinCm) continue;
      ++judged;
      const float d = now[i] - revStartCm_[i];
      if (i == 1 ? d >= kZzRearStuckCm : std::fabs(d) >= kZzRearStuckCm) moved = true;
    }
    if (judged > 0 && moved) rearNoMove_ = 0;
    if (judged > 0 && !moved) {
      ++rearStuck_;
      if (++rearNoMove_ >= kZzRearStuckPulses) {  // (B) two judged pulses in a row
        rearNoMove_ = 0;
        rearBlocked_ = true;
        rearBlockedUs_ = nowUs;
        handOverWhy_ = "REAR_BLOCKED";
      }
    }
  }
  if (rearBlocked_ && nowUs - rearBlockedUs_ >= kZzRearRetryUs) rearBlocked_ = false;
  if (realignPending_) {
    realignPending_ = false;
    stallBackOff_ = false;
    motionUs_ = nowUs;
    return startTurn(turnTarget_, ZigStep::LaneStart, yaw, 0, nowUs);
  }
  if (brakeReverse_) {
    // v1.4: the reverse pulse decided by backOff, now that the motors have stopped.
    brakeReverse_ = false;
    if (!rearBlocked_) return startReverse(kZzReverseUs, reverseNext_, nowUs);
  }
  if (stallBackOff_) {
    // NO_MOTION in a lane: the same bounded 200 ms reverse pulse as a lane-end backup, over
    // floor the robot just drove on; then the lane start is assessed again.
    stallBackOff_ = false;
    if (!rearBlocked_) return startReverse(kZzReverseUs, ZigStep::LaneStart, nowUs);
  }
  switch (step_) {
    case ZigStep::LaneStart: {
      // Not facing the lane heading (after recovery or hand-over): turn to it first.
      if (std::fabs(angleDiffDeg(yaw, laneHeading_)) > kZzAimDeg + kTurnToleranceDeg) {
        motionUs_ = nowUs;
        return startTurn(laneHeading_, ZigStep::LaneStart, yaw, 0, nowUs);
      }
      // Standing on the lane heading: what the diagonal sonars see now is beside the lane.
      rememberSides(l, c, r, true);
      if (c >= kZzFrontStartCm && l > kZzSideStopCm && r > kZzSideStopCm) {
        blockedStarts_ = 0;
        reverses_ = 0;
        flippedThisEnd_ = false;
        avoidTurnDir_ = 0;
        escaping_ = false;
        escapedCm_ = popCm_ = 0;
        laneForwardUs_ = 0;
        escapeHeading_ = laneHeading_;
        deadEndKnown_ = false;  // a lane starts: the dead end is behind (or elsewhere)
        rearBlocked_ = false;   // driving forward: whatever was behind is left there
        rearNoMove_ = 0;
        sweepStepping_ = false;
        for (auto& v : laneEndCm_) v = 200;
        startClosingWatch();
        phase_ = ZigPhase::Lane;
        laneTickUs_ = nowUs;
        const Decision d = startMotion(Motion::Forward, nowUs);
        laneForward_ = d.motion == Motion::Forward;
        return d;
      }
      if (++blockedStarts_ > kZzMaxBlockedStarts) return handOver("LANES_BLOCKED", nowUs);
      step_ = ZigStep::EndAssess;
      return decideStep(l, c, r, yaw, nowUs);
    }
    case ZigStep::EndAssess: {
      // 2026-12-21 (A): what the robot sees standing at the lane end, facing the lane (the
      // U-turn uses it where the side memory is empty).
      if (std::fabs(angleDiffDeg(yaw, laneHeading_)) <= kZzAimDeg + kTurnToleranceDeg) {
        laneEndCm_[0] = l;
        laneEndCm_[1] = c;
        laneEndCm_[2] = r;
      }
      // (C) rear blocked: no backup; the pivot room checks below decide.
      if (c <= kZzReverseTriggerCm && !rearBlocked_) {
        if (reverses_ >= kZzMaxReverses) return handOver("TOO_CLOSE", nowUs);
        ++reverses_;
        return startReverse(kZzReverseUs, ZigStep::EndAssess, nowUs);
      }
      // Backing out of a dead end: look at what is beside the robot now (standing still, the
      // end wall reads >= ~1.04 x the front); popSides only forgot the strip left behind.
      if (escaping_) rememberSides(l, c, r, true);
      // 2026-12-15: an escape pivot was cut further than the budget allows backing at (more
      // than kZzEscapeMaxDevDeg off the lane): turn back onto the lane first (the small pivot
      // checks its own room), then the next EndAssess backs out along it.
      if (escaping_ && std::fabs(angleDiffDeg(yaw, laneHeading_)) > kZzEscapeMaxDevDeg) {
        motionUs_ = nowUs;
        return startTurn(laneHeading_, ZigStep::EndAssess, yaw, 0, nowUs);
      }
      // Room for the front corners on the side the robot turns to (see kZzPivotSideCm)?
      const bool toLeft = angleDiffDeg(sweepHeading_, yaw) > 0;
      // 2026-12-15: while backing out with budget left, ask for kZzEscapePivotSideCm (back out
      // further rather than pivot at the limit).
      const bool strict = escaping_ && escapeBudgetLeft(yaw);
      const float needCm = strict ? kZzEscapePivotSideCm : kZzPivotSideCm;
      // (Current diagonal readings are not used otherwise: at the lane end they see the end wall.)
      const auto room = [&](bool left) { return sideMemory(left) >= needCm; };
      // End of lane 1 with a wall right beside the far side of the sweep: the robot started at
      // the edge of the room, so the first blocked sweep direction means the room is swept.
      // (Not while backing out: the memory left behind is gone, not a wall. And not when the
      // sweep side is blocked too: that is a dead end / narrow pocket, not the room's edge.)
      if (lanes_ == 1 && regions_ == 1 && !escaping_ && !room(!toLeft) && room(toLeft) &&
          sideBlockedBuckets(!toLeft) >= kZzEdgeWallBuckets)  // v1.4: a long wall, not a box
        startedAtEdge_ = true;
      // The last shift ended at the far wall and that wall runs beside this lane: no shift is
      // possible in this direction, so do not pivot toward it (see kZzFarWallSideCm).
      // A floor edge (2026-11-29) is invisible to the sonars: the side memory cannot confirm
      // it, so the edge that ended the last shift is trusted as it is.
      const bool farWallHere = farWall_ && (farCliff_ || sideMemory(toLeft) < kZzFarWallSideCm);
      farWall_ = false;
      farCliff_ = false;
      if (!room(toLeft) || farWallHere) {
        ++pivotBlocked_;
        // A wall right beside us on the sweep side: the room ends there, sweep back.
        // (Strict escape check: only flip when the sweep side fails the normal rule too; a sweep
        // side between kZzPivotSideCm and kZzEscapePivotSideCm backs out further instead.)
        if (!flippedThisEnd_ && room(!toLeft) &&
            (!strict || sideMemory(toLeft) < kZzPivotSideCm)) {
          if (!flipSweep()) return regionDone(nowUs);
        } else {
          // 2026-12-21 (A): front blocked and no side with the pivot room: turn round in steps
          // (kZzUTurnStepDeg) toward the side with more room, if the room check says it can.
          Decision d;
          if (c < kZzFrontStartCm && !room(toLeft) && !room(!toLeft) &&
              tryUTurn(0, false, l, c, r, yaw, nowUs, d))
            return d;
          // Neither side has room: back out along the lane before giving up.
          return tryEscape("NO_PIVOT_ROOM", yaw, nowUs);
        }
      }
      motionUs_ = nowUs;
      // 2026-12-22 review (D): cleared for the one-go pivot too. Left set by a failed step pivot it
      // gave a whole 90 deg pivot the steps' 3 cm abort limit instead of kZzPivotAbortCm.
      sweepStepping_ = false;
      // 2026-12-22 (user approved): in ONE go again. In steps only when the robot was set down in
      // a dead end: front blocked before it drove kZzSidesUnknownUs in this lane.
      if (sidesSeenUs_ < kZzSidesUnknownUs && c < kZzFrontStartCm)
        return sweepStep(l, c, r, yaw, nowUs);
      return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
    }
    case ZigStep::ShiftAssess: {
      if (std::fabs(angleDiffDeg(yaw, sweepHeading_)) > kZzAimDeg + kTurnToleranceDeg) {
        motionUs_ = nowUs;
        if (sweepStepping_) return sweepStep(l, c, r, yaw, nowUs);  // (D) next step
        return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
      }
      if (c >= kZzShiftMinFrontCm && l > kZzShiftSideStopCm && r > kZzShiftSideStopCm) {
        avoidTurnDir_ = 0;
        escaping_ = false;
        uturnsSinceShift_ = 0;
        rearBlocked_ = false;
        rearNoMove_ = 0;
        sweepStepping_ = false;
        startClosingWatch();
        phase_ = ZigPhase::Shift;
        return startMotion(Motion::Forward, nowUs);
      }
      {
        // 2026-12-21 (A): the lane end was blocked ahead, this sweep side is blocked and so is
        // the other one (already tried, or a wall in the side memory): a passage, the only way
        // out is back -> go on turning the same way to 180 deg in steps (log 21/12 21:24 41.8 s:
        // a 92 deg turn, SWEEP_BLOCKED, then blind reverse pulses that did not move).
        const bool sweepLeft = angleDiffDeg(sweepHeading_, laneHeading_) > 0;
        // 2026-12-22 review (B): sideEstimateCm, so the reading at the lane end counts when the
        // side memory is empty (robot set down inside the passage).
        const bool otherBlocked = flippedThisEnd_ || sideEstimateCm(!sweepLeft) < kZzPivotSideCm;
        if (otherBlocked && laneEndCm_[1] < kZzFrontStartCm) {
          Decision d;
          if (tryUTurn(angleDiffDeg(yaw, laneHeading_) > 0 ? 1 : -1, false, l, c, r, yaw, nowUs, d))
            return d;
        }
      }
      if (!flippedThisEnd_) {
        // Far wall reached in the sweep direction: sweep back the other way from now on.
        if (!flipSweep()) return regionDone(nowUs);
        motionUs_ = nowUs;
        return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
      }
      return handOver("SWEEP_BLOCKED", nowUs);
    }
    case ZigStep::AfterShift: {
      // Still facing the sweep direction: is there room for one more shift after this lane?
      farWall_ = c < kZzShiftMinFrontCm || cliffAhead_;  // a floor edge is a far wall too
      farCliff_ = cliffAhead_;
      cliffAhead_ = false;
      laneHeading_ = norm(laneHeading_ + 180.0f);
      ++lanes_;
      forgetSides();  // a new lane: the walls beside it are new
      laneForwardUs_ = 0;  // the floor behind the next lane start is unknown (no escape yet)
      motionUs_ = nowUs;
      return startTurn(laneHeading_, ZigStep::LaneStart, yaw, 0, nowUs);
    }
    case ZigStep::UTurn:
      return decideUTurn(l, c, r, yaw, nowUs);
  }
  return stop(StopReason::Settling);
}
}  // namespace robot
