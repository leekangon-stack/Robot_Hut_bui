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
}

void ZigzagDrive::ageSides(bool forward, uint32_t nowUs) {
  uint32_t dt = nowUs - laneTickUs_;
  laneTickUs_ = nowUs;
  if (!forward) return;  // standing / pivoting does not move the window
  if (dt > kZzMaxForwardStepUs) dt = kZzMaxForwardStepUs;
  laneForwardUs_ += dt;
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
  turnTarget_ = target;
  step_ = next;
  ranges_.acknowledgeAssessment(nowUs);
  turn_.start(target, yaw, nowUs);
  phase_ = ZigPhase::Turn;
  turnPulseDir_ = turn_.direction();
  const Motion m = turn_.tick(yaw, rate, true, nowUs);
  if (!turn_.active()) return settle(next, nowUs);  // already on target
  return ranges_.decide(m, nowUs);
}

bool ZigzagDrive::flipSweep() {
  ++flips_;
  if (startedAtEdge_) return false;  // lane 1 ran along the far-side wall: nothing to sweep back
  if (++flipsInRegion_ >= kZzFlipsPerRegion) return false;
  flippedThisEnd_ = true;
  farWall_ = false;  // that wall is behind the new sweep direction
  farCliff_ = false;
  sweepHeading_ = norm(sweepHeading_ + 180.0f);
  return true;
}

Decision ZigzagDrive::backOff(ZigStep next, uint32_t nowUs) {
  if (reverses_ >= kZzMaxReverses) return settle(next, nowUs);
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
  if (!escapeBudgetLeft(yaw)) return handOver(why, nowUs);
  if (!escaping_) ++escapes_;
  escaping_ = true;
  handOverWhy_ = "ESCAPE";
  escapedCm_ += stepCm;
  reverseNext_ = ZigStep::EndAssess;
  phase_ = ZigPhase::Reverse;
  return startMotion(Motion::Reverse, nowUs);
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
  ++fallbacks_;
  phase_ = ZigPhase::Fallback;
  fallbackUs_ = nowUs;
  fallbackForward_ = false;
  // 2026-12-15: a dead end (no room to pivot, escape budget used up): the reactive mode starts
  // with a straight reverse pulse instead of pivoting at the limit (log 12/12 16:00: ~35
  // pivots and ~6 reverses in ~50 s). Its own reverse rate limit still applies afterwards.
  if (std::strcmp(why, "NO_PIVOT_ROOM") == 0) fallback_.resumeReversing(nowUs);
  else fallback_.resume(nowUs);
  return stop(StopReason::Settling);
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
  switch (phase_) {
    case ZigPhase::Lane: settle(ZigStep::LaneStart, nowUs); return;
    case ZigPhase::Shift: settle(ZigStep::AfterShift, nowUs); return;
    case ZigPhase::Reverse: brakeReverse_ = false; settle(ZigStep::EndAssess, nowUs); return;
    case ZigPhase::Turn:
    case ZigPhase::Settle: settle(step_, nowUs); return;
    case ZigPhase::Fallback:
      fallbackForward_ = false;
      fallback_.resume(nowUs);
      return;
    case ZigPhase::ReactiveOnly: fallback_.resume(nowUs); return;
    default: return;  // Boot, Recover, Done, FaultHeld go on as they were
  }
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
  if (imu != ImuStatus::Ready) {
    handOverWhy_ = "NO_IMU";
    phase_ = ZigPhase::ReactiveOnly;
    fallback_.resume(nowUs);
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
    const bool timedOut = nowUs - fallbackUs_ >= kZzFallbackMaxUs && d.motion == Motion::Stop;
    if (freed || timedOut) {
      // Back to lanes on the nearest grid heading of the original frame (walls stay parallel).
      const float k = std::round(angleDiffDeg(yaw, h0_) / 90.0f);
      laneHeading_ = norm(h0_ + 90.0f * k);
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
                    : phase_ == ZigPhase::Reverse ? ZigStep::EndAssess : step_;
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
      if (nowUs - motionUs_ >= kZzReverseUs - 2000u) {
        if (escaping_) popSides(kZzReverseUs * 1e-6f * kZzReverseCmPerS);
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
      for (uint8_t ch = 0; ch < 3; ++ch) {
        const float limit = ch == turnSide ? kZzPivotAbortCm : kZzTurnAbortCm;
        if (after(ch) && ranges_.sample(ch).cm <= limit) {
          // A half turn too close on its turning side: the retry goes the other way round.
          if (ch == turnSide && halfTurn_) avoidTurnDir_ = turn_.direction();
          turn_.abort();
          return turnTrouble("TURN_TOO_CLOSE", yaw, nowUs);
        }
      }
      const Motion m = turn_.tick(yaw, rate, true, nowUs);
      if (turn_.state() == TurnState::Failed) return turnTrouble("TURN_FAILED", yaw, nowUs);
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
  if (realignPending_) {
    realignPending_ = false;
    stallBackOff_ = false;
    motionUs_ = nowUs;
    return startTurn(turnTarget_, ZigStep::LaneStart, yaw, 0, nowUs);
  }
  if (brakeReverse_) {
    // v1.4: the reverse pulse decided by backOff, now that the motors have stopped.
    brakeReverse_ = false;
    phase_ = ZigPhase::Reverse;
    return startMotion(Motion::Reverse, nowUs);
  }
  if (stallBackOff_) {
    // NO_MOTION in a lane: the same bounded 200 ms reverse pulse as a lane-end backup, over
    // floor the robot just drove on; then the lane start is assessed again.
    stallBackOff_ = false;
    reverseNext_ = ZigStep::LaneStart;
    phase_ = ZigPhase::Reverse;
    return startMotion(Motion::Reverse, nowUs);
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
      if (c <= kZzReverseTriggerCm) {
        if (reverses_ >= kZzMaxReverses) return handOver("TOO_CLOSE", nowUs);
        ++reverses_;
        reverseNext_ = ZigStep::EndAssess;
        phase_ = ZigPhase::Reverse;
        return startMotion(Motion::Reverse, nowUs);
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
          // Neither side has room: back out along the lane before giving up.
          return tryEscape("NO_PIVOT_ROOM", yaw, nowUs);
        }
      }
      motionUs_ = nowUs;
      return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
    }
    case ZigStep::ShiftAssess: {
      if (std::fabs(angleDiffDeg(yaw, sweepHeading_)) > kZzAimDeg + kTurnToleranceDeg) {
        motionUs_ = nowUs;
        return startTurn(sweepHeading_, ZigStep::ShiftAssess, yaw, 0, nowUs);
      }
      if (c >= kZzShiftMinFrontCm && l > kZzShiftSideStopCm && r > kZzShiftSideStopCm) {
        avoidTurnDir_ = 0;
        escaping_ = false;
        startClosingWatch();
        phase_ = ZigPhase::Shift;
        return startMotion(Motion::Forward, nowUs);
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
  }
  return stop(StopReason::Settling);
}
}  // namespace robot
