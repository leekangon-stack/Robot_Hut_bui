#pragma once
#include <cstdint>

namespace robot {
enum class Motion { Stop, Forward, Reverse, TurnLeft, TurnRight };
enum class DrivePhase { SensorOnly, BootWait, Assess, Running, Reversing, TurningLeft, TurningRight, Settling, SideBlocked, Recovering, WaitForPath, FaultHeld };
enum class StopReason { None, NoFloorOrIrSignalLost, RangeInitializing,
                        RangeRecovering, RangeFault, AssessmentRequired,
                        BootWait, PathBlocked, FrontTooClose, Settling, NoEscape, AvoidanceLimit, ReverseLimit, SideBlocked, ControlTimeout, NavigationWait, SensorWait,
                        CliffRecovery, RemoteStop, FloorWait };
struct Decision {
  Motion motion;
  StopReason reason;
};

// ---------------------------------------------------------------------------------------------
// Floor IR (GPIO16, LM393 module, HIGH = no floor seen) - cliff back-off (2026-11-29).
//
// One IR at the middle of the front edge, 26 cm ahead of the wheel axle. A HIGH reading means
// either a drop (edge of a step / table) or a lost signal (wire off: the pull-up reads HIGH).
// The two look the same, so the robot finds out by backing off along the path it just drove:
//   * IR sees the floor again -> it was an edge: back a little more, then the planner turns
//     away (the edge counts as a wall ahead);
//   * IR still HIGH after the back-off budget -> lost signal / sensor fault / robot lifted:
//     held stop until reset (as before).
// The user's LM393 module never flickered: a fault reads HIGH continuously (2026-11-29).
//
// Only while driving STRAIGHT FORWARD (or coasting right after it): the floor behind is the
// floor the wheels just drove over. HIGH while turning, reversing or standing = held stop.
// The back-off never goes farther than that straight forward run, and at most kCliffMaxReverseUs.
// Boxed in by edges (kCliffMaxNear in a row without a free straight run) = held stop.
// Everything here runs inside the safety layer (also from the 5 ms watchdog timer): no planner
// can drive forward while the IR is HIGH or skip the held stop.
//
// Numbers (no floor measurement of this behaviour yet - computed from the measured speeds):
//   forward 34 cm/s (2026-11-06), reverse 35 cm/s (2026-11-11, max seen; 28 cm/s on a weak
//   battery -> a time budget backs off LESS distance then, the safe side).
//   The IR stops the motors within one loop (a few ms); the robot coasts ~3..6 cm, so the IR
//   ends ~5 cm past the edge with the wheels still ~20 cm before it.
// Brake before reversing: same reason as v1.4 brakeReverse_ (no wheel reversal at full voltage).
constexpr uint32_t kCliffBrakeUs = 150000UL;
// IR must read floor continuously this long before the margin starts (one bad sample ignored).
constexpr uint32_t kCliffLowConfirmUs = 20000UL;
// Extra back-off after the floor is seen again: 10 cm at 35 cm/s.
constexpr uint32_t kCliffMarginUs = 290000UL;
// Back-off limit: 25 cm at 35 cm/s (5 cm coast + 10 cm margin + 10 cm spare).
constexpr uint32_t kCliffMaxReverseUs = 715000UL;
// Stopped after the back-off before the planner may move again.
constexpr uint32_t kCliffSettleUs = 150000UL;
// A straight forward run shorter than this (~5 cm, the coast distance) leaves no known floor
// to back onto: held stop.
constexpr uint32_t kCliffMinPathUs = 150000UL;
// A HIGH read this long after a forward run stopped still counts as that run (coasting robot).
constexpr uint32_t kCliffCoastUs = 400000UL;
// kCliffMaxNear edges in a row without a straight forward run of kCliffFreeRunUs between
// them: the robot is boxed in by edges -> held stop. (First idea "3 edges in 30 s" stopped the
// 2D simulation of a step along a wall after a few lanes: the zigzag meets that edge at every
// second lane end, every ~10 s. A lane is >= 2 s of straight driving, a trap is not.)
constexpr uint8_t kCliffMaxNear = 3;
constexpr uint32_t kCliffFreeRunUs = 2000000UL;  // ~68 cm at 34 cm/s
// Speeds used to turn forward time into allowed reverse time.
constexpr float kCliffForwardCmPerS = 34.0f;
constexpr float kCliffReverseCmPerS = 35.0f;
// ---------------------------------------------------------------------------------------------
// 2026-12-22 (user approved A + B): fewer resets after an IR stop. Floor logs 12/12..21/12, 162
// starts: 73 held stops NOT_FORWARD, 51 of them while the robot had stood >= 1 s paused / e-stopped
// / DONE (it was picked up), and after 69 of the 73 the IR saw the floor again.
//
// (A) PARKED (setParked: the phone paused / e-stopped the robot, or the run is DONE) and stopped
// at least kIrParkedUs: HIGH is not a held stop. Every motion is refused (StopReason::FloorWait)
// until the floor was seen kIrFloorBackUs without a break. 1 s = the split used on the logs (the
// robot has coasted out after ~0.2 s).
constexpr uint32_t kIrParkedUs = 1000000UL;
constexpr uint32_t kIrFloorBackUs = 1000000UL;
// (B) A held stop is released by a button on the phone (release()), never by itself, and only
// after the IR has seen the floor this long without a break. Not STILL_NO_FLOOR: the wire may be
// off (it stays held until reset), and a CONTROL_TIMEOUT is not touched.
constexpr uint32_t kIrUnlockUs = 2000000UL;

enum class CliffState { Clear, Brake, Reverse, Margin, Settle, Fault };
// Why the IR stop is held (for the log): 0 none.
enum class IrFaultWhy { None, NotDrivingForward, ShortPath, StillNoFloor, TooManyEdges };
inline const char* irFaultWhyName(IrFaultWhy why) {
  switch (why) {
    case IrFaultWhy::None: return "NONE";
    case IrFaultWhy::NotDrivingForward: return "NOT_FORWARD";   // turning / reversing / standing
    case IrFaultWhy::ShortPath: return "SHORT_PATH";            // no known floor behind
    case IrFaultWhy::StillNoFloor: return "STILL_NO_FLOOR";     // backed off, IR still HIGH
    case IrFaultWhy::TooManyEdges: return "TOO_MANY_EDGES";  // boxed in by edges
  }
  return "?";
}

class SafetyInterlock {
 public:
  // Every guard pass: the IR level and the motion the motor pins carry right now.
  void observeIr(bool high, Motion applied, uint32_t nowUs) {
    const uint32_t dt = started_ ? nowUs - lastUs_ : 0;
    started_ = true;
    lastUs_ = nowUs;
    switch (state_) {
      case CliffState::Fault:  // only watched for release()
        if (high) {
          low_ = false;
        } else if (!low_) {
          low_ = true;
          lowSinceUs_ = nowUs;
        }
        return;
      case CliffState::Clear:
        if (lifted_) {  // (A) picked up while parked: no motion until the floor is back
          if (high) {
            lowSinceUs_ = nowUs;
            if (!parked_) fail(IrFaultWhy::NotDrivingForward);  // a planner took over: held
          } else if (nowUs - lowSinceUs_ >= kIrFloorBackUs) {
            standFresh(nowUs);
          }
          return;
        }
        track(applied, dt, nowUs);
        if (high && parked_ && applied == Motion::Stop && moving_ == Motion::Stop &&
            nowUs - stopUs_ >= kIrParkedUs) {
          lifted_ = true;
          lowSinceUs_ = nowUs;
          return;
        }
        if (high) startCliff(applied, nowUs);
        return;
      case CliffState::Brake:
        if (nowUs - stateUs_ >= kCliffBrakeUs) {
          state_ = CliffState::Reverse;
          reverseStartUs_ = nowUs;
          lowSinceUs_ = nowUs;
          low_ = !high;
        }
        return;
      case CliffState::Reverse:
      case CliffState::Margin: {
        const uint32_t used = nowUs - reverseStartUs_;
        if (state_ == CliffState::Reverse) {
          if (high) {
            low_ = false;
          } else if (!low_) {
            low_ = true;
            lowSinceUs_ = nowUs;
          }
          if (low_ && nowUs - lowSinceUs_ >= kCliffLowConfirmUs) {
            state_ = CliffState::Margin;
            marginEndUs_ = nowUs + kCliffMarginUs;
            if (used + kCliffMarginUs > budgetUs_) marginEndUs_ = reverseStartUs_ + budgetUs_;
            return;
          }
        } else if (high) {  // the floor vanished again: keep backing off within the budget
          state_ = CliffState::Reverse;
          low_ = false;
        }
        if (used >= budgetUs_) {
          if (state_ == CliffState::Margin) {
            finishBackOff(nowUs);
          } else {
            fail(IrFaultWhy::StillNoFloor);
          }
          return;
        }
        if (state_ == CliffState::Margin && static_cast<int32_t>(nowUs - marginEndUs_) >= 0)
          finishBackOff(nowUs);
        return;
      }
      case CliffState::Settle:
        if (high) { fail(IrFaultWhy::StillNoFloor); return; }
        if (nowUs - stateUs_ >= kCliffSettleUs) {
          state_ = CliffState::Clear;
          cliffDone_ = true;
          moving_ = Motion::Stop;
          lastMoving_ = Motion::Reverse;  // standing after a back-off: HIGH now = held stop
          stopUs_ = nowUs;
        }
        return;
    }
  }
  Decision decide(Motion requested) const {
    if (state_ == CliffState::Fault) return {Motion::Stop, StopReason::NoFloorOrIrSignalLost};
    if (recovering()) return {forced(), StopReason::CliffRecovery};
    if (lifted_) return {Motion::Stop, StopReason::FloorWait};
    return {requested, StopReason::None};
  }
  bool fault() const { return state_ == CliffState::Fault; }
  // (A) No planner is driving: paused / e-stopped from the phone, or DONE.
  void setParked(bool parked) { parked_ = parked; }
  bool waitingForFloor() const { return lifted_; }
  // (B) The held stop may be released: the floor has been seen for kIrUnlockUs.
  bool releasable() const {
    return state_ == CliffState::Fault && why_ != IrFaultWhy::StillNoFloor && low_ &&
           lastUs_ - lowSinceUs_ >= kIrUnlockUs;
  }
  bool release() {
    if (!releasable()) return false;
    state_ = CliffState::Clear;
    why_ = IrFaultWhy::None;
    standFresh(lastUs_);
    return true;
  }
  // Backing off an edge: the safety layer drives (Stop / Reverse), planner requests are ignored.
  bool recovering() const { return state_ != CliffState::Clear && state_ != CliffState::Fault; }
  Motion forced() const {
    return state_ == CliffState::Reverse || state_ == CliffState::Margin ? Motion::Reverse
                                                                         : Motion::Stop;
  }
  // One-shot: a back-off just finished, the planner must treat it as a wall ahead.
  bool takeCliff() {
    const bool done = cliffDone_;
    cliffDone_ = false;
    return done;
  }
  CliffState state() const { return state_; }
  IrFaultWhy faultWhy() const { return why_; }
  uint16_t cliffs() const { return cliffs_; }
  uint32_t lastBackOffUs() const { return backedUs_; }
  uint32_t forwardPathUs() const { return forwardUs_; }

 private:
  void track(Motion applied, uint32_t dt, uint32_t nowUs) {
    if (applied == Motion::Forward) {
      if (dt > 20000u) dt = 20000u;  // a long gap is not counted as known floor
      if (moving_ == Motion::Forward) forwardUs_ += dt;
      moving_ = Motion::Forward;
      if (forwardUs_ >= kCliffFreeRunUs) nearEdges_ = 0;  // drove free: not boxed in
    } else if (applied != Motion::Stop) {
      forwardUs_ = 0;  // a pivot / reverse leaves the straight path
      moving_ = applied;
    } else if (moving_ != Motion::Stop) {
      lastMoving_ = moving_;
      moving_ = Motion::Stop;
      stopUs_ = nowUs;
    }
  }
  void startCliff(Motion applied, uint32_t nowUs) {
    const bool forwardRun = applied == Motion::Forward ||
                            (applied == Motion::Stop && moving_ == Motion::Stop &&
                             lastMoving_ == Motion::Forward && nowUs - stopUs_ <= kCliffCoastUs);
    if (!forwardRun) { fail(IrFaultWhy::NotDrivingForward); return; }
    if (forwardUs_ < kCliffMinPathUs) { fail(IrFaultWhy::ShortPath); return; }
    if (nearEdges_ + 1 >= kCliffMaxNear) { fail(IrFaultWhy::TooManyEdges); return; }
    budgetUs_ = static_cast<uint32_t>(static_cast<float>(forwardUs_) * kCliffForwardCmPerS /
                                      kCliffReverseCmPerS);
    if (budgetUs_ > kCliffMaxReverseUs) budgetUs_ = kCliffMaxReverseUs;
    state_ = CliffState::Brake;
    stateUs_ = nowUs;
  }
  void finishBackOff(uint32_t nowUs) {
    backedUs_ = nowUs - reverseStartUs_;
    // The robot now stands that much farther back on its straight path.
    const uint32_t back = static_cast<uint32_t>(static_cast<float>(backedUs_) *
                                                kCliffReverseCmPerS / kCliffForwardCmPerS);
    forwardUs_ = forwardUs_ > back ? forwardUs_ - back : 0;
    ++nearEdges_;
    ++cliffs_;
    state_ = CliffState::Settle;
    stateUs_ = nowUs;
  }
  void fail(IrFaultWhy why) {
    state_ = CliffState::Fault;
    why_ = why;
    cliffDone_ = false;
    lifted_ = false;
    low_ = false;  // release() needs a fresh kIrUnlockUs of floor
  }
  // The robot was probably moved by hand: nothing is known about the floor behind it.
  void standFresh(uint32_t nowUs) {
    lifted_ = false;
    low_ = false;
    cliffDone_ = false;
    moving_ = lastMoving_ = Motion::Stop;
    stopUs_ = nowUs;
    forwardUs_ = 0;
    nearEdges_ = 0;
  }

  CliffState state_ = CliffState::Clear;
  IrFaultWhy why_ = IrFaultWhy::None;
  bool started_ = false;
  uint32_t lastUs_ = 0;
  Motion moving_ = Motion::Stop;      // motion seen on the pins (Stop once it stopped)
  Motion lastMoving_ = Motion::Stop;  // last non-stop motion
  uint32_t stopUs_ = 0;               // when the pins went to Stop
  uint32_t forwardUs_ = 0;            // straight forward motor time since the last pivot/reverse
  uint32_t stateUs_ = 0, reverseStartUs_ = 0, lowSinceUs_ = 0, marginEndUs_ = 0;
  uint32_t budgetUs_ = 0, backedUs_ = 0;
  bool low_ = false;
  bool parked_ = false;  // (A) setParked
  bool lifted_ = false;  // (A) HIGH while parked: waiting for the floor
  bool cliffDone_ = false;
  uint16_t cliffs_ = 0;
  uint8_t nearEdges_ = 0;  // edges since the last free straight run (kCliffFreeRunUs)
};
}  // namespace robot
