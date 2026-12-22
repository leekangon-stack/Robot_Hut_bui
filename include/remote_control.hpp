#pragma once
#include <cstdint>
#include "safety_interlock.hpp"
#include "zigzag.hpp"

// Phone control over the robot's WiFi page (2026-11-29). Pure logic, tested on the PC
// (tests/test_remote.cpp). The web server task (core 0) only fills a RemoteInbox; the robot
// loop reads a copy every pass and turns it into planner actions and manual motions, which
// still go through RangeBank::decide and SafetyRuntime like every other motion.
//
// Features chosen by the user (2026-11-29):
//   1  E-stop: stop at once, stay stopped (manual drive locked too) until "Chạy" (Run) or
//      "Tạm dừng" (Pause, unlocks manual drive without driving).
//   2  Run / Pause / Resume. Run = new zigzag from here. Resume = continue the interrupted
//      lane, or a new zigzag when the robot was driven by hand meanwhile.
//   5  One phone controls (ControlLock); others only watch. E-stop works from any phone.
//   7  Run time limit 3 / 5 / 10 min (2026-12-22, was 5 / 10 / 15), kept in the ESP32 flash (saved by the web task).
//   14 Manual drive: hold a button to move, release = stop. Forward / pivot are watched by
//      the sonars; reverse is one blind 200 ms pulse (~7 cm) per press.
//   +  Lost connection while driving by hand: stop after kRemoteHoldUs.
// 2026-12-22 (user request / approved):
//   +  Mode buttons Zigzag / Né vật cản. Zigzag is the main mode and always the one after
//      power-on; obstacle avoidance is for filming and comparing the coverage. Choosing another
//      mode while running pauses the robot; "Chạy" (or "Tiếp tục") then starts a new run.
//   +  "Chạy" / "Tạm dừng" release a held IR stop once the floor is seen again
//      (SafetyInterlock::release); "Chạy" is refused while the robot sees no floor.
//   +  Manual drive is locked while the MPU6050 calibrates (12 of 14 failed calibrations in the
//      logs 12/12..21/12 were driven by hand meanwhile).
namespace robot {

// A held manual button is re-sent every ~80 ms by the page; no message for this long = stop
// (lost WiFi, screen locked, page closed). Agreed with the user: 0.3 s.
constexpr uint32_t kRemoteHoldUs = 300000UL;
// The phone that controls keeps the lock while it sends anything (status every 0.5 s);
// silent this long = another phone may take over.
constexpr uint32_t kRemoteLockUs = 5000000UL;
// One manual reverse pulse: same as the zigzag reverse, blind (no rear sensor), with a deadline
// in the safety layer. 2026-12-15: 200 -> 300 ms (user request): with the suction motor 200 ms
// moved only ~3.6 cm (log 15/12), 300 ms should give ~5.5..6 cm.
constexpr uint32_t kRemoteReverseUs = 300000UL;
// Stop at least this long between two different manual motions (no wheel reversal at full
// voltage, same reason as v1.4 brakeReverse_).
constexpr uint32_t kRemoteBrakeUs = 150000UL;
// Minutes the page offers (feature 7).
constexpr uint8_t kRemoteMinutes[3] = {3, 5, 10};

enum class RemoteMode : uint8_t { Auto, Paused, EStop };
enum class RemoteAction : uint8_t { None, Pause, Resume, Restart, EStop };
const char* remoteModeName(RemoteMode mode);

// Written by the web task, read (copied) by the loop. Counters: each button press adds 1.
struct RemoteInbox {
  uint32_t estop = 0, run = 0, pause = 0, resume = 0;
  uint32_t time = 0;          // set-time presses; minutes in `minutes`
  uint8_t minutes = 10;
  uint32_t modeSel = 0;       // mode presses; the chosen mode in `avoid`
  bool avoid = false;         // true = obstacle avoidance only, false = zigzag
  Motion drive = Motion::Stop;  // held manual button (Forward / TurnLeft / TurnRight / Stop)
  uint32_t driveUs = 0;       // micros() of the last manual message
  uint32_t reverse = 0;       // reverse presses (one pulse each)
};

// Web task side: which phone (page id, random per page load) may control.
class ControlLock {
 public:
  // Called for every request carrying a page id; true = this page controls now.
  bool touch(uint32_t id, uint32_t nowUs) {
    if (id == 0) return false;
    if (owner_ == 0 || owner_ == id || nowUs - seenUs_ >= kRemoteLockUs) {
      owner_ = id;
      seenUs_ = nowUs;
      return true;
    }
    return false;
  }
  uint32_t owner() const { return owner_; }

 private:
  uint32_t owner_ = 0;
  uint32_t seenUs_ = 0;
};

// Manual motion allowed by the sonars (l, c, r = left diagonal, front, right diagonal in cm).
// Forward stops where a lane stops; a pivot where a zigzag pivot is cut. Reverse is not
// sonar-checked (no rear sensor): it is a bounded pulse instead.
inline Motion gateManual(Motion m, float l, float c, float r) {
  switch (m) {
    case Motion::Forward:
      return c > kZzFrontStopCm && l > kZzSideStopCm && r > kZzSideStopCm ? m : Motion::Stop;
    case Motion::TurnLeft:
      return l > kZzPivotAbortCm && c > kZzTurnAbortCm && r > kZzTurnAbortCm ? m : Motion::Stop;
    case Motion::TurnRight:
      return r > kZzPivotAbortCm && c > kZzTurnAbortCm && l > kZzTurnAbortCm ? m : Motion::Stop;
    default:
      return m;
  }
}

// Robot loop side.
class RemoteControl {
 public:
  // First call only records the counters (nothing pressed yet). main.cpp ignores manual
  // motion and Run while a BROWNOUT hold or a held fault is active.
  // canRun = false (IR stop held, or no floor under the parked robot): Run / Resume do nothing
  // (runRefused()). canDrive = false (also while the MPU calibrates): a manual button only
  // pauses, a reverse press is forgotten instead of moving the robot later.
  RemoteAction update(const RemoteInbox& in, uint32_t nowUs, bool canRun = true,
                      bool canDrive = true) {
    refused_ = modeChanged_ = false;
    if (!started_) {
      seen_ = in;
      started_ = true;
      return RemoteAction::None;
    }
    RemoteAction act = RemoteAction::None;
    if (in.modeSel != seen_.modeSel && in.avoid != avoid_) {
      avoid_ = in.avoid;
      modeChanged_ = true;
      moved_ = true;  // Resume starts a new run too
      if (mode_ == RemoteMode::Auto) { mode_ = RemoteMode::Paused; act = RemoteAction::Pause; }
    }
    if (in.run != seen_.run) {
      if (canRun) {
        mode_ = RemoteMode::Auto;
        moved_ = false;
        act = RemoteAction::Restart;
      } else {
        refused_ = true;
      }
    }
    if (in.pause != seen_.pause) {
      if (mode_ == RemoteMode::Auto) { mode_ = RemoteMode::Paused; act = RemoteAction::Pause; }
      else if (mode_ == RemoteMode::EStop) { mode_ = RemoteMode::Paused; act = RemoteAction::None; }
    }
    if (in.resume != seen_.resume && mode_ == RemoteMode::Paused) {
      if (canRun) {
        mode_ = RemoteMode::Auto;
        act = moved_ ? RemoteAction::Restart : RemoteAction::Resume;
        moved_ = false;
      } else {
        refused_ = true;
      }
    }
    const bool newReverse = in.reverse != seen_.reverse;
    const bool holding = in.drive != Motion::Stop && nowUs - in.driveUs < kRemoteHoldUs;
    if ((newReverse || holding) && mode_ == RemoteMode::Auto) {
      mode_ = RemoteMode::Paused;  // a manual button while the zigzag runs pauses it first
      act = RemoteAction::Pause;
    }
    if (newReverse && mode_ == RemoteMode::Paused) reversePending_ = true;
    if (!canDrive) { reversePending_ = false; reverseActive_ = false; }
    if (in.estop != seen_.estop) {  // last: always wins
      mode_ = RemoteMode::EStop;
      reversePending_ = false;
      reverseActive_ = false;
      act = RemoteAction::EStop;
    }
    seen_ = in;
    if (mode_ != RemoteMode::Paused) { reversePending_ = false; reverseActive_ = false; }
    if (act == RemoteAction::Restart) ranAvoid_ = avoid_;
    return act;
  }
  // Run or Pause pressed since the last update() (they release a held IR stop first).
  bool unlockPressed(const RemoteInbox& in) const {
    return started_ && (in.run != seen_.run || in.pause != seen_.pause);
  }
  void restartOnResume() { moved_ = true; }  // the interrupted run cannot go on
  bool runRefused() const { return refused_; }      // by the last update()
  bool modeChanged() const { return modeChanged_; }  // by the last update()
  bool avoid() const { return avoid_; }              // mode of the next run
  bool newMode() const { return avoid_ != ranAvoid_; }  // chosen, not started yet

  // Manual motion wanted now (Stop when none). Call only while mode() == Paused.
  Motion manual(const RemoteInbox& in, uint32_t nowUs) {
    if (mode_ != RemoteMode::Paused) return Motion::Stop;
    if (reverseActive_) {
      if (nowUs - reverseUs_ < kRemoteReverseUs - 2000u) return braked(Motion::Reverse, nowUs);
      reverseActive_ = false;
    }
    Motion want = Motion::Stop;
    if (reversePending_) {
      want = Motion::Reverse;
    } else if (in.drive != Motion::Stop && nowUs - in.driveUs < kRemoteHoldUs) {
      want = in.drive;
      if (want == Motion::Forward && forwardBlocked_) want = Motion::Stop;
    }
    const Motion m = braked(want, nowUs);
    if (m == Motion::Reverse && reversePending_) {
      reversePending_ = false;
      reverseActive_ = true;
      reverseUs_ = nowUs;
    }
    return m;
  }
  // The motion the safety layer really applied this pass (brake timing, "moved by hand").
  void applied(Motion m, uint32_t nowUs) {
    if (m != Motion::Stop) {
      lastMoving_ = m;
      movingUs_ = nowUs;
      if (mode_ == RemoteMode::Paused) moved_ = true;
      if (m == Motion::TurnLeft || m == Motion::TurnRight) forwardBlocked_ = false;
    }
    applied_ = m;
  }
  // Manual drive met a floor edge (the safety layer backed off): no forward until a pivot.
  void noteCliff() { forwardBlocked_ = true; }
  bool bounded() const { return reverseActive_; }
  uint32_t deadlineUs() const { return reverseUs_ + kRemoteReverseUs - 5000u; }
  RemoteMode mode() const { return mode_; }
  bool plannerActive() const { return mode_ == RemoteMode::Auto; }
  bool movedByHand() const { return moved_; }
  bool forwardBlocked() const { return forwardBlocked_; }
  Motion lastApplied() const { return applied_; }

 private:
  // A different motion than the last one only after kRemoteBrakeUs stopped.
  Motion braked(Motion want, uint32_t nowUs) const {
    if (want == Motion::Stop) return want;
    if (applied_ == want) return want;
    if (applied_ != Motion::Stop) return Motion::Stop;  // switching directly: stop first
    if (lastMoving_ != Motion::Stop && lastMoving_ != want && nowUs - movingUs_ < kRemoteBrakeUs)
      return Motion::Stop;
    return want;
  }

  RemoteInbox seen_;
  bool started_ = false;
  RemoteMode mode_ = RemoteMode::Auto;
  bool moved_ = false;
  bool avoid_ = false, ranAvoid_ = false;  // chosen mode / mode of the last run
  bool refused_ = false, modeChanged_ = false;
  bool reversePending_ = false, reverseActive_ = false;
  uint32_t reverseUs_ = 0;
  bool forwardBlocked_ = false;
  Motion applied_ = Motion::Stop, lastMoving_ = Motion::Stop;
  uint32_t movingUs_ = 0;
};

inline const char* remoteModeName(RemoteMode mode) {
  switch (mode) {
    case RemoteMode::Auto: return "AUTO";
    case RemoteMode::Paused: return "PAUSED";
    case RemoteMode::EStop: return "ESTOP";
  }
  return "?";
}

// Snapshot the loop publishes for the page (/s).
struct RemoteStatus {
  uint8_t mode = 0;           // RemoteMode
  char phase[14] = "";        // zigPhaseName / "REACTIVE"
  char why[18] = "";          // last hand-over / DONE reason
  uint16_t lanes = 0;
  uint32_t runS = 0, limitS = 0;  // run clock and limit (0 = none)
  uint8_t held = 0;           // 1 IR held, 2 control timeout
  char irWhy[18] = "";
  uint8_t brownout = 0;
  uint16_t cliffs = 0;
  uint8_t driving = 0;        // a manual motion is applied now
  uint8_t zigzag = 0;         // ROBOT_ZIGZAG_MODE
  // 2026-12-22
  uint8_t newMode = 0;        // another mode was chosen, waiting for Run
  uint8_t cal = 0;            // the MPU calibrates: no manual drive yet
  uint8_t irWait = 0;         // picked up while parked: waiting for the floor
  uint8_t irOk = 0;           // held IR stop: Run / Pause release it now
};
}  // namespace robot
