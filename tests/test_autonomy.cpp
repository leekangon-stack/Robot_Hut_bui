#include "boot_drive.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
struct Robot {
  RangeBank bank{true};
  BootDrive drive{bank};
  uint32_t now, nextSample;
  uint8_t channel = 0;
  std::array<float, 3> cm{{50, 50, 50}};
  int bad = -1;
  Decision last{Motion::Stop, StopReason::None};
  Motion previous = Motion::Stop;
  uint32_t motionStarted = 0, stopStarted = 0;
  unsigned reverseStarts = 0, leftStarts = 0, rightStarts = 0;
  bool ir = false;
  explicit Robot(uint32_t origin) : now(origin), nextSample(origin) {
    drive.begin(now);
    run(5001000u);
    check(last.motion == Motion::Forward, "autonomous startup without serial or reset command");
  }
  void step() {
    if (static_cast<int32_t>(now - nextSample) >= 0) {
      bank.record(channel, {channel == bad ? RangeKind::NoRise : RangeKind::Valid,
                           cm[channel], now}, now);
      channel = (channel + 1) % 3;
      nextSample = now + 65000u;
    }
    last = drive.tick(ir, now);
    if (last.motion != Motion::Stop) {
      check(bank.health() == RangeHealth::Ready, "motion requires confirmed sensor health");
      // Normal motion needs both sides > 15 cm. A side-lock escape segment (phase SIDE_BLOCKED)
      // is the one deliberate exception: it moves AWAY from a blocked side.
      if (drive.phase() != DrivePhase::SideBlocked)
        check(bank.sample(0).cm > 15 && bank.sample(2).cm > 15, "both sides guarded");
      check(!ir, "IR always wins");
    }
    if (last.motion != previous) {
      if (previous == Motion::Reverse || previous == Motion::TurnLeft || previous == Motion::TurnRight)
        check(last.motion == Motion::Stop, "every avoidance segment must stop before new motion");
      if (last.motion == Motion::Reverse) {
        ++reverseStarts;
        check(now - stopStarted >= kSettleUs, "backup must settle before direction reversal");
      }
      if (last.motion == Motion::TurnLeft || last.motion == Motion::TurnRight) {
        if (last.motion == Motion::TurnLeft) ++leftStarts; else ++rightStarts;
        check(now - stopStarted >= kSettleUs, "turn starts after stopped interval");
      }
      if (last.motion == Motion::Stop) stopStarted = now;
      else motionStarted = now;
      previous = last.motion;
    }
    if (last.motion == Motion::Reverse)
      check(now - motionStarted < kReverseStopUs, "reverse duration remains bounded");
    if (last.motion == Motion::TurnLeft || last.motion == Motion::TurnRight)
      check(now - motionStarted < kTurnMaxUs, "pivot duration remains bounded");
    now += 1000u;
  }
  void run(uint32_t duration) { for (uint32_t n = 0; n < duration / 1000u; ++n) step(); }
  bool until(Motion motion, uint32_t duration) {
    for (uint32_t n = 0; n < duration / 1000u; ++n) {
      step(); if (last.motion == motion) return true;
    }
    return false;
  }
};
int main() {
  for (uint32_t origin : {0u, 0xffa00000u}) {
    for (bool right : {false, true}) {
      Robot close(origin);
      close.cm = right ? std::array<float, 3>{{20, 10, 50}} : std::array<float, 3>{{50, 10, 20}};
      check(close.until(Motion::Reverse, 2000000u), "near obstacle starts backup");
      close.cm[1] = 50;  // Backing away clears the front, but heading is unchanged.
      const auto turn = right ? Motion::TurnRight : Motion::TurnLeft;
      bool sawTurn = false;
      for (unsigned i = 0; i < 2000; ++i) {
        close.step();
        check(close.last.motion != Motion::Forward,
              "clear front after backup must not skip the required turn");
        if (close.last.motion == turn) { sawTurn = true; break; }
      }
      check(sawTurn, "backup goes directly to eligible turn after stopped fresh sweep");
      const auto started = close.motionStarted;
      while (close.now - started < kTurnMinUs) {
        close.step();
        check(close.last.motion == turn, "clear front must not end pivot before configured minimum");
      }
      check(close.until(Motion::Forward, 1500000u), "completed turn permits settled forward");
    }
    Robot interrupted(origin);
    interrupted.cm = {{50, 10, 50}};
    check(interrupted.until(Motion::Reverse, 2000000u), "interrupted plan starts backup");
    interrupted.cm.fill(50);
    check(interrupted.until(Motion::TurnLeft, 2000000u), "interrupted plan starts required pivot");
    interrupted.bad = 1;
    interrupted.run(200000u);
    check(interrupted.last.motion == Motion::Stop, "sonar fault interrupts minimum pivot immediately");
    interrupted.bad = -1;
    bool restartedPivot = false;
    for (unsigned i = 0; i < 3000; ++i) {
      interrupted.step();
      check(interrupted.last.motion != Motion::Forward, "sensor recovery cannot erase unfinished turn");
      if (interrupted.last.motion == Motion::TurnLeft) { restartedPivot = true; break; }
    }
    check(restartedPivot, "fresh recovery restarts a new required pivot");
    check(interrupted.until(Motion::Forward, 1500000u), "recovered completed pivot permits forward");

    Robot noPivotRoom(origin);
    noPivotRoom.cm = {{20, 10, 20}};
    check(noPivotRoom.until(Motion::Reverse, 2000000u), "no pivot room: backup starts");
    noPivotRoom.cm[1] = 50;
    // No side has room to pivot and the front is open: the pending-turn rule must not become a
    // permanent hold. After one short recheck the robot drives on instead of waiting for ever.
    check(noPivotRoom.until(Motion::Forward, 4000000u) && noPivotRoom.reverseStarts == 1,
          "no eligible turn: short recheck then forward, no repeated backup, no permanent hold");

    Robot opening(origin);
    opening.cm = {{20, 10, 20}};
    check(opening.until(Motion::Reverse, 2000000u), "opening: backup starts");
    opening.cm = {{50, 50, 20}};
    bool openingTurn = false;
    for (unsigned i = 0; i < 4000; ++i) {
      opening.step();
      check(opening.last.motion != Motion::Forward, "new side opening still requires turn first");
      if (opening.last.motion == Motion::TurnLeft) { openingTurn = true; break; }
    }
    check(openingTurn, "side opening releases pending turn automatically");
    Robot route(origin);
    for (unsigned encounter = 0; encounter < 4; ++encounter) {
      const bool right = encounter % 2 != 0;
      route.cm = right ? std::array<float, 3>{{20, 25, 50}} : std::array<float, 3>{{50, 25, 20}};
      const auto reverses = route.reverseStarts;
      // Front 25 cm is > 18 cm and a side is open: turn at once, no backup.
      check(route.until(right ? Motion::TurnRight : Motion::TurnLeft, 2000000u),
            "ordinary obstacle turns immediately");
      check(route.reverseStarts == reverses, "no backup for an obstacle that is not too close");
      route.cm.fill(50);
      check(route.until(Motion::Forward, 1500000u), "opening resumes forward automatically");
      route.run(2200000u);
      check(route.drive.reverseSegments() == 0 && route.drive.turnSegments() == 0,
            "continuous forward renews encounter budgets");
    }
    Robot trapped(origin);
    trapped.cm = {{50, 10, 50}};
    for (unsigned i = 0; i < 3000 && trapped.reverseStarts < 2; ++i) trapped.run(1000u);
    check(trapped.reverseStarts == 2, "trap: the two budgeted backups happen");
    trapped.run(4800000u);
    check(trapped.reverseStarts == 2 && trapped.last.motion == Motion::Stop,
          "blind reversing is rate limited: no extra backup within one refill period");
    check(trapped.until(Motion::Reverse, 1500000u),
          "the backup budget returns with time, so a trap never ends in a permanent hold");
    check(trapped.drive.phase() != DrivePhase::FaultHeld, "navigation exhaustion is not a reset latch");
    trapped.cm.fill(50);
    check(trapped.until(Motion::Forward, 4000000u), "cleared trap resumes without reset");

    Robot turning(origin);
    turning.cm = {{50, 25, 50}};
    turning.run(25000000u);
    check(turning.reverseStarts == 0 && turning.leftStarts > 0 && turning.rightStarts > 0,
          "front 25 cm with both sides open: no backup, tries both eligible directions");
    check(turning.leftStarts + turning.rightStarts > kMaxTurnSegments,
          "after the short recheck the turn budget renews, so the robot keeps trying");
    turning.cm.fill(50);
    check(turning.until(Motion::Forward, 4000000u), "turn exhaustion recovers when route opens");

    // Regression from a real log: front sits at 34 cm (between the 30 cm stop and
    // 35 cm start thresholds), sides are open, pivots never see a path. Forward
    // needs front >= 35 and budgets only renew after 2 s of forward, so the old
    // code stayed in WAIT_FOR_PATH forever.
    Robot stuck(origin);
    stuck.cm = {{50, 10, 50}};
    check(stuck.until(Motion::Reverse, 2000000u), "stuck: first backup starts");
    stuck.cm[1] = 34;
    stuck.run(30000000u);
    check(stuck.reverseStarts == 1, "stuck: no extra blind reversing");
    check(stuck.leftStarts + stuck.rightStarts > kMaxTurnSegments,
          "stuck: exhausted turn budget renews after a 3 s wait, no reset needed");

    Robot sensor(origin);
    sensor.bad = 1;
    sensor.run(6000000u);
    check(sensor.last.motion == Motion::Stop && sensor.drive.phase() != DrivePhase::FaultHeld,
          "persistent sonar failure remains stopped, automatically retrying");
    sensor.bad = -1;
    check(sensor.until(Motion::Forward, 4000000u), "sensor reconfirmation restarts route without reset");
    sensor.ir = true;
    sensor.step();
    sensor.ir = false;
    sensor.run(5000000u);
    check(sensor.last.reason == StopReason::NoFloorOrIrSignalLost,
          "automatic navigation cannot clear the independent IR emergency latch");
  }
  std::puts("PASS: multi-encounter route, backup-turn, bounded waiting, sensor auto-recovery and rollover");
}