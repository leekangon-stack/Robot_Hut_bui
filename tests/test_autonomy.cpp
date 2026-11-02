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
        check(reverseStarts > 0, "normal blocked encounter backs up before its first turn");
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
    noPivotRoom.run(8000000u);
    check(noPivotRoom.last.motion == Motion::Stop && noPivotRoom.reverseStarts == 1,
          "no eligible turn holds instead of advancing or repeating backup with clear front");
    noPivotRoom.cm[0] = 50;
    bool eligibleTurn = false;
    for (unsigned i = 0; i < 4000; ++i) {
      noPivotRoom.step();
      check(noPivotRoom.last.motion != Motion::Forward, "new side opening still requires turn first");
      if (noPivotRoom.last.motion == Motion::TurnLeft) { eligibleTurn = true; break; }
    }
    check(eligibleTurn, "side opening releases pending turn automatically");
    Robot route(origin);
    for (unsigned encounter = 0; encounter < 4; ++encounter) {
      const bool right = encounter % 2 != 0;
      route.cm = right ? std::array<float, 3>{{20, 25, 50}} : std::array<float, 3>{{50, 25, 20}};
      const auto reverses = route.reverseStarts;
      check(route.until(Motion::Reverse, 2000000u), "ordinary obstacle initiates backup");
      // At25cm the old reverse release threshold must not end this backup immediately.
      route.run(100000u);
      check(route.last.motion == Motion::Reverse, "25cm still allows the short backup to finish");
      check(route.until(right ? Motion::TurnRight : Motion::TurnLeft, 2000000u),
            "backup commits to the selected turn");
      check(route.reverseStarts == reverses + 1, "one backup, not a repeated backup loop");
      route.cm.fill(50);
      check(route.until(Motion::Forward, 1500000u), "opening resumes forward automatically");
      route.run(2200000u);
      check(route.drive.reverseSegments() == 0 && route.drive.turnSegments() == 0,
            "continuous forward renews encounter budgets");
    }
    Robot trapped(origin);
    trapped.cm = {{50, 10, 50}};
    trapped.run(15000000u);
    check(trapped.reverseStarts == 2 && trapped.last.motion == Motion::Stop,
          "persistent trap cannot turn auto retry into unlimited blind reversing");
    check(trapped.drive.phase() != DrivePhase::FaultHeld, "navigation exhaustion is not a reset latch");
    trapped.cm.fill(50);
    check(trapped.until(Motion::Forward, 4000000u), "cleared trap resumes without reset");

    Robot turning(origin);
    turning.cm = {{50, 25, 50}};
    turning.run(25000000u);
    check(turning.reverseStarts == 2 && turning.leftStarts > 0 && turning.rightStarts > 0,
          "stuck navigation backs up within budget and tries both eligible directions");
    check(turning.leftStarts + turning.rightStarts == kMaxTurnSegments,
          "automatic rechecks do not replenish turn budget while still trapped");
    turning.cm.fill(50);
    check(turning.until(Motion::Forward, 4000000u), "turn exhaustion recovers when route opens");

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
