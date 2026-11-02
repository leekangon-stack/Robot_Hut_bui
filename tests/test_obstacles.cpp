#include "boot_drive.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
struct Robot {
  RangeBank bank{true};
  BootDrive drive;
  uint32_t now = 4300000;
  explicit Robot(bool enableReverse = true) : drive(bank, enableReverse) {
    drive.begin(0);
    for (int n = 0; n < 3; ++n) {
      for (uint8_t i = 0; i < 3; ++i) {
        bank.record(i, {RangeKind::Valid, 50, now}, now + 1000);
        now += 65000;
      }
    }
    now = 5000000;
    check(drive.tick(false, now).motion == Motion::Forward, "clear path starts");
  }
  Decision sample(uint8_t channel, float cm) {
    now += 10000;
    bank.record(channel, {RangeKind::Valid, cm, now}, now + 1000);
    return drive.tick(false, now + 1000);
  }
};
int main() {
  for (float cm : {25.0f, 29.9f, 30.0f, 30.1f, 34.9f, 35.0f}) {
    Robot r;
    const auto decision = r.sample(1, cm);
    check(decision.motion == (cm <= 30 ? Motion::Stop : Motion::Forward),
          "T04: running front boundary30, one new near sample stops immediately");
    if (cm <= 30) check(decision.reason == StopReason::PathBlocked,
                       "T04: ordinary obstacle is temporary stop");
  }
  for (uint8_t side : {0, 2}) {
    for (float cm : {14.9f, 15.0f, 15.1f}) {
      Robot r;
      check(r.sample(side, cm).motion == (cm <= 15 ? Motion::Stop : Motion::Forward),
            "T05: left and right boundary15 stops on first sample");
    }
    Robot r;
    check(r.sample(side, 3).reason == StopReason::SideBlocked,
          "T05: side below10 does not latch front-too-close fault");
  }
  for (float cm : {9.9f, 10.0f, 10.1f}) {
    Robot r(false);  // Explicitly disabled reverse retains the old hard-stop policy.
    check(r.sample(1, cm).reason == (cm <= 10 ? StopReason::FrontTooClose :
                                               StopReason::PathBlocked),
          "T26: exact10 holds fault; immediately above10 is temporary");
    if (cm <= 10) {
      check(r.sample(1, 50).reason == StopReason::FrontTooClose,
            "T26/T28: clear front does not erase held fault");
      check(r.drive.tick(true, r.now + 2000).reason == StopReason::NoFloorOrIrSignalLost,
            "IR has priority over held front fault");
    }
  }
  Robot r(false);  // Isolate pivot hysteresis; backup-first is covered by autonomy tests.
  r.sample(1, 30);
  // One complete new sweep, front in the deadband, then repeated oscillation.
  r.sample(0, 50); r.sample(2, 50);
  for (float cm : {30.1f, 29.9f, 30.0f, 32.0f, 34.9f, 31.0f}) {
    check(r.sample(1, cm).motion != Motion::Forward,
          "T29: after stop, below35 never starts forward; CV05 may turn");
  }
  // An opening needs two distinct clear front echoes before ending the pivot.
  check(r.sample(1, 35).motion != Motion::Stop, "first clear sample keeps pivot running");
  check(r.sample(1, 35).motion != Motion::Stop, "second early sample cannot bypass minimum pivot");
  Decision pivot{Motion::TurnLeft, StopReason::None};
  const auto observed = r.now;
  while (pivot.motion != Motion::Stop && r.now - observed < kTurnMaxUs) {
    r.sample(0, 50); r.sample(2, 50);
    pivot = r.sample(1, 35);
  }
  check(pivot.motion == Motion::Stop && r.drive.phase() == DrivePhase::Settling,
        "T29: fresh clear stream ends pivot and settles before forward");
  r.now += kSettleUs;
  r.sample(0, 50); r.sample(2, 50);
  check(r.sample(1, 35).motion == Motion::Forward,
        "T29: exactly35 with fresh post-stop side data permits start");
  check(r.sample(1, 32).motion == Motion::Forward,
        "T29: newly running uses30 stop threshold, not35 start threshold");
  std::puts("PASS: T04/T05/T26/T29 boundaries, first sample stop and hysteresis");
}
