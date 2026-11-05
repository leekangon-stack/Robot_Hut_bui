#include "boot_drive.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
struct Robot {
  RangeBank bank{true};
  BootDrive drive{bank};
  uint32_t now;
  explicit Robot(uint32_t origin = 0) : now(origin) {
    drive.begin(origin);
    sweep(origin + 4300000u, 50, 50, 50, 3);
    now = origin + 5000000u;
    check(tick().motion == Motion::Forward, "boot clear path");
  }
  Decision tick(bool ir = false) { return drive.tick(ir, now); }
  void sweep(uint32_t start, float l, float c, float r, int count = 1) {
    const float cm[] = {l, c, r};
    for (int n = 0; n < count; ++n) {
      for (uint8_t ch = 0; ch < 3; ++ch) {
        const uint32_t t = start + n * 195000u + ch * 65000u;
        now = t + 1000u;
        bank.record(ch, {RangeKind::Valid, cm[ch], t}, now);
      }
    }
  }
  Decision front(float cm) {
    now += 10000u;
    bank.record(1, {RangeKind::Valid, cm, now - 1000u}, now);
    return tick();
  }
  void freshAfterSettle(float l, float c, float r) {
    const uint32_t stop = now;
    // Sonar continues running during the brake interval on real hardware.
    sweep(stop + 1000u, l, c, r);
    sweep(stop + kSettleUs + 1000u, l, c, r);
  }
  void startCloseReverse(float cm = 10) {
    check(front(cm).motion == Motion::Stop && drive.phase() == DrivePhase::Settling,
          "near obstacle first stops and settles");
    freshAfterSettle(50, cm, 50);
    check(tick().motion == Motion::Reverse, "fresh close obstacle starts reverse");
  }
};
int main() {
  for (float cm : {2.0f, 9.9f, 10.0f, 17.9f, 18.0f, 18.1f}) {
    Robot r;
    r.front(cm);
    if (cm <= kReverseTriggerCm) {
      check(r.drive.phase() == DrivePhase::Settling, "reverse trigger boundary inclusive18");
      const auto stop = r.now;
      r.sweep(stop + 1000u, 50, cm, 50);
      r.now = stop + kSettleUs - 1;
      check(r.tick().motion == Motion::Stop, "full brake time before reverse");
      ++r.now;
      check(r.tick().motion == Motion::Stop, "pre-settle echoes cannot start reverse");
      r.sweep(r.now + 1000u, 50, cm, 50);
      check(r.tick().motion == Motion::Reverse, "new full sweep permits reverse");
    } else {
      r.sweep(r.now + 1000u, 50, cm, 50);
      check(r.tick().motion == Motion::Stop, "ordinary obstacle brakes before moving again");
      r.freshAfterSettle(50, cm, 50);
      check(r.tick().motion == Motion::TurnLeft,
            "above18 with an open side: turn at once, no backup");
      check(r.drive.reverseSegments() == 0, "no backup was spent on an obstacle above18");
    }
  }
  Robot pulse;
  pulse.startCloseReverse();
  const auto start = pulse.now;
  check(pulse.drive.motionBounded() &&
        pulse.drive.motionDeadlineUs() == start + kReverseMaxUs - kMotionDeadlineMarginUs,
        "controller exports original reverse deadline for motor guard");
  pulse.now = start + kReverseStopUs - 1;
  check(pulse.tick().motion == Motion::Reverse, "pulse continues before exact deadline");
  ++pulse.now;
  check(pulse.tick().motion == Motion::Stop && pulse.drive.phase() == DrivePhase::Settling,
        "pulse stops at deadline even with unchanged close echo");
  pulse.freshAfterSettle(50, 10, 50);
  check(pulse.tick().motion == Motion::Reverse && pulse.drive.reverseSegments() == 2,
        "at most second pulse allowed after stopped fresh reassessment");
  pulse.now += kReverseMaxUs;
  pulse.tick();
  pulse.freshAfterSettle(50, 10, 50);
  check(pulse.tick().reason == StopReason::NavigationWait, "third pulse forbidden");
  pulse.sweep(pulse.now + 1000u, 50, 50, 50);
  check(pulse.tick().reason == StopReason::NavigationWait, "escape limit stays stopped until next assessment");

  Robot escaped;
  escaped.startCloseReverse();
  const auto backing = escaped.now;
  escaped.bank.record(1, {RangeKind::Valid, 25, backing - 1000u}, backing + 1000u);
  escaped.now = backing + 1000u;
  check(escaped.tick().motion == Motion::Reverse, "echo triggered before reverse cannot end pulse");
  check(escaped.front(34.9f).motion == Motion::Reverse, "release hysteresis below35");
  check(escaped.front(35).motion == Motion::Stop, "new front35 stops reverse early");
  escaped.freshAfterSettle(50, 25, 20);
  check(escaped.tick().motion == Motion::TurnLeft, "reverse then select open left");
  check(escaped.front(35).motion == Motion::TurnLeft, "turn waits for another clear front sample");
  check(escaped.front(35).motion == Motion::TurnLeft,
        "two early clear samples cannot bypass minimum pivot duration");
  const auto pivot = escaped.now;
  while (escaped.drive.phase() == DrivePhase::TurningLeft && escaped.now - pivot < kTurnMaxUs) {
    escaped.sweep(escaped.now + 1000u, 50, 35, 50);
    escaped.tick();
  }
  check(escaped.drive.phase() == DrivePhase::Settling, "confirmed clear pivot completes after minimum");
  escaped.freshAfterSettle(50, 35, 50);
  check(escaped.tick().motion == Motion::Forward, "escape resumes forward after fresh clear sweep");
  check(escaped.drive.reverseSegments() == 1, "brief forward does not erase reverse budget");
  const auto forward = escaped.now;
  for (uint32_t offset = 1000; offset < 2100000; offset += 195000) {
    escaped.sweep(forward + offset, 50, 50, 50);
    escaped.tick();
  }
  check(escaped.drive.reverseSegments() == 0, "two seconds sustained forward resets reverse budget");

  Robot pocket;
  pocket.front(20);
  pocket.sweep(pocket.now + 1000u, 20, 20, 20);
  check(pocket.tick().motion == Motion::Stop, "no side clearance brakes before reverse");
  pocket.freshAfterSettle(20, 20, 20);
  check(pocket.tick().motion == Motion::Reverse, "blocked pocket uses bounded reverse");

  Robot turning;
  turning.front(30);
  turning.freshAfterSettle(50, 32, 20);
  check(turning.tick().motion == Motion::TurnLeft, "setup pivot");
  check(turning.front(18).motion == Motion::Stop &&
        turning.drive.phase() == DrivePhase::Settling, "close front interrupts pivot before reverse");
  turning.freshAfterSettle(50, 18, 20);
  check(turning.tick().motion == Motion::Reverse, "interrupted pivot can back away");

  Robot approaching;
  approaching.front(25);
  approaching.sweep(approaching.now + 1000u, 50, 10, 50);
  check(approaching.tick().motion == Motion::Stop &&
        approaching.drive.phase() == DrivePhase::Settling,
        "front becoming close during ordinary assessment still brakes before reverse");
  approaching.freshAfterSettle(50, 10, 50);
  check(approaching.tick().motion == Motion::Reverse, "assessment then full brake permits reverse");

  for (bool inReverse : {false, true}) {
    Robot ir;
    if (inReverse) ir.startCloseReverse(); else ir.front(10);
    check(ir.tick(true).reason == StopReason::NoFloorOrIrSignalLost, "IR overrides reverse or preparation");
    check(ir.tick().motion == Motion::Stop, "IR stays latched");
  }
  for (bool stale : {false, true}) {
    Robot fault;
    fault.startCloseReverse();
    if (stale) fault.now += 500001u;
    else fault.bank.record(0, {RangeKind::NoRise, 0, fault.now}, fault.now);
    check(fault.tick().reason == StopReason::RangeRecovering, "sensor loss stops reverse");
    check(fault.drive.reverseSegments() == 1, "aborted reverse still counted");
    fault.sweep(fault.now + 1000u, 50, 50, 50, 3);
    check(fault.tick().motion == Motion::Stop, "recovery settles before new motion");
    fault.freshAfterSettle(50, 50, 50);
    check(fault.tick().motion == Motion::TurnLeft,
          "recovery preserves pending turn after interrupted backup, never goes straight");
  }
  Robot wrapped(0xffffffffu - 5500000u);
  wrapped.startCloseReverse();
  const auto edge = wrapped.now;
  wrapped.now = edge + kReverseStopUs - 1;
  check(wrapped.tick().motion == Motion::Reverse, "reverse before rollover deadline");
  ++wrapped.now;
  check(wrapped.tick().motion == Motion::Stop, "reverse deadline survives micros rollover");
  std::puts("PASS: reverse boundaries, brakes, deadline, escape, retry cap, faults and rollover");
}