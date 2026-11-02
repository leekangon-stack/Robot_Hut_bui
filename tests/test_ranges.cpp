#include "range_bank.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool condition, const char* message) {
  if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
void confirm(RangeBank& bank, uint32_t start) {
  for (uint32_t round = 0; round < 3; ++round) {
    for (uint8_t i = 0; i < 3; ++i) {
      uint32_t t = start + round * 195000 + i * 65000;
      bank.record(i, {RangeKind::Valid, 50.0f, t}, t + 3000);
    }
  }
}
int main() {
  RangeBank bank;
  confirm(bank, 0);
  bank.acknowledgeAssessment(523000);
  check(bank.decide(Motion::Forward, 523000).motion == Motion::Forward,
        "confirmed readings permit assessed request");
  bank.record(0, {RangeKind::NoRise, 0, 585000}, 615000);
  check(bank.decide(Motion::Forward, 615000).motion == Motion::Stop,
        "T18: timeout forces requested forward to stop");
  confirm(bank, 650000);
  check(bank.health() == RangeHealth::Ready, "T19: three new readings each recover");
  check(bank.decide(Motion::TurnLeft, 1173000).reason == StopReason::AssessmentRequired,
        "T19: recovery does not resume interrupted turn");
  RangeBank stale;
  confirm(stale, 0);
  stale.acknowledgeAssessment(523000);
  check(stale.decide(Motion::Forward, 890000).motion == Motion::Forward,
        "T21 boundary: age exactly 500ms is not stale");
  check(stale.decide(Motion::Forward, 890001).motion == Motion::Stop,
        "T21: age over 500ms forces stop");
  RangeBank partial;
  confirm(partial, 0);
  partial.acknowledgeAssessment(523000);
  partial.record(0, {RangeKind::NoRise, 0, 585000}, 615000);
  for (uint8_t n = 0; n < 3; ++n) {
    const uint32_t t = 650000 + n * 195000;
    partial.record(0, {RangeKind::Valid, 50, t}, t + 3000);
    partial.record(1, {RangeKind::Valid, 50, t + 65000}, t + 68000);
    partial.record(2, {RangeKind::NoRise, 0, t + 130000}, t + 160000);
  }
  check(partial.decide(Motion::TurnRight, 1200000).motion == Motion::Stop,
        "T20: two recovered channels do not permit movement");
  partial.poll(2615000);
  check(partial.health() == RangeHealth::FaultHeld,
        "T20: repeated timeouts do not extend recovery deadline");
  confirm(partial, 2700000);
  check(partial.decide(Motion::Forward, 3223000).reason == StopReason::RangeFault,
        "T20: new valid readings do not clear held failure");
  RangeBank interrupted;
  interrupted.requireReady(100000);
  interrupted.record(0, {RangeKind::Valid, 50, 90000}, 103000);
  check(interrupted.consecutive(0) == 0,
        "T19: sample triggered before recovery cannot count");
  interrupted.record(0, {RangeKind::Valid, 50, 110000}, 113000);
  interrupted.record(0, {RangeKind::NoFall, 0, 175000}, 205000);
  check(interrupted.consecutive(0) == 0, "T20: invalid sample breaks streak");
  confirm(interrupted, 220000);
  check(interrupted.health() == RangeHealth::Ready,
        "T19: fresh streaks permit recovery after intermittent failure");
  for (uint32_t delay : {0u, 1u}) {
    RangeBank deadline;
    deadline.requireReady(1000);
    for (uint8_t n = 0; n < 3; ++n) {
      for (uint8_t i = 0; i < 3; ++i) {
        if (n == 2 && i == 2) continue;
        const uint32_t t = 1500000 + n * 150000 + i * 65000;
        deadline.record(i, {RangeKind::Valid, 50, t}, t + 3000);
      }
    }
    deadline.record(2, {RangeKind::Valid, 50, 1998000}, 2001000 + delay);
    check(deadline.health() == (delay == 0 ? RangeHealth::Ready : RangeHealth::FaultHeld),
          "recovery at exact deadline accepted, one microsecond late rejected");
  }
  RangeBank rollover;
  rollover.requireReady(0xffff0000u);
  confirm(rollover, 0xffff1000u);
  check(rollover.health() == RangeHealth::Ready, "recovery survives micros rollover");
  std::puts("PASS: T18-T21 recovery, freshness, streaks and held failure");
}
