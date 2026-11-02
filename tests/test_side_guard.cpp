#include "boot_drive.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
int failures = 0;
void expect(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); ++failures; }
}
void require(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "SETUP FAIL: %s\n", message); std::exit(1); }
}
struct Robot {
  RangeBank bank{true};
  BootDrive drive;
  uint32_t now;
  explicit Robot(uint32_t origin = 0, bool enableReverse = true)
      : drive(bank, enableReverse), now(origin) {
    drive.begin(origin);
    sweep(origin + 4300000u, 50, 50, 50, 3);
    now = origin + 5000000u;
    require(tick().motion == Motion::Forward, "clear startup");
  }
  Decision tick(bool ir = false) { return drive.tick(ir, now); }
  bool resumesCorrectly() {
    const auto motion = tick().motion;
    if (drive.reverseSegments() > 0)
      return motion == Motion::TurnLeft || motion == Motion::TurnRight;
    return motion == Motion::Forward;
  }
  void sweep(uint32_t start, float l, float c, float r, int count = 1) {
    const float cm[] = {l, c, r};
    for (int n = 0; n < count; ++n) for (uint8_t ch = 0; ch < 3; ++ch) {
      const uint32_t at = start + n * 195000u + ch * 65000u;
      now = at + 1000u;
      bank.record(ch, {RangeKind::Valid, cm[ch], at}, now);
    }
  }
  Decision sample(uint8_t ch, float cm) {
    now += 10000u;
    bank.record(ch, {RangeKind::Valid, cm, now - 1000u}, now);
    return tick();
  }
  void start(Motion motion) {
    if (motion == Motion::Forward) return;
    const float front = motion == Motion::Reverse ? 10 : 20;
    sample(1, front);
    const float left = motion == Motion::TurnRight ? 20.0f : 50.0f;
    const float right = motion == Motion::TurnLeft ? 20.0f : 50.0f;
    const auto begin = now;
    uint8_t channel = 0;
    const float cm[] = {left, front, right};
    for (uint32_t offset = 1000; offset < 2000000u; offset += 65000u) {
      const auto at = begin + offset;
      now = at + 1000u;
      bank.record(channel, {RangeKind::Valid, cm[channel], at}, now);
      if (tick().motion == motion) break;
      channel = static_cast<uint8_t>((channel + 1) % 3);
    }
    require(tick().motion == motion, "movement before side obstacle");
  }
  void hold(uint32_t duration, float l, float c, float r) {
    const float cm[] = {l, c, r};
    const auto begin = now;
    uint8_t ch = 0;
    for (uint32_t offset = 1000; offset < duration; offset += 65000u) {
      const uint32_t at = begin + offset;
      now = at + 1000u;
      bank.record(ch, {RangeKind::Valid, cm[ch], at}, now);
      expect(tick().motion == Motion::Stop, "side obstacle must keep all motion stopped");
      ch = static_cast<uint8_t>((ch + 1) % 3);
    }
  }
};
int main() {
  for (Motion motion : {Motion::Forward, Motion::TurnLeft, Motion::TurnRight, Motion::Reverse}) {
    for (uint8_t side : {0, 2}) {
      for (float cm : {3.0f, 15.0f}) {
        Robot r;
        r.start(motion);
        const auto d = r.sample(side, cm);
        expect(d.motion == Motion::Stop, "either side <=15 must interrupt every movement");
        if (d.motion != Motion::Stop) continue;
        const auto turns = r.drive.turnSegments();
        const auto reverses = r.drive.reverseSegments();
        r.hold(2400000u, side == 0 ? cm : 50, 10, side == 2 ? cm : 50);
        expect(r.drive.turnSegments() == turns && r.drive.reverseSegments() == reverses,
               "blocked side cannot start extra turns or reverse pulses");
        for (float clear : {15.1f, 17.9f, 18.0f}) {
          r.hold(260000u, side == 0 ? clear : 50, 10, side == 2 ? clear : 50);
        }
        r.sweep(r.now + 1000u, 50, 50, 50);
        expect(r.resumesCorrectly(),
               "clear sides and fresh clear front allow reassessment with pending turn preserved");
      }
    }
  }
  for (bool enableReverse : {false, true}) {
    for (uint8_t side : {0, 2}) {
      Robot boundary(0, enableReverse);
      expect(boundary.sample(side, 15).motion == Motion::Stop,
             "side guard also applies when reverse is disabled");
      boundary.hold(400000u, side == 0 ? 18 : 50, 50, side == 2 ? 18 : 50);
      boundary.sweep(boundary.now + 1000u, side == 0 ? 18.1f : 50, 50,
                     side == 2 ? 18.1f : 50);
      expect(boundary.resumesCorrectly(),
             "exactly18 holds, just above18 permits fresh forward or required post-backup turn");
    }
  }
  Robot disabled(0, false);
  disabled.sample(0, 3);
  expect(disabled.sample(1, 10).reason == StopReason::FrontTooClose, "front emergency must latch during side hold");
  disabled.sweep(disabled.now + 1000u, 50, 50, 50, 3);
  expect(disabled.tick().reason == StopReason::FrontTooClose, "clearing side cannot erase front emergency");
  Robot old;
  old.start(Motion::Reverse);
  old.sample(0, 3);
  const auto stopped = old.now;
  old.sweep(stopped + 1000u, 50, 50, 50);
  old.now = stopped + kSettleUs - 1;
  expect(old.tick().motion == Motion::Stop, "no side release before complete settling");
  ++old.now;
  expect(old.tick().motion == Motion::Stop, "pre-settle clear echoes cannot release side stop");
  old.sample(0, 50);
  expect(old.tick().motion == Motion::Stop, "one new clear side is not a fresh full sweep");
  old.sweep(old.now + 1000u, 50, 50, 50);
  expect(old.resumesCorrectly(), "new full sweep releases side stop");

  Robot recovery;
  recovery.start(Motion::Reverse);
  recovery.sample(2, 3);
  recovery.now += 1000u;
  recovery.bank.record(0, {RangeKind::NoRise, 0, recovery.now}, recovery.now);
  expect(recovery.tick().motion == Motion::Stop, "sensor fault during side stop");
  recovery.sweep(recovery.now + 1000u, 50, 10, 17, 3);
  expect(recovery.tick().motion == Motion::Stop, "recovery cannot erase side clearance hysteresis");
  expect(recovery.tick(true).reason == StopReason::NoFloorOrIrSignalLost,
         "IR overrides side stop and recovery");
  recovery.sweep(recovery.now + 1000u, 50, 50, 50);
  expect(recovery.tick().motion == Motion::Stop, "clear side cannot erase held IR fault");

  Robot wrapped(0xffffffffu - 5360000u);
  wrapped.start(Motion::Reverse);
  wrapped.sample(2, 3);
  wrapped.hold(400000u, 50, 10, 3);
  wrapped.sweep(wrapped.now + 1000u, 50, 50, 50);
  expect(wrapped.resumesCorrectly(), "side release survives micros rollover");
  Robot longWait;
  longWait.start(Motion::Reverse);
  longWait.sample(0, 3);
  longWait.hold(0x80000000u + 300000u, 3, 10, 50);
  longWait.sweep(longWait.now + 1000u, 50, 50, 50);
  expect(longWait.resumesCorrectly(),
         "side release works after more than35 minutes blocked with fresh sonar");
  if (failures) { std::fprintf(stderr, "%d side guard failures\n", failures); return 1; }
  std::puts("PASS: all-direction side stop, hysteresis, fresh release, fault priority and rollover");
}
