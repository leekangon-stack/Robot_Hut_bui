// Host tests for the phone control logic (remote_control.hpp, 2026-11-29).
#include "remote_control.hpp"
#include <cstdio>
#include <cstdlib>

using namespace robot;
static void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

namespace {
struct Bench {
  RemoteInbox in;
  RemoteControl rc;
  uint32_t now = 1000;
  Motion applied = Motion::Stop;
  Bench() { rc.update(in, now); }
  RemoteAction tick() {
    now += 1000;
    const RemoteAction a = rc.update(in, now);
    applied = rc.mode() == RemoteMode::Paused ? rc.manual(in, now) : Motion::Stop;
    rc.applied(applied, now);
    return a;
  }
  void hold(Motion m) { in.drive = m; in.driveUs = now; }
};
}  // namespace

static void modes() {
  Bench b;
  check(b.rc.mode() == RemoteMode::Auto && b.tick() == RemoteAction::None, "starts in auto, no action");
  ++b.in.pause;
  check(b.tick() == RemoteAction::Pause && b.rc.mode() == RemoteMode::Paused, "pause");
  ++b.in.resume;
  check(b.tick() == RemoteAction::Resume && b.rc.mode() == RemoteMode::Auto,
        "resume without manual driving continues the lane");
  ++b.in.estop;
  check(b.tick() == RemoteAction::EStop && b.rc.mode() == RemoteMode::EStop, "e-stop");
  ++b.in.resume;
  check(b.tick() == RemoteAction::None && b.rc.mode() == RemoteMode::EStop,
        "resume does not leave an e-stop");
  b.hold(Motion::Forward);
  for (int i = 0; i < 50; ++i) { b.in.driveUs = b.now; b.tick(); }
  check(b.applied == Motion::Stop && b.rc.mode() == RemoteMode::EStop, "manual drive locked in e-stop");
  b.hold(Motion::Stop);
  ++b.in.pause;
  check(b.tick() == RemoteAction::None && b.rc.mode() == RemoteMode::Paused,
        "pause unlocks an e-stop for manual driving, without driving");
  ++b.in.estop;
  ++b.in.run;
  check(b.tick() == RemoteAction::EStop, "e-stop wins over run pressed at the same time");
  ++b.in.run;
  check(b.tick() == RemoteAction::Restart && b.rc.mode() == RemoteMode::Auto, "run = restart");
}

static void manualDrive() {
  Bench b;
  b.hold(Motion::Forward);
  check(b.tick() == RemoteAction::Pause && b.rc.mode() == RemoteMode::Paused,
        "manual button while running pauses the zigzag first");
  check(b.applied == Motion::Forward, "then drives forward while held");
  for (int i = 0; i < 250; ++i) {
    if (i % 80 == 0) b.in.driveUs = b.now;  // page repeats every 80 ms
    b.tick();
    check(b.applied == Motion::Forward, "held button keeps driving");
  }
  b.tick();
  uint32_t stopAfter = 0;
  for (uint32_t i = 0; i < 400 && b.applied == Motion::Forward; ++i) { b.tick(); ++stopAfter; }
  check(b.applied == Motion::Stop && b.now - b.in.driveUs <= kRemoteHoldUs + 2000u,
        "no message for 0.3 s: stop (lost WiFi / locked screen)");
  (void)stopAfter;
  b.hold(Motion::TurnLeft);
  b.tick();
  check(b.applied == Motion::Stop, "brake before a different motion");
  for (int i = 0; i < 160; ++i) { b.in.driveUs = b.now; b.tick(); }
  check(b.applied == Motion::TurnLeft, "pivot after the brake");
  b.hold(Motion::TurnRight);
  b.tick();
  check(b.applied == Motion::Stop, "left -> right: stop first");
  b.hold(Motion::Stop);
  b.tick();
  check(b.applied == Motion::Stop, "release = stop at once");
  ++b.in.resume;
  check(b.tick() == RemoteAction::Restart, "resume after manual driving = new zigzag from here");
}

static void reversePulse() {
  Bench b;
  ++b.in.pause;
  b.tick();
  b.tick();
  ++b.in.reverse;
  b.tick();
  check(b.applied == Motion::Reverse && b.rc.bounded(), "one press: reverse pulse with a deadline");
  uint32_t ms = 1;
  while (b.applied == Motion::Reverse && ms < 1000) { b.tick(); ++ms; }
  check(ms >= 190 && ms <= kRemoteReverseUs / 1000, "pulse ~200 ms, then stops by itself");
  check(!b.rc.bounded(), "no deadline after the pulse");
  for (int i = 0; i < 500; ++i) b.tick();
  check(b.applied == Motion::Stop, "holding the reverse button does not repeat the pulse");
  b.hold(Motion::Forward);
  b.tick();
  check(b.applied == Motion::Forward, "forward after the reverse (braked long enough)");
  ++b.in.reverse;
  b.tick();
  check(b.applied == Motion::Stop, "reverse pressed while driving forward: stop first");
  b.hold(Motion::Stop);
  for (int i = 0; i < 160 && b.applied != Motion::Reverse; ++i) b.tick();
  check(b.applied == Motion::Reverse, "the pulse follows after the brake");
  ++b.in.estop;
  b.tick();
  check(b.applied == Motion::Stop && !b.rc.bounded(), "e-stop cuts a running pulse");
}

static void cliffBlocksForward() {
  Bench b;
  ++b.in.pause;
  b.tick();
  b.rc.noteCliff();
  b.hold(Motion::Forward);
  for (int i = 0; i < 300; ++i) { b.in.driveUs = b.now; b.tick(); }
  check(b.applied == Motion::Stop, "after a floor edge: no forward");
  b.hold(Motion::TurnLeft);
  for (int i = 0; i < 300; ++i) { b.in.driveUs = b.now; b.tick(); }
  check(b.applied == Motion::TurnLeft && !b.rc.forwardBlocked(), "a pivot unlocks forward");
}

static void lockAndGate() {
  ControlLock lock;
  check(!lock.touch(0, 0), "no page id: no control");
  check(lock.touch(11, 1000), "first page takes control");
  check(!lock.touch(22, 2000), "second page only watches");
  check(lock.touch(11, 4000000u), "owner keeps control while it sends");
  check(!lock.touch(22, 4000000u + kRemoteLockUs - 1000u), "still locked within 5 s");
  check(lock.touch(22, 4000000u + kRemoteLockUs), "silent owner for 5 s: another page takes over");
  check(!lock.touch(11, 4000000u + kRemoteLockUs + 1000u), "the old page now only watches");

  check(gateManual(Motion::Forward, 50, 60, 50) == Motion::Forward, "free: forward");
  check(gateManual(Motion::Forward, 50, kZzFrontStopCm, 50) == Motion::Stop, "front at lane stop: no forward");
  check(gateManual(Motion::Forward, 12, 60, 50) == Motion::Stop, "side too close: no forward");
  check(gateManual(Motion::TurnLeft, 9, 60, 50) == Motion::Stop, "left corner too close: no left pivot");
  check(gateManual(Motion::TurnRight, 9, 60, 50) == Motion::TurnRight, "right pivot away from it");
  check(gateManual(Motion::Reverse, 2, 2, 2) == Motion::Reverse, "reverse is a bounded blind pulse");
}

int main() {
  modes();
  manualDrive();
  reversePulse();
  cliffBlocksForward();
  lockAndGate();
  std::puts("PASS: phone control (e-stop, run/pause/resume, hold-to-drive + 0.3 s dead-man, brake, "
            "reverse pulse, cliff lock, one controlling phone, sonar gate)");
}
