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
  uint32_t now;
  explicit Robot(uint32_t start = 0, bool enableReverse = false)
      : drive(bank, enableReverse), now(start) { drive.begin(start); }
  void sweep(uint32_t start, float left, float front, float right, int count = 1) {
    const float cm[] = {left, front, right};
    for (int n = 0; n < count; ++n) {
      for (uint8_t i = 0; i < 3; ++i) {
        const auto t = start + static_cast<uint32_t>(n) * 195000u + i * 65000u;
        bank.record(i, {RangeKind::Valid, cm[i], t}, t + 1000u);
        now = t + 1000u;
      }
    }
  }
  Decision tick(uint32_t at, bool ir = false) { now = at; return drive.tick(ir, at); }
  // Realistic round-robin sonar stream (one channel per65ms), ticking after each sample.
  Decision stream(uint32_t from, uint32_t until, float left, float front, float right) {
    const float cm[] = {left, front, right};
    Decision d{Motion::Stop, StopReason::None};
    uint8_t ch = 0;
    for (uint32_t t = from; static_cast<int32_t>(until - (t + 1000u)) > 0; t += 65000u) {
      bank.record(ch, {RangeKind::Valid, cm[ch], t}, t + 1000u);
      d = tick(t + 1000u);
      ch = static_cast<uint8_t>((ch + 1) % 3);
    }
    return d;
  }
  // Keep the path blocked for the whole pivot so it ends at the maximum duration.
  void finishTurn(uint32_t start, float left, float front, float right) {
    stream(start + 10000u, start + kTurnMaxUs, left, front, right);
    check(tick(start + kTurnMaxUs).motion == Motion::Stop &&
          drive.phase() == DrivePhase::Settling, "blocked pivot ends at maximum duration");
  }
  void boot(float left, float front, float right) {
    sweep(4300000, left, front, right, 3);
    check(tick(4999999).motion == Motion::Stop, "T03: no motion before5s");
    check(tick(5000000).motion == Motion::Stop, "T03: blocked boot first assesses stopped");
  }
};
int main() {
  // A single clear echo must not turn a pivot into a tiny pulse.
  for (uint32_t origin : {0u, 0xffff0000u - 5141000u}) {
    for (bool rightTurn : {false, true}) {
      Robot pulse(origin);
      const float left = rightTurn ? 20.0f : 50.0f;
      const float right = rightTurn ? 50.0f : 20.0f;
      const auto motion = rightTurn ? Motion::TurnRight : Motion::TurnLeft;
      pulse.sweep(origin + 4300000u, left, 20, right, 3);
      pulse.tick(origin + 5000000u);
      pulse.sweep(origin + 5010000u, left, 20, right);
      check(pulse.tick(pulse.now).motion == motion, "confirmation: pivot starts");
      const auto start = pulse.now;
      const auto sample = [&](uint32_t elapsed, float front) {
        const auto at = start + elapsed;
        pulse.bank.record(0, {RangeKind::Valid, left, at}, at + 1000u);
        pulse.bank.record(1, {RangeKind::Valid, front, at}, at + 1000u);
        pulse.bank.record(2, {RangeKind::Valid, right, at}, at + 1000u);
        return pulse.tick(at + 1000u);
      };
      check(sample(10000u, 50).motion == motion,
            "single clear echo at11ms must not cut pivot into a short pulse");
      for (uint32_t elapsed = 12000u; elapsed < 200000u; elapsed += 1000u)
        check(pulse.tick(start + elapsed).motion == motion,
              "rereading one echo must not count as another confirmation");
      check(sample(205000u, 20).motion == motion,
            "blocked front cancels the pending clear confirmation");
      check(sample(400000u, 35).motion == motion,
            "clear after blocked is only first confirmation");
      check(sample(595000u, 35).motion == motion,
            "two clear echoes must not bypass the longer minimum");
      check(sample(kTurnMinUs - 2000u, 35).motion == motion,
            "pivot stays energized immediately before minimum");
      check(pulse.tick(start + kTurnMinUs).motion == Motion::Stop &&
            pulse.drive.phase() == DrivePhase::Settling,
            "two distinct consecutive clear echoes finish pivot, including rollover");
    }
  }
  Robot r;
  r.boot(40, 20, 20);
  check(r.tick(5000001).motion == Motion::Stop,
        "T03: pre-boot measurements cannot start a turn");
  r.sweep(5010000, 40, 20, 20);
  check(r.tick(r.now).motion == Motion::TurnLeft,
        "T06: fresh post-stop sweep selects sole eligible left side");
  const uint32_t turnStart = r.now;
  check(r.stream(turnStart + 10000, turnStart + kTurnMaxUs, 40, 20, 20).motion ==
        Motion::TurnLeft, "continuous pivot keeps turning while path stays blocked");
  check(r.tick(turnStart + kTurnMaxUs - 1).motion == Motion::TurnLeft,
        "continuous pivot continues just before maximum duration");
  check(r.tick(turnStart + kTurnMaxUs).motion == Motion::Stop &&
        r.drive.phase() == DrivePhase::Settling,
        "continuous pivot stops at maximum duration without waiting for an echo");
  const uint32_t settle = turnStart + kTurnMaxUs;
  r.sweep(settle + 10000, 40, 50, 40);
  check(r.tick(settle + kSettleUs - 1).motion == Motion::Stop,
        "T12: hold stopped for full settling after turn");
  check(r.tick(settle + kSettleUs).motion == Motion::Stop,
        "T12: clear samples triggered before settling deadline cannot restart");
  r.sweep(settle + kSettleUs + 1000, 40, 50, 40);
  check(r.tick(r.now).motion == Motion::Forward,
        "T14: new clear sweep after settling permits forward");

  Robot open;
  open.boot(40, 20, 20);
  open.sweep(5010000, 40, 20, 20);
  check(open.tick(open.now).motion == Motion::TurnLeft, "open: turn starts");
  const uint32_t openStart = open.now;
  open.bank.record(1, {RangeKind::Valid, 50, openStart - 500}, openStart + 20000);
  check(open.tick(openStart + 20000).motion == Motion::TurnLeft,
        "front echo triggered before the pivot cannot end it");
  check(open.stream(openStart + 30000, openStart + 390000, 40, 20, 20).motion ==
        Motion::TurnLeft, "open: still turning while blocked");
  open.bank.record(1, {RangeKind::Valid, 35, openStart + 400000}, openStart + 401000);
  check(open.tick(openStart + 401000).motion == Motion::TurnLeft,
        "one clear front sample does not finish pivot");
  open.bank.record(0, {RangeKind::Valid, 40, openStart + 530000}, openStart + 531000);
  open.bank.record(1, {RangeKind::Valid, 35, openStart + 595000}, openStart + 596000);
  check(open.tick(openStart + 596000).motion == Motion::TurnLeft,
        "second clear echo before minimum cannot stop pivot");
  open.bank.record(2, {RangeKind::Valid, 40, openStart + 660000}, openStart + 661000);
  check(open.tick(openStart + kTurnMinUs - 1).motion == Motion::TurnLeft,
        "clear opening still holds pivot until minimum");
  check(open.tick(openStart + kTurnMinUs).motion == Motion::Stop &&
        open.drive.phase() == DrivePhase::Settling,
        "continuous pivot stops on second distinct clear front sample");
  open.sweep(openStart + kTurnMinUs + kSettleUs + 1000, 40, 35, 40);
  check(open.tick(open.now).motion == Motion::Forward,
        "seen path is confirmed by fresh post-settle sweep before forward");

  struct Choice { float left, right; Motion want; };
  for (auto c : {Choice{20, 30, Motion::TurnRight}, Choice{30, 30, Motion::TurnLeft},
                 Choice{30, 35, Motion::TurnLeft}, Choice{30, 35.1f, Motion::TurnRight},
                 Choice{40, 30, Motion::TurnLeft}}) {
    Robot choice;
    choice.boot(c.left, 20, c.right);
    choice.sweep(5010000, c.left, 20, c.right);
    check(choice.tick(choice.now).motion == c.want,
          "T07/T08/T09: side30 inclusive, difference5 ties left, wider otherwise");
  }
  Robot keep;
  keep.boot(30, 20, 20);
  keep.sweep(5010000, 30, 20, 20);
  check(keep.tick(keep.now).motion == Motion::TurnLeft, "initial left turn");
  auto start = keep.now;
  keep.finishTurn(start, 30, 20, 20);
  keep.sweep(start + kTurnMaxUs + kSettleUs + 1000, 30, 20, 90);
  check(keep.tick(keep.now).motion == Motion::TurnLeft,
        "T10: retain eligible old direction even when other side becomes wider");
  start = keep.now;
  keep.finishTurn(start, 30, 20, 90);
  keep.sweep(start + kTurnMaxUs + kSettleUs + 1000, 29.9f, 20, 30);
  check(keep.tick(keep.now).motion == Motion::TurnRight,
        "T10: reselect when old side falls below30");
  Robot trapped(0, false);  // Optional no-reverse policy still holds NO_ESCAPE.
  trapped.boot(29.9f, 20, 29.9f);
  trapped.sweep(5010000, 29.9f, 20, 29.9f);
  check(trapped.tick(trapped.now).motion == Motion::Stop &&
        trapped.drive.phase() == DrivePhase::WaitForPath,
        "no eligible side waits without blind motion");
  trapped.sweep(5210000, 50, 50, 50);
  check(trapped.tick(trapped.now).motion == Motion::Stop,
        "path wait observes retry interval before reassessment");
  for (uint8_t side : {0, 2}) {
    Robot early;
    early.boot(side == 0 ? 40 : 20, 20, side == 2 ? 40 : 20);
    early.sweep(5010000, side == 0 ? 40 : 20, 20, side == 2 ? 40 : 20);
    early.tick(early.now);
    const uint32_t s = early.now;
    early.bank.record(side, {RangeKind::Valid, 15, s + 10000}, s + 11000);
    check(early.tick(s + 11000).motion == Motion::Stop &&
          early.drive.phase() == DrivePhase::Settling,
          "T13: chosen side exactly15 interrupts either turn before deadline");
    check(early.tick(s + 11000 + kSettleUs - 1).motion == Motion::Stop,
          "T13: early stop starts its own settling window");
  }
  Robot limit;
  limit.boot(40, 20, 20);
  limit.sweep(5010000, 40, 20, 20);
  check(limit.tick(limit.now).motion == Motion::TurnLeft, "bounded turn1");
  for (int segment = 2; segment <= 8; ++segment) {
    const auto s = limit.now;
    limit.finishTurn(s, 40, 20, 20);
    limit.sweep(s + kTurnMaxUs + kSettleUs + 1000, 40, 20, 20);
    check(limit.tick(limit.now).motion == Motion::TurnLeft, "bounded turns2..8");
  }
  const auto eighth = limit.now;
  limit.finishTurn(eighth, 40, 20, 20);
  limit.sweep(eighth + kTurnMaxUs + kSettleUs + 1000, 40, 20, 20);
  check(limit.tick(limit.now).motion == Motion::Stop &&
        limit.drive.phase() == DrivePhase::WaitForPath,
        "bounded safety guard: never begin ninth blocked turn");
  Robot resetCount;
  resetCount.boot(40, 20, 20);
  resetCount.sweep(5010000, 40, 20, 20);
  resetCount.tick(resetCount.now);
  const auto turn = resetCount.now;
  resetCount.finishTurn(turn, 40, 20, 20);
  resetCount.sweep(turn + kTurnMaxUs + kSettleUs + 1000, 50, 50, 50);
  check(resetCount.tick(resetCount.now).motion == Motion::Forward, "clear after turn");
  const auto forward = resetCount.now;
  resetCount.sweep(forward + 1000, 50, 50, 50, 10);
  resetCount.tick(forward + 1999999);
  check(resetCount.drive.turnSegments() == 1, "count not cleared before2s forward");
  resetCount.tick(forward + 2000000);
  check(resetCount.drive.turnSegments() == 0 &&
        resetCount.drive.turnDirection() == Motion::Stop,
        "bounded guard resets count and direction only after2s continuous forward");
  for (bool duringSettle : {false, true}) {
    Robot ir;
    ir.boot(40, 20, 20);
    ir.sweep(5010000, 40, 20, 20);
    ir.tick(ir.now);
    const auto s = ir.now;
    if (duringSettle) ir.finishTurn(s, 40, 20, 20);
    const auto at = s + (duringSettle ? kTurnMaxUs + 100000u : 10000u);
    check(ir.tick(at, true).reason == StopReason::NoFloorOrIrSignalLost,
          "T16/T17: IR interrupts turning and settling immediately");
    ir.sweep(at + 1000, 50, 50, 50);
    check(ir.tick(ir.now).motion == Motion::Stop &&
          ir.drive.phase() == DrivePhase::FaultHeld,
          "T16/T17: LOW and clear sonar cannot erase IR latch");
  }
  Robot recovered;
  recovered.boot(40, 20, 20);
  recovered.sweep(5010000, 40, 20, 20);
  recovered.tick(recovered.now);
  const auto interrupted = recovered.now;
  recovered.bank.record(0, {RangeKind::NoFall, 0, interrupted + 1000}, interrupted + 2000);
  check(recovered.tick(interrupted + 2000).reason == StopReason::RangeRecovering,
        "T18: bad echo aborts active turn immediately");
  recovered.sweep(interrupted + 10000, 40, 32, 50, 3);
  check(recovered.tick(recovered.now).motion == Motion::Stop,
        "T19: recovery does not resume remaining turn or advance with front32");
  check(recovered.drive.turnSegments() == 0 && recovered.drive.sensorAbortedTurns() == 1,
        "sonar-aborted turn is moved from the normal budget to its own counter");
  recovered.sweep(recovered.now + kSettleUs + 1000, 40, 35, 50);
  check(recovered.tick(recovered.now).motion == Motion::Forward,
        "T19: freshly reassessed clear path permits forward after recovery");
  Robot flaky;
  flaky.boot(40, 20, 20);
  flaky.sweep(5010000, 40, 20, 20);
  check(flaky.tick(flaky.now).motion == Motion::TurnLeft, "flaky: first turn");
  for (int n = 1; n <= 8; ++n) {
    const auto s = flaky.now;
    flaky.bank.record(0, {RangeKind::NoFall, 0, s + 1000}, s + 31000);
    check(flaky.tick(s + 31000).reason == StopReason::RangeRecovering,
          "flaky: dropout stops the pivot");
    flaky.sweep(s + 40000, 40, 20, 20, 3);
    flaky.tick(flaky.now);
    flaky.sweep(flaky.now + kSettleUs + 1000, 40, 20, 20);
    const auto d = flaky.tick(flaky.now);
    if (n < 8) {
      check(d.motion == Motion::TurnLeft, "sonar-aborted turns do not use the8-turn budget");
    } else {
      check(d.reason == StopReason::NavigationWait,
            "sonar-aborted turns are still bounded by their own cap of8");
    }
  }
  Robot close(0, false);  // Optional no-reverse policy still holds FRONT_TOO_CLOSE.
  close.boot(40, 20, 20);
  close.sweep(5010000, 40, 20, 20); close.tick(close.now);
  const auto near = close.now + 1000;
  close.bank.record(1, {RangeKind::Valid, 10, near}, near + 1000);
  check(close.tick(near + 1000).reason == StopReason::FrontTooClose,
        "T26: front10 holds fault while turning");
  const uint32_t origin = 0xffffff00u - 5141000u - kTurnMaxUs / 2;
  Robot wrapped(origin);
  wrapped.sweep(origin + 4300000u, 40, 20, 20, 3);
  wrapped.tick(origin + 5000000u);
  wrapped.sweep(origin + 5010000u, 40, 20, 20);
  check(wrapped.tick(wrapped.now).motion == Motion::TurnLeft, "turn before rollover");
  const auto edge = wrapped.now;
  wrapped.stream(edge + 10000u, edge + kTurnMaxUs, 40, 20, 20);
  check(wrapped.tick(edge + kTurnMaxUs - 1u).motion == Motion::TurnLeft &&
        wrapped.tick(edge + kTurnMaxUs).motion == Motion::Stop,
        "turn deadline survives micros rollover");
  std::puts("PASS: CV05 T03/T06-T19, continuous pivot, fresh data, priorities and bounded guards");
}
