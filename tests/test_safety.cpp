#include "safety_interlock.hpp"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

using namespace robot;
void require(bool condition, const char* description) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", description);
    std::exit(1);
  }
}

// Drives the interlock like SafetyRuntime: 1 ms passes, the applied motion is what decide()
// gave for the planner's request.
struct Bench {
  SafetyInterlock s;
  uint32_t now;
  Motion applied = Motion::Stop;
  uint32_t reverseMs = 0;  // motor time the interlock drove backwards
  explicit Bench(uint32_t start = 1000) : now(start) { s.observeIr(false, applied, now); }
  Decision step(bool high, Motion request, uint32_t ms = 1) {
    Decision d{Motion::Stop, StopReason::None};
    for (uint32_t i = 0; i < ms; ++i) {
      now += 1000;
      s.observeIr(high, applied, now);
      d = s.decide(request);
      if (d.motion == Motion::Reverse && d.reason == StopReason::CliffRecovery) ++reverseMs;
      applied = d.motion;
    }
    return d;
  }
};

static void heldFaultBasics() {
  SafetyInterlock safety;
  safety.observeIr(true, Motion::Stop, 0);
  const auto blocked = safety.decide(Motion::Forward);
  require(blocked.motion == Motion::Stop, "T02: IR HIGH at boot blocks forward");
  require(blocked.reason == StopReason::NoFloorOrIrSignalLost,
          "T02: ambiguous floor/signal reason is observable");
  require(safety.faultWhy() == IrFaultWhy::NotDrivingForward, "standing robot: held, not a cliff");
  safety.observeIr(false, Motion::Stop, 1000);
  require(safety.decide(Motion::Forward).motion == Motion::Stop,
          "T28: LOW after HIGH does not release held stop");
  for (Motion motion : {Motion::Stop, Motion::Forward, Motion::Reverse,
                        Motion::TurnLeft, Motion::TurnRight}) {
    SafetyInterlock next;
    next.observeIr(false, motion, 0);
    require(next.decide(motion).motion == motion, "LOW passes the caller's movement request");
    next.observeIr(true, motion, 1000);  // no straight forward run behind it
    require(next.decide(motion).motion == Motion::Stop,
            "T15/T16/T17: HIGH overrides every movement request");
    require(next.fault(), "no known floor behind: held stop, no back-off");
    next.observeIr(false, Motion::Stop, 2000);
    require(next.decide(motion).reason == StopReason::NoFloorOrIrSignalLost,
            "T28: held reason survives LOW and new requests");
  }
  SafetyInterlock restarted;
  restarted.observeIr(false, Motion::Stop, 0);
  require(restarted.decide(Motion::Stop).reason == StopReason::None,
          "T27/T28 partial: new boot instance has no old fault");
}

static void cliffBackOff(uint32_t start) {
  Bench b(start);
  b.step(false, Motion::Forward, 1000);  // 1 s straight forward = ~34 cm known floor
  auto d = b.step(true, Motion::Forward);
  require(d.motion == Motion::Stop && d.reason == StopReason::CliffRecovery,
          "edge while driving forward: stop at once, back-off reason");
  require(b.s.recovering() && !b.s.fault(), "edge starts a back-off, not a held stop");
  d = b.step(true, Motion::Forward, 149);
  require(d.motion == Motion::Stop, "brakes before reversing (planner forward ignored)");
  d = b.step(true, Motion::Forward);
  require(d.motion == Motion::Reverse, "after the brake: reverse along the path");
  b.step(true, Motion::Forward, 99);
  d = b.step(false, Motion::TurnLeft, 19);
  require(d.motion == Motion::Reverse, "floor seen: confirmed for 20 ms first");
  b.step(false, Motion::TurnLeft, 291);
  d = b.step(false, Motion::TurnLeft);
  require(d.motion == Motion::Stop && d.reason == StopReason::CliffRecovery,
          "10 cm margin backed off, then stopped");
  require(b.reverseMs >= 400 && b.reverseMs <= 415, "reverse = until floor + 20 ms + margin");
  require(!b.s.takeCliff(), "planner hears about it only after the settle");
  b.step(false, Motion::TurnLeft, 149);
  d = b.step(false, Motion::TurnLeft);
  require(d.motion == Motion::TurnLeft && d.reason == StopReason::None,
          "after the settle the planner drives again");
  require(b.s.takeCliff() && !b.s.takeCliff(), "one-shot cliff notice");
  require(b.s.cliffs() == 1 && b.s.lastBackOffUs() / 1000 >= 400, "edge counted, back-off time");
}

static void stillNoFloor() {
  Bench b;
  b.step(false, Motion::Forward, 2000);
  b.step(true, Motion::Forward, 150);  // brake
  b.step(true, Motion::Forward, kCliffMaxReverseUs / 1000 + 50);
  require(b.s.fault() && b.s.faultWhy() == IrFaultWhy::StillNoFloor,
          "IR still HIGH after the back-off limit: held stop (wire off / lifted)");
  require(b.reverseMs <= kCliffMaxReverseUs / 1000 + 1, "never backs off more than 25 cm");
  require(b.step(false, Motion::Forward, 100).reason == StopReason::NoFloorOrIrSignalLost,
          "held stop survives LOW");
}

static void pathBudget() {
  Bench b;
  b.step(false, Motion::TurnLeft, 500);
  b.step(false, Motion::Stop, 200);
  b.step(false, Motion::Forward, 300);  // only ~10 cm straight since the pivot
  b.step(true, Motion::Forward, 150);
  b.step(true, Motion::Forward, 600);
  require(b.s.fault() && b.s.faultWhy() == IrFaultWhy::StillNoFloor, "budget used up: held");
  require(b.reverseMs <= 300 * 34 / 35 + 1, "back-off never longer than the straight run");

  Bench shortRun;
  shortRun.step(false, Motion::TurnRight, 300);
  shortRun.step(false, Motion::Forward, 100);
  shortRun.step(true, Motion::Forward);
  require(shortRun.s.fault() && shortRun.s.faultWhy() == IrFaultWhy::ShortPath,
          "edge right after a pivot: no known floor behind -> held stop");

  Bench stopGo;  // stop + go straight on (e.g. a sonar pause in a lane) keeps the path
  stopGo.step(false, Motion::Forward, 100);
  stopGo.step(false, Motion::Stop, 300);
  stopGo.step(false, Motion::Forward, 100);
  stopGo.step(true, Motion::Forward);
  require(stopGo.s.recovering(), "forward - stop - forward is one straight path");
}

static void notForward() {
  for (Motion m : {Motion::Reverse, Motion::TurnLeft, Motion::TurnRight}) {
    Bench b;
    b.step(false, Motion::Forward, 1000);
    b.step(false, m, 100);
    b.step(true, m);
    require(b.s.fault() && b.s.faultWhy() == IrFaultWhy::NotDrivingForward,
            "edge while turning / reversing: held stop");
  }
  Bench coast;
  coast.step(false, Motion::Forward, 1000);
  coast.step(false, Motion::Stop, 200);
  coast.step(true, Motion::Stop);
  require(coast.s.recovering(), "coasting right after a forward run: still a back-off");
  Bench standing;
  standing.step(false, Motion::Forward, 1000);
  standing.step(false, Motion::Stop, 500);
  standing.step(true, Motion::Stop);
  require(standing.s.fault() && standing.s.faultWhy() == IrFaultWhy::NotDrivingForward,
          "standing still (lifted?): held stop");
}

static void marginInterrupted() {
  Bench b;
  b.step(false, Motion::Forward, 2000);
  b.step(true, Motion::Forward, 150);
  b.step(true, Motion::Forward, 50);
  b.step(false, Motion::Forward, 100);  // in the margin
  b.step(true, Motion::Forward, 30);    // floor gone again: back to reversing
  require(b.s.state() == CliffState::Reverse, "HIGH in the margin: reverse again");
  b.step(false, Motion::Forward, 400);
  b.step(false, Motion::Forward, 200);
  require(b.s.state() == CliffState::Clear && b.s.takeCliff(), "finished after a new margin");
  require(b.reverseMs <= kCliffMaxReverseUs / 1000 + 1, "within the back-off limit");

  Bench settle;
  settle.step(false, Motion::Forward, 2000);
  settle.step(true, Motion::Forward, 250);
  settle.step(false, Motion::Forward, 320);
  require(settle.s.state() == CliffState::Settle, "settling after the margin");
  settle.step(true, Motion::Forward);
  require(settle.s.fault() && settle.s.faultWhy() == IrFaultWhy::StillNoFloor,
          "HIGH while standing after a back-off: held stop");
  Bench after;
  after.step(false, Motion::Forward, 2000);
  after.step(true, Motion::Forward, 250);
  after.step(false, Motion::Stop, 500);
  require(after.s.state() == CliffState::Clear, "back-off finished");
  after.step(true, Motion::Stop);
  require(after.s.fault(), "HIGH while standing right after a back-off: held stop");
}

static void tooManyEdges() {
  Bench b;  // edges with only short straight runs (< 2 s) between them: boxed in
  for (int edge = 1; edge <= 3; ++edge) {
    b.step(false, Motion::TurnLeft, 300);
    b.step(false, Motion::Forward, 1000);
    b.step(true, Motion::Forward, 250);
    b.step(false, Motion::Forward, 500);
    if (edge < 3) require(b.s.takeCliff() && !b.s.fault(), "first two edges are backed off");
  }
  require(b.s.fault() && b.s.faultWhy() == IrFaultWhy::TooManyEdges,
          "third edge without a free run in between: held stop");
  Bench lanes;  // zigzag along a step: an edge at every lane end, lanes are long straight runs
  for (int edge = 1; edge <= 6; ++edge) {
    lanes.step(false, Motion::TurnLeft, 300);
    lanes.step(false, Motion::Forward, 4000);
    lanes.step(true, Motion::Forward, 250);
    lanes.step(false, Motion::Stop, 500);
    require(lanes.s.takeCliff() && !lanes.s.fault(), "edges after long straight runs keep working");
  }
}

int main() {
  heldFaultBasics();
  cliffBackOff(1000);
  cliffBackOff(0xffff0000u);  // micros() wraps during the back-off
  stillNoFloor();
  pathBudget();
  notForward();
  marginInterrupted();
  tooManyEdges();
  std::puts("PASS: T02, T15-T17, held-stop T28; reboot T27/T28 partial; cliff back-off "
            "(brake, reverse until floor + margin, budget = straight path <= 25 cm, held when "
            "turning/standing/still no floor/3 edges without a free run)");
}
