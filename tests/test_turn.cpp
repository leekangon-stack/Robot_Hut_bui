// Host tests for the gyro turn-to-angle controller and the turn measurement mode.
// A small simulator models the robot with the values measured on the floor (2026-11-06):
// pivot rate 35..70 deg/s, coast after cut-off ~ rate * 0.042 s (turn test, 14 turns).
#include "turn_controller.hpp"
#include "turn_test.hpp"
#include "yaw_tracker.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
using namespace robot;

static void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

struct Sim {
  float leftDps = 60, rightDps = 55;   // steady pivot speed
  float spinUpSec = 0.08f;             // motor spin-up time constant
  float coastSec = 0.042f;             // coast time constant (coast distance = rate * coastSec)
  uint32_t stuckFromUs = 0, stuckUntilUs = 0;  // wheels blocked in this window (rate forced to 0)
  float yaw = 0, rate = 0;
  float seenYaw = 0, seenRate = 0;     // what the 200 Hz gyro reports
  uint32_t now = 0;
  void step(Motion m) {                // 1 ms
    const float dt = 0.001f;
    float target = 0;
    if (m == Motion::TurnLeft) target = leftDps;
    if (m == Motion::TurnRight) target = -rightDps;
    const float tau = (m == Motion::Stop) ? coastSec : spinUpSec;
    rate += (target - rate) * dt / tau;
    if (now >= stuckFromUs && now < stuckUntilUs) rate = 0;
    yaw += rate * dt;
    now += 1000u;
    if ((now / 1000u) % 5u == 0) { seenYaw = yaw; seenRate = rate; }
  }
};

// Runs one turn to completion; returns the controller.
static TurnController runTurn(Sim& s, float target, uint32_t maxMs = 10000, int* motorMs = nullptr) {
  TurnController c;
  c.start(target, s.seenYaw, s.now);
  Motion m = Motion::Stop;
  for (uint32_t i = 0; i < maxMs && c.active(); ++i) {
    m = c.tick(s.seenYaw, s.seenRate, true, s.now);
    if (motorMs && m != Motion::Stop) ++*motorMs;
    s.step(m);
  }
  for (int i = 0; i < 500; ++i) s.step(Motion::Stop);  // let it come to rest
  s.seenYaw = s.yaw;
  return c;
}

static void testNominal() {
  for (float speed : {35.0f, 45.0f, 60.0f, 70.0f}) {
    for (int dir : {1, -1}) {
      Sim s;
      s.leftDps = s.rightDps = speed;
      const auto c = runTurn(s, 90.0f * dir);
      check(c.state() == TurnState::Done, "nominal turn finishes");
      check(std::fabs(angleDiffDeg(90.0f * dir, s.yaw)) <= kTurnToleranceDeg,
            "nominal 90 deg turn ends within tolerance at measured speeds 35..70 dps");
      check(c.corrections() <= 1, "nominal turn needs at most one correction");
      check(c.coastDeg() > 0.5f && c.coastDeg() < 8.0f, "coast measured and plausible");
    }
  }
}

static void testCoastMismatch() {
  // Robot coasts twice as far as predicted -> overshoot, corrected back.
  Sim s;
  s.coastSec = 0.13f;
  s.leftDps = 70;
  const auto c = runTurn(s, 90.0f);
  check(c.state() == TurnState::Done, "large coast still finishes");
  check(c.corrections() <= kTurnMaxCorrections, "corrections bounded");
  check(std::fabs(angleDiffDeg(90.0f, s.yaw)) <= kTurnToleranceDeg + 1.0f,
        "large coast corrected close to target");
  // Robot barely coasts -> stops short, corrected forward.
  Sim t;
  t.coastSec = 0.02f;
  const auto d = runTurn(t, -90.0f);
  check(d.state() == TurnState::Done, "small coast finishes");
  check(std::fabs(angleDiffDeg(-90.0f, t.yaw)) <= kTurnToleranceDeg + 1.0f,
        "small coast corrected close to target");
}

static void testFailures() {
  {  // wheels blocked: yaw never moves
    Sim s;
    s.leftDps = 0;
    TurnController c;
    c.start(90, 0, s.now);
    uint32_t t = 0;
    while (c.active() && t < 5000) { s.step(c.tick(s.seenYaw, s.seenRate, true, s.now)); ++t; }
    check(c.state() == TurnState::Failed && c.failure() == TurnFailure::Stalled, "stall detected");
    check(c.retries() == kTurnMaxRetries, "stall retried before failing");
    const uint32_t expect = (kTurnMaxRetries + 1u) * kTurnStallUs / 1000u +
                            kTurnMaxRetries * kTurnRetryRestUs / 1000u;
    check(t >= expect && t <= expect + 10, "fails after 3 stalled pulses and 2 rests (~2.4 s)");
    check(c.tick(s.seenYaw, s.seenRate, true, s.now) == Motion::Stop, "failed turn stays stopped");
  }
  {  // very slow but moving (8 dps): no stall, every pulse hits the time limit
    Sim s;
    s.leftDps = 8;
    TurnController c;
    c.start(150, 0, s.now);
    uint32_t t = 0, motorOn = 0;
    while (c.active() && t < 20000) {
      const Motion m = c.tick(s.seenYaw, s.seenRate, true, s.now);
      if (m != Motion::Stop) ++motorOn;
      s.step(m);
      ++t;
    }
    check(c.failure() == TurnFailure::Timeout && c.retries() == kTurnMaxRetries,
          "slow turn retried, then times out");
    check(motorOn <= (kTurnMaxRetries + 1u) * kTurnPulseMaxUs / 1000u,
          "each pulse bounded by the pulse limit");
  }
  {  // wheels blocked for 1 s at the start of the turn, then free: retry completes the turn
    Sim s;
    s.stuckFromUs = 0;
    s.stuckUntilUs = 1000000u;
    const auto c = runTurn(s, 90.0f);
    check(c.state() == TurnState::Done && c.retries() == 1 &&
          c.lastRetryCause() == TurnFailure::Stalled, "temporary stall: one retry, then done");
    check(std::fabs(angleDiffDeg(90.0f, s.yaw)) <= kTurnToleranceDeg, "retry reaches target");
  }
  {  // stuck halfway through the turn (like the real log: 61 deg/s down to 0), then free
    Sim s;
    s.stuckFromUs = 700000u;
    s.stuckUntilUs = 2500000u;
    const auto c = runTurn(s, -90.0f);
    check(c.state() == TurnState::Done && c.retries() >= 1, "mid-turn stall recovered by retry");
    check(std::fabs(angleDiffDeg(-90.0f, s.yaw)) <= kTurnToleranceDeg, "mid-turn retry reaches target");
  }
  {  // retry rest keeps the motors off and exports no deadline
    Sim s;
    s.stuckUntilUs = 100000000u;
    TurnController c;
    c.start(90, 0, s.now);
    while (c.state() != TurnState::Resting) s.step(c.tick(s.seenYaw, s.seenRate, true, s.now));
    for (uint32_t i = 0; i + 1 < kTurnRetryRestUs / 1000u; ++i) {
      check(c.tick(s.seenYaw, s.seenRate, true, s.now) == Motion::Stop && !c.bounded(),
            "motors off during retry rest");
      s.step(Motion::Stop);
    }
  }
  {  // IMU lost mid-turn
    Sim s;
    TurnController c;
    c.start(90, 0, s.now);
    for (int i = 0; i < 300; ++i) s.step(c.tick(s.seenYaw, s.seenRate, true, s.now));
    check(c.tick(s.seenYaw, s.seenRate, false, s.now) == Motion::Stop, "IMU lost stops at once");
    check(c.failure() == TurnFailure::ImuLost, "IMU lost reported");
  }
  {  // abort (IR)
    TurnController c;
    c.start(-90, 0, 0);
    check(c.tick(0, 0, true, 1000) == Motion::TurnRight, "right target turns right");
    c.abort();
    check(c.failure() == TurnFailure::Aborted && c.tick(0, 0, true, 2000) == Motion::Stop,
          "abort stops");
  }
}

static void testGeometry() {
  {  // already at target
    TurnController c;
    c.start(10, 8.5f, 0);
    check(c.state() == TurnState::Done && c.tick(8.5f, 0, true, 1) == Motion::Stop,
          "within tolerance: no motion");
  }
  {  // wrap: from 170 to 260 is +90 (left), from -350 to -260 is +90
    TurnController c;
    c.start(260, 170, 0);
    check(c.tick(170, 0, true, 1000) == Motion::TurnLeft, "wrap left across 180");
    TurnController d;
    d.start(-440, -350, 0);
    check(d.tick(-350, 0, true, 1000) == Motion::TurnRight, "unwrapped yaw, right turn");
  }
  {  // safety deadline exported while turning
    TurnController c;
    c.start(90, 0, 1000);
    check(c.bounded() && c.deadlineUs() == 1000 + kTurnPulseMaxUs - kTurnDeadlineMarginUs,
          "pulse deadline exported");
  }
  {  // micros() rollover
    Sim s;
    s.now = 0xffffffffu - 300000u;
    s.now -= s.now % 1000u;
    const auto c = runTurn(s, 90.0f);
    check(c.state() == TurnState::Done &&
          std::fabs(angleDiffDeg(90.0f, s.yaw)) <= kTurnToleranceDeg, "turn across rollover");
  }
}

static void testSequence(TurnPattern pattern) {
  Sim s;
  s.leftDps = 62;
  s.rightDps = 50;
  TurnTest test;
  test.begin(s.now, pattern);
  int results = 0, summaries = 0;
  float worst = 0;
  bool movedEarly = false;
  for (uint32_t ms = 0; ms < 200000; ++ms) {
    const bool imuOk = ms >= 3500;  // calibrating for the first 3.5 s
    const auto d = test.tick(s.now, imuOk, s.seenYaw, s.seenRate, false);
    if (ms < kTurnTestStartUs / 1000 && d.motion != Motion::Stop) movedEarly = true;
    s.step(d.motion);
    TurnResult r;
    if (test.takeResult(r)) {
      ++results;
      if (pattern == TurnPattern::Alternate) {
        check(r.left == (r.index % 2 == 1), "turns alternate L, R");
        check(std::fabs(r.targetDeg - (r.left ? 90.0f : 0.0f)) < 0.01f, "absolute targets H0+90 / H0");
      } else {
        check(r.left == (r.index <= kTurnTestPairs), "10 L in a row, then 10 R");
        const int steps = r.index <= kTurnTestPairs ? r.index : 2 * kTurnTestPairs - r.index;
        check(std::fabs(r.targetDeg - 90.0f * static_cast<float>(steps)) < 0.01f,
              "same-direction targets H0+90..H0+900 and back to H0");
      }
      check(r.failure == TurnFailure::None, "sequence turns succeed");
      if (std::fabs(r.errorDeg) > worst) worst = std::fabs(r.errorDeg);
      char line[200];
      const int n = formatTurnResult(line, sizeof line, r);
      check(n > 0 && n < static_cast<int>(sizeof line) && std::strstr(line, "result=OK"),
            "result line formats");
    }
    if (test.takeSummary()) ++summaries;
    if (test.state() == TurnTestState::Finished && summaries) break;
  }
  check(!movedEarly, "no motion before the 5 s start hold");
  check(results == 2 * kTurnTestPairs, "20 turns measured");
  check(summaries == 1, "one summary");
  check(test.left().count == kTurnTestPairs && test.right().count == kTurnTestPairs, "10 per side");
  check(worst <= kTurnToleranceDeg + 0.5f, "all sequence turns near target");
  check(std::fabs(angleDiffDeg(0.0f, s.yaw)) <= kTurnToleranceDeg + 0.5f,
        "robot ends facing its start direction");
  check(test.tick(s.now, true, s.seenYaw, 0, false).motion == Motion::Stop, "finished stays stopped");
  char line[200];
  const int n = formatTurnSummary(line, sizeof line, true, test.left());
  check(n > 0 && n < static_cast<int>(sizeof line) && std::strstr(line, "dir=L n=10"),
        "summary line formats");
  std::printf("[%s] ", turnPatternName(pattern));
  std::fputs(line, stdout);
  formatTurnSummary(line, sizeof line, false, test.right());
  std::printf("[%s] ", turnPatternName(pattern));
  std::fputs(line, stdout);
}

static void testSequenceFaults() {
  {  // IR fault mid-turn: abort for good
    Sim s;
    TurnTest test;
    test.begin(0);
    bool turned = false;
    for (uint32_t ms = 0; ms < 7000; ++ms) {
      const auto d = test.tick(s.now, true, s.seenYaw, s.seenRate, false);
      if (d.motion != Motion::Stop) turned = true;
      s.step(d.motion);
      if (turned && ms > 6600) break;
    }
    check(turned && test.state() == TurnTestState::Turning, "first turn running");
    const auto d = test.tick(s.now, true, s.seenYaw, s.seenRate, true);
    check(d.motion == Motion::Stop && d.reason == StopReason::NoFloorOrIrSignalLost, "IR stops");
    check(test.state() == TurnTestState::Aborted, "IR aborts test");
    TurnResult r;
    check(test.takeResult(r) && r.failure == TurnFailure::Aborted, "aborted turn reported");
    check(test.takeSummary(), "summary after abort");
    check(test.tick(s.now + 1000000u, true, s.seenYaw, 0, false).motion == Motion::Stop,
          "never resumes after IR");
  }
  {  // stalled turn aborts the sequence
    Sim s;
    s.leftDps = 0;
    TurnTest test;
    test.begin(0);
    for (uint32_t ms = 0; ms < 20000 && test.state() != TurnTestState::Aborted; ++ms)
      s.step(test.tick(s.now, true, s.seenYaw, s.seenRate, false).motion);
    check(test.state() == TurnTestState::Aborted, "stall aborts test");
    TurnResult r;
    check(test.takeResult(r) && r.failure == TurnFailure::Stalled && r.retries == kTurnMaxRetries,
          "stall reported after retries");
  }
  {  // MPU never ready: never moves
    TurnTest test;
    test.begin(0);
    for (uint32_t t = 0; t < 30000000u; t += 1000u)
      check(test.tick(t, false, 0, 0, false).motion == Motion::Stop, "no IMU, no motion");
    check(test.state() == TurnTestState::WaitImu, "still waiting for IMU");
  }
}

static void testRandomized() {
  // Each turn gets a random speed (35..70 dps) and a random coast (0.03..0.11 s, i.e. about
  // 1..8 deg), like the spread seen on the real floor. Fixed seed: reproducible.
  std::srand(12345);
  int corrections = 0, worstIdx = 0;
  float worst = 0;
  for (int i = 0; i < 200; ++i) {
    Sim s;
    s.leftDps = 35.0f + static_cast<float>(std::rand() % 36);
    s.rightDps = 35.0f + static_cast<float>(std::rand() % 36);
    s.coastSec = 0.03f + 0.0004f * static_cast<float>(std::rand() % 201);
    const float target = (i % 2) ? -90.0f : 90.0f;
    const auto c = runTurn(s, target);
    check(c.state() == TurnState::Done, "randomized turn finishes");
    corrections += c.corrections();
    const float e = std::fabs(angleDiffDeg(target, s.yaw));
    if (e > worst) { worst = e; worstIdx = i; }
  }
  std::printf("randomized 200 turns: worst error %.1f deg (turn %d), corrections %d\n",
              static_cast<double>(worst), worstIdx, corrections);
  check(worst <= kTurnToleranceDeg + 1.0f, "randomized turns end within about 4 deg");
}

int main() {
  testRandomized();
  testNominal();
  testCoastMismatch();
  testFailures();
  testGeometry();
  testSequence(TurnPattern::Alternate);
  testSequence(TurnPattern::SameDirection);
  testSequenceFaults();
  std::puts("PASS: turn-to-angle (measured speeds/coast, corrections, stall retry, timeout, "
            "IMU loss, wrap, rollover) and 10 L + 10 R sequences (alternate, same direction)");
}
