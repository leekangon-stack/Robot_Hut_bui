// Host tests for the gyro turn-to-angle controller.
// A small simulator models the robot with the values measured on the floor (2026-11-06):
// pivot rate 35..70 deg/s, coast after cut-off ~ rate * 0.042 s (turn test, 14 turns).
#include "turn_controller.hpp"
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
     // (3.5 s pulses x 8 dps = 28 deg each, 3 pulses = 84 deg < 179 deg target)
    Sim s;
    s.leftDps = 8;
    TurnController c;
    c.start(179, 0, s.now);
    uint32_t t = 0, motorOn = 0;
    while (c.active() && t < 30000) {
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
  {  // 2026-11-30: slow break-free (heavier robot) - blocked 1 s at the start, then free: the
     // 1.2 s stall window keeps the motors on, no stop-and-restart ("jerking", log 30/11 17:05)
    Sim s;
    s.stuckFromUs = 0;
    s.stuckUntilUs = 1000000u;
    const auto c = runTurn(s, 90.0f);
    check(c.state() == TurnState::Done && c.retries() == 0,
          "1 s slow start: no stall stop, the turn just goes on");
    check(std::fabs(angleDiffDeg(90.0f, s.yaw)) <= kTurnToleranceDeg, "slow start reaches target");
  }
  {  // wheels blocked for 2 s at the start, then free: one retry completes the turn
    Sim s;
    s.stuckFromUs = 0;
    s.stuckUntilUs = 2000000u;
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
  std::puts("PASS: turn-to-angle (measured speeds/coast, corrections, stall retry, timeout, "
            "IMU loss, wrap, rollover)");
}
