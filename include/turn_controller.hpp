#pragma once
#include <cstdint>
#include "safety_interlock.hpp"

namespace robot {
// Turn to an absolute yaw angle using the MPU6050. Pure logic: yaw, rate and time in,
// motor request out. No hardware access, so it is fully host-testable.
//
// Measured on the robot (floor runs + turn test, 2026-11-06):
//   pivot rate 20..86 deg/s (varies run to run), coast after cut-off = about 0.042 s x rate
//   (14 measured turns; 0.065 left every turn ~1.1 deg short).
// So the turn is cut early by a lead that grows with the current rate:
//   lead = |rate| * kTurnCoastSec, clamped to [kTurnLeadMinDeg, kTurnLeadMaxDeg].
// 2026-12-20: 0.045 -> 0.19 s and lead max 8 -> 30 deg (user approved). New motors (fitted 18/12),
// floor log 20/12 22:33: pivot ~120..150 deg/s (was 60..70) and after the cut the robot kept
// turning 20..28 deg (coast / rate at cut = 0.17..0.23 s; correction pulses ~0.14..0.2 s). With
// 0.045 s and an 8 deg cap every 90 deg turn overshot by ~20 deg and needed both corrections
// (left-right-left, 2.1..2.4 s per turn, 5 of 8 turns still > 3 deg off). 0.19 x 150 = 28.5 deg.
// 2026-12-21: 0.19 -> 0.16 s (user approved). Floor logs 21/12 (87 runs, 108 completed zigzag
// turns): the main pulse was cut with ~20 deg left and coasted only ~13..19 deg (coast / lead
// ~0.8, i.e. ~0.15 s x rate), so it stopped ~4 deg short and 68 of 108 turns needed one
// correction pulse (1.5..1.7 s per turn; 105 of 108 ended within 3 deg). 0.16 aims at the
// measured ~0.15 s plus a little, so a short stop stays more likely than an overshoot.
constexpr float kTurnCoastSec = 0.16f;      // ~19 deg coast at ~120 deg/s
constexpr float kTurnLeadMinDeg = 1.0f;
constexpr float kTurnLeadMaxDeg = 30.0f;
// Final error accepted without a correction pulse.
constexpr float kTurnToleranceDeg = 3.0f;
// At most this many short correction pulses after the main pulse (either direction).
constexpr uint8_t kTurnMaxCorrections = 2;
// Motors stopped this long after every pulse before the result is measured (coast ends).
constexpr uint32_t kTurnSettleUs = 300000UL;
// One pulse may last at most this long (slowest measured 35 deg/s -> 90 deg in ~2.6 s).
// A slow but moving turn (~15 deg/s, logs 16/11, 30/11) that hits it rests 0.3 s and goes on
// (retry), so it still finishes. 2026-11-30: 6.5 s was tried with the 1.2 s stall window and
// left out: the 2D simulation "furnished, sonar dropouts" fell 31.4 -> 26.2 % with one reverse
// collision of the reactive mode (different turn timing); with 3.5 s every scenario is unchanged.
constexpr uint32_t kTurnPulseMaxUs = 3500000UL;
// Stalled: yaw moved less than kTurnStallDeg during kTurnStallUs while the motors were on.
// 2026-11-30: 0.6 -> 1.2 s. Log 30/11 17:05 (174 TURN_FAILED): every pivot ran exactly
// 600 ms, stopped 300 ms, ran 600 ms again ... - the user saw the robot only "jerk". The heavier
// robot needs longer to break free from standstill, and each early stop throws that start
// away. 1.2 s still flags a real stall quickly (motors at full voltage, no PWM: stalled current
// heats the L298N and sags the battery - 6 BROWNOUT resets the same morning); a turn at
// 15 deg/s covers ~18 deg in 1.2 s, far above kTurnStallDeg. NOT yet confirmed on the floor.
constexpr uint32_t kTurnStallUs = 1200000UL;
constexpr float kTurnStallDeg = 3.0f;
// A stalled or timed-out pulse is retried after a short rest (a stop and restart often
// gets a stuck pivot moving again). Only after kTurnMaxRetries retries does the turn fail.
constexpr uint8_t kTurnMaxRetries = 2;
constexpr uint32_t kTurnRetryRestUs = 300000UL;
// Safety deadline margin (one 5 ms watchdog period before the pulse limit).
constexpr uint32_t kTurnDeadlineMarginUs = 5000UL;

enum class TurnState { Idle, Turning, Settling, Resting, Done, Failed };
enum class TurnFailure { None, Timeout, Stalled, ImuLost, Aborted };
const char* turnFailureName(TurnFailure failure);

class TurnController {
 public:
  // Starts turning towards targetDeg (absolute yaw, same frame as YawTracker).
  void start(float targetDeg, float yawDeg, uint32_t nowUs);
  // Call every loop. imuOk == false stops the turn at once (Failed / ImuLost).
  Motion tick(float yawDeg, float rateDps, bool imuOk, uint32_t nowUs);
  // Immediate stop, e.g. IR fault. Result is Failed / Aborted.
  void abort();

  TurnState state() const { return state_; }
  bool active() const {
    return state_ == TurnState::Turning || state_ == TurnState::Settling ||
           state_ == TurnState::Resting;
  }
  bool finished() const { return state_ == TurnState::Done || state_ == TurnState::Failed; }
  TurnFailure failure() const { return failure_; }
  // Motors are commanded only while Turning; that pulse has an absolute deadline.
  bool bounded() const { return state_ == TurnState::Turning; }
  uint32_t deadlineUs() const { return pulseUs_ + kTurnPulseMaxUs - kTurnDeadlineMarginUs; }
  float targetDeg() const { return targetDeg_; }
  int8_t direction() const { return direction_; }  // +1 left, -1 right (current pulse)
  float startYawDeg() const { return startYawDeg_; }
  float errorDeg() const { return errorDeg_; }          // target - final yaw (+ = short to the left)
  uint8_t corrections() const { return corrections_; }
  uint8_t retries() const { return retries_; }             // stall/timeout restarts used
  TurnFailure lastRetryCause() const { return retryCause_; }
  float cutRateDps() const { return cutRateDps_; }      // |rate| when the main pulse was cut
  float coastDeg() const { return coastDeg_; }          // travel after the main cut, in turn direction
  uint32_t elapsedUs() const { return endUs_ - startUs_; }
  bool withinTolerance() const;

 private:
  void beginPulse(int8_t direction, float yawDeg, uint32_t nowUs);
  Motion retryOrFail(TurnFailure cause, float yawDeg, uint32_t nowUs);
  void finish(TurnState state, TurnFailure failure, float yawDeg, uint32_t nowUs);
  TurnState state_ = TurnState::Idle;
  TurnFailure failure_ = TurnFailure::None;
  float targetDeg_ = 0, startYawDeg_ = 0, errorDeg_ = 0;
  int8_t direction_ = 1;           // +1 left (yaw increases), -1 right
  int8_t mainDirection_ = 1;
  uint8_t corrections_ = 0;
  uint8_t retries_ = 0;
  TurnFailure retryCause_ = TurnFailure::None;
  uint32_t restUs_ = 0;
  bool mainCut_ = false;
  bool coastMeasured_ = false;
  float cutYawDeg_ = 0, cutRateDps_ = 0, coastDeg_ = 0;
  uint32_t startUs_ = 0, endUs_ = 0, pulseUs_ = 0, settleUs_ = 0;
  uint32_t stallCheckUs_ = 0;
  float stallCheckYaw_ = 0;
  float lastYaw_ = 0;
  uint32_t lastUs_ = 0;
};
}  // namespace robot
