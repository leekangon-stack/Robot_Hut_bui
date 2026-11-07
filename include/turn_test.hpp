#pragma once
#include <cstddef>
#include <cstdint>
#include "turn_controller.hpp"

namespace robot {
// Turn measurement mode: after boot the robot pivots in place, 10 x LEFT 90 and 10 x RIGHT 90.
// Two patterns (absolute targets in both, so the robot should end facing its start direction;
// compare with a tape mark on the floor):
//   Alternate:     L to H0+90, R back to H0, L, R, ...          (direction changes every turn)
//   SameDirection: L to H0+90, H0+180, ... H0+900 (10 turns), then R back down to H0 (10 turns)
//                  (direction changes only once: isolates the caster flip on every reversal)
// No obstacle avoidance and no forward driving in this mode. IR fault stops it for good.
constexpr uint8_t kTurnTestPairs = 10;
constexpr float kTurnTestAngleDeg = 90.0f;
// Robot must stand still this long after power-up (MPU calibrates in the first ~3.5 s).
constexpr uint32_t kTurnTestStartUs = 5000000UL;
// Pause between turns (lets the robot settle completely and the user observe).
constexpr uint32_t kTurnTestPauseUs = 1500000UL;

enum class TurnPattern { Alternate, SameDirection };
const char* turnPatternName(TurnPattern pattern);
// Turn number index (0-based) of the 2*kTurnTestPairs sequence: direction and target offset.
bool turnTestIsLeft(TurnPattern pattern, uint8_t index);
float turnTestOffsetDeg(TurnPattern pattern, uint8_t index);  // target = H0 + offset

struct TurnResult {
  uint8_t index = 0;          // 1..2*kTurnTestPairs
  bool left = true;
  float targetDeg = 0;        // absolute target
  float yawDeg = 0;           // final yaw
  float errorDeg = 0;         // target - final (+ = stopped short of a left target / past a right one)
  float turnedDeg = 0;        // final - start of this turn
  float coastDeg = 0;         // travel after the main cut-off
  float cutRateDps = 0;
  uint32_t durationMs = 0;
  uint8_t corrections = 0;
  uint8_t retries = 0;         // stall/timeout restarts used
  TurnFailure failure = TurnFailure::None;
};

struct TurnStats {
  uint8_t count = 0, failures = 0, outOfTolerance = 0, corrections = 0, retries = 0;
  float sumErr = 0, sumAbsErr = 0, maxAbsErr = 0, sumCoast = 0, sumRate = 0;
  uint32_t sumMs = 0;
  void add(const TurnResult& r);
  uint8_t measured() const { return static_cast<uint8_t>(count - failures); }
  float meanErr() const { return measured() ? sumErr / measured() : 0; }
  float meanAbsErr() const { return measured() ? sumAbsErr / measured() : 0; }
  float meanCoast() const { return measured() ? sumCoast / measured() : 0; }
  float meanRate() const { return measured() ? sumRate / measured() : 0; }
  uint32_t meanMs() const { return measured() ? sumMs / measured() : 0; }
};

enum class TurnTestState { WaitImu, Pause, Turning, Finished, Aborted };
const char* turnTestStateName(TurnTestState state);

class TurnTest {
 public:
  void begin(uint32_t nowUs, TurnPattern pattern = TurnPattern::Alternate);
  TurnPattern pattern() const { return pattern_; }
  // irFault: IR or control fault seen by the safety layer (latched: the test never resumes).
  Decision tick(uint32_t nowUs, bool imuOk, float yawDeg, float rateDps, bool irFault);
  // True once per completed turn; copies the result.
  bool takeResult(TurnResult& out);
  // True once when the test ends (Finished or Aborted).
  bool takeSummary();
  TurnTestState state() const { return state_; }
  bool bounded() const { return state_ == TurnTestState::Turning && turn_.bounded(); }
  uint32_t deadlineUs() const { return turn_.deadlineUs(); }
  const TurnController& turn() const { return turn_; }
  const TurnStats& left() const { return left_; }
  const TurnStats& right() const { return right_; }
  float baseDeg() const { return baseDeg_; }
  uint8_t completed() const { return completed_; }

 private:
  void record(float yawDeg);
  void end(TurnTestState state);
  TurnController turn_;
  TurnTestState state_ = TurnTestState::WaitImu;
  TurnPattern pattern_ = TurnPattern::Alternate;
  uint32_t beginUs_ = 0, pauseUs_ = 0;
  float baseDeg_ = 0;
  uint8_t completed_ = 0;
  TurnResult pending_;
  bool hasResult_ = false, summaryPending_ = false;
  TurnStats left_, right_;
};

// "TURNTEST n=3 dir=L target=90.0 yaw=88.7 err=+1.3 turned=88.9 coast=4.1 cut_rate=62
//  ms=1580 corr=1 retry=0 result=OK"
int formatTurnResult(char* out, std::size_t size, const TurnResult& r);
// "TURNTEST_SUMMARY dir=L n=10 mean_err=+0.4 mean_abs=1.2 max_abs=2.9 out_tol=0 corr=3
//  retry=0 coast=3.8 cut_rate=60 ms=1700 fail=0"
int formatTurnSummary(char* out, std::size_t size, bool left, const TurnStats& s);
}  // namespace robot
