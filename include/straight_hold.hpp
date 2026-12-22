#pragma once
#include <cmath>
#include <cstdint>
#include "yaw_tracker.hpp"

namespace robot {
// Straight driving with the MPU6050 (2026-12-22, user approved). Pure logic, no hardware.
//
// Why: floor log 22/12 16:36 the robot veers RIGHT 3.2 deg/s while driving forward (30 runs, 3.0..3.6)
// and its nose turns left 1.7 deg/s in reverse, so the right wheel runs ~3..4 % slower than the
// left one. It started between two boots on 21/12 (18:19 -> ~0 deg/s, 21:07 -> 3.3 deg/s) with the
// same motor code. Every ~2.5 s the lane reached the 8 deg limit (kZzRealignDeg) and the robot
// stopped to turn back: 13 times in that log, 1.1..1.6 s each.
//
// How: the ENA/ENB jumpers stay (no speed control there), but one wheel can be cut for a few ms
// by setting both its inputs LOW. Cutting the LEFT wheel turns the robot left. Only while
// driving FORWARD; the safety layer limits every cut on its own (SafetyRuntime::trim).
//   lane / shift: keeps the lane / shift heading (also removes the few degrees left after a turn)
//   avoidance / hand driving: keeps the heading the robot had kHoldStartUs after it set off
// The stop-and-turn at 8 deg stays as the backup. No MPU (YAW=?...) = no cuts, as before.
//
// The gains come from a small PC MODEL (not in the repo: wheel lag 0.06..0.2 s, 30..55 cm/s, a cut
// working x0.4..x2 as well as expected), NOT from the floor. In it, today's veer stays within
// ~2 deg in the first lane and ~0.3 deg later; twice that veer within 4 deg; starting 7 deg off it
// overshoots <= 1.3 deg. Check on the floor with the HOLD lines in the log (main.cpp).
enum class WheelCut : int8_t { None = 0, Left = 1, Right = -1 };

// No cut in the first moment: both wheels need the full voltage to set off, and a turn just
// before may still be coasting (~0.15 s, kTurnCoastSec).
constexpr uint32_t kHoldStartUs = 250000UL;
// One decision per period; at most kHoldMaxCut of it is cut (12.5 ms of 50 ms).
constexpr uint32_t kHoldPeriodUs = 50000UL;
constexpr float kHoldMaxCut = 0.25f;
// Shorter cuts are saved up for a later period (the loop and the motor do not follow 1..2 ms).
constexpr float kHoldMinCutUs = 5000.0f;
// Share of a wheel's drive time cut per degree of heading error. The error is judged
// kHoldLeadSec ahead with the turning rate, so it stops steering before the heading is reached.
constexpr float kHoldGain = 0.03f;
constexpr float kHoldLeadSec = 0.25f;
// Steady share learned for the slower wheel (3.2 deg/s at ~35 cm/s = ~3.5 %), so that no error
// is left. Learned only near the heading; kept from one straight run to the next.
constexpr float kHoldLearnPerSec = 0.012f;
constexpr float kHoldLearnMaxErrDeg = 6.0f;
constexpr float kHoldLearnMax = 0.15f;

class StraightHold {
 public:
  // Every loop. forward: the motors drive FORWARD now. hasTarget: keep targetDeg, else keep the
  // heading taken at kHoldStartUs. Returns the wheel to cut right now.
  WheelCut tick(bool forward, bool yawOk, float yawDeg, float rateDps, bool hasTarget,
                float targetDeg, uint32_t nowUs) {
    if (!yawOk) learned_ = 0;
    if (!forward || !yawOk) {
      driving_ = false;
      return WheelCut::None;
    }
    if (!driving_) {
      driving_ = true;
      holding_ = false;
      startUs_ = nowUs;
      owedUs_ = 0;
      cut_ = WheelCut::None;
      cutUs_[0] = cutUs_[1] = 0;
      errDeg_ = 0;
    }
    runUs_ = nowUs - startUs_;
    if (!holding_) {
      if (runUs_ < kHoldStartUs) return WheelCut::None;
      holding_ = true;
      heading_ = yawDeg;
      periodUs_ = nowUs - kHoldPeriodUs;  // first decision now
    }
    if (nowUs - periodUs_ >= kHoldPeriodUs) {
      periodUs_ = nowUs;
      decide(angleDiffDeg(hasTarget ? targetDeg : heading_, yawDeg), rateDps);
    }
    if (cut_ != WheelCut::None && nowUs - periodUs_ >= cutLenUs_) cut_ = WheelCut::None;
    return cut_;
  }

  // For the log: the current (or last) straight run.
  uint32_t runUs() const { return runUs_; }
  uint32_t cutLeftUs() const { return cutUs_[0]; }
  uint32_t cutRightUs() const { return cutUs_[1]; }
  float errDeg() const { return errDeg_; }      // heading error at the last decision, + = left of it (like YAW)
  float learned() const { return learned_; }    // + = left wheel is cut (the robot veers right)

 private:
  void decide(float toGo, float rateDps) {
    errDeg_ = -toGo;
    const float want = clamp(kHoldGain * (toGo - rateDps * kHoldLeadSec) + learned_, kHoldMaxCut);
    if (std::fabs(toGo) <= kHoldLearnMaxErrDeg && std::fabs(want) < kHoldMaxCut)
      learned_ = clamp(learned_ + kHoldLearnPerSec * toGo * (kHoldPeriodUs * 1e-6f), kHoldLearnMax);
    owedUs_ = clamp(owedUs_ + want * kHoldPeriodUs, kHoldMaxCut * kHoldPeriodUs);
    cut_ = WheelCut::None;
    if (std::fabs(owedUs_) < kHoldMinCutUs) return;
    cut_ = owedUs_ > 0 ? WheelCut::Left : WheelCut::Right;
    cutLenUs_ = static_cast<uint32_t>(std::fabs(owedUs_));
    cutUs_[owedUs_ > 0 ? 0 : 1] += cutLenUs_;
    owedUs_ = 0;
  }
  static float clamp(float v, float limit) { return v > limit ? limit : v < -limit ? -limit : v; }

  bool driving_ = false, holding_ = false;
  uint32_t startUs_ = 0, periodUs_ = 0, runUs_ = 0;
  float heading_ = 0, errDeg_ = 0, learned_ = 0;
  float owedUs_ = 0;  // cut time still to be given, + = left wheel
  WheelCut cut_ = WheelCut::None;
  uint32_t cutLenUs_ = 0;
  uint32_t cutUs_[2] = {0, 0};
};
}  // namespace robot
