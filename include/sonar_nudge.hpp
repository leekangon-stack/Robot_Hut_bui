#pragma once
#include <cstdint>
#include "range_bank.hpp"

namespace robot {
// NUDGE (v1.3 in the zigzag, v1.4 shared with the reactive mode): one sonar gets no echo at all
// (NO_FALL) while the robot stands in sensor recovery. The sound is reflected away by a surface
// hit at a glancing angle, so it never comes back however long the robot waits. Floor log 19/11
// 20:58 (117.6..137.3 s): the robot stood 20 s at yaw -57 deg with the FRONT sonar silent,
// although that sonar read 17.0 cm just before and 23.7 cm just after - a real object, so
// NO_FALL must never be taken for "far". After kNudgeAfterUs in recovery, with the two other
// sonars confirmed (RangeBank::decideNudge): one short pivot pulse toward the side whose diagonal
// reads >= kNudgeSideCm (front silent: the wider side, and its last valid reading before the
// silence >= kNudgeMinFrontCm; a side silent: away from it, the front >= kNudgeMinFrontCm).
// Later pulses of the same recovery keep the first direction: the leading front corner is
// watched by the fresh diagonal on that side, the trailing one moves back, so a stale front
// reading is not needed again (no back-and-forth over an unseen object).
// At most kNudgeMax pulses per recovery, kNudgeGapUs apart. Never forward, never reverse.
// NOT measured on the floor: 150 ms turns ~5..15 deg (pivot 26..107 deg/s measured 06/11).
constexpr uint32_t kNudgeAfterUs = 3000000UL;
constexpr uint32_t kNudgeUs = 150000UL;
constexpr uint32_t kNudgeGapUs = 1000000UL;
constexpr uint8_t kNudgeMax = 4;
constexpr float kNudgeMinFrontCm = 10.0f;
// Same limits as a zigzag pivot: 13 cm gap beside the body = a 20.5 cm diagonal reading to
// start, stop when the turning side reads 10 cm.
constexpr float kNudgeSideCm = 21.0f;
constexpr float kNudgeAbortCm = 10.0f;
constexpr uint32_t kNudgeDeadlineMarginUs = 5000UL;

class SonarNudge {
 public:
  // Every tick, before any recovery handling: remembers the last real distance of each sonar.
  void observe(const RangeBank& bank) {
    for (uint8_t ch = 0; ch < 3; ++ch)
      if (bank.sample(ch).kind == RangeKind::Valid) lastValidCm_[ch] = bank.sample(ch).cm;
  }
  // A sensor recovery just began.
  void startRecovery(uint32_t nowUs) {
    sinceUs_ = nowUs;
    active_ = false;
    inRecovery_ = 0;
    dir_ = Motion::Stop;
  }
  // During a recovery: TurnLeft / TurnRight while a pulse runs, otherwise Stop.
  Decision tick(RangeBank& bank, uint32_t nowUs) {
    const Decision none{Motion::Stop, StopReason::SensorWait};
    if (active_) {
      const auto& s = bank.sample(dir_ == Motion::TurnLeft ? 0 : 2);
      const bool close = static_cast<int32_t>(s.triggeredUs - pulseUs_) >= 0 &&
                         s.kind == RangeKind::Valid && s.cm <= kNudgeAbortCm;
      if (nowUs - pulseUs_ < kNudgeUs - 2000u && !close) {
        const Decision d = bank.decideNudge(dir_, silent_, nowUs);
        if (d.motion != Motion::Stop) return d;
      }
      active_ = false;
      endUs_ = nowUs;
      return none;
    }
    if (nowUs - sinceUs_ < kNudgeAfterUs || inRecovery_ >= kNudgeMax) return none;
    if (inRecovery_ > 0 && nowUs - endUs_ < kNudgeGapUs) return none;
    int silent = -1;
    for (uint8_t ch = 0; ch < 3; ++ch) {
      if (bank.sample(ch).kind == RangeKind::NoFall) {
        if (silent >= 0) return none;  // two silent sonars: too blind to move
        silent = ch;
      }
    }
    if (silent < 0) return none;
    const float l = bank.sample(0).cm, c = bank.sample(1).cm, r = bank.sample(2).cm;
    const bool leftOk = silent != 0 && l >= kNudgeSideCm;
    const bool rightOk = silent != 2 && r >= kNudgeSideCm;
    Motion m = Motion::Stop;
    if (silent == 1) {
      if (lastValidCm_[1] < kNudgeMinFrontCm) return none;
      if (leftOk && (l >= r || !rightOk)) m = Motion::TurnLeft;
      else if (rightOk) m = Motion::TurnRight;
    } else if (c >= kNudgeMinFrontCm) {
      if (silent == 0 && rightOk) m = Motion::TurnRight;
      if (silent == 2 && leftOk) m = Motion::TurnLeft;
    }
    if (inRecovery_ > 0 && dir_ != Motion::Stop) {
      // keep the first direction (see above), and only while that side still has room
      if (m == Motion::Stop || (dir_ == Motion::TurnLeft ? !leftOk : !rightOk)) return none;
      m = dir_;
    }
    if (m == Motion::Stop) return none;
    const Decision d = bank.decideNudge(m, static_cast<uint8_t>(silent), nowUs);
    if (d.motion == Motion::Stop) return none;
    active_ = true;
    dir_ = m;
    silent_ = static_cast<uint8_t>(silent);
    pulseUs_ = nowUs;
    ++inRecovery_;
    ++total_;
    return d;
  }
  bool active() const { return active_; }
  uint32_t deadlineUs() const { return pulseUs_ + kNudgeUs + 20000u - kNudgeDeadlineMarginUs; }
  uint16_t total() const { return total_; }

 private:
  float lastValidCm_[3] = {0, 0, 0};
  uint32_t sinceUs_ = 0, pulseUs_ = 0, endUs_ = 0;
  bool active_ = false;
  Motion dir_ = Motion::Stop;
  uint8_t silent_ = 0, inRecovery_ = 0;
  uint16_t total_ = 0;
};
}  // namespace robot
