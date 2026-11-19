#pragma once
#include "safety_interlock.hpp"
#include <array>
#include <cstdint>

namespace robot {
enum class RangeKind { Missing, Valid, NoRise, NoFall, Busy, Stale,
                       OutOfRange, Malformed, Overflow };
enum class RangeHealth { Initializing, Ready, Recovering, FaultHeld };
struct RangeSample {
  RangeKind kind = RangeKind::Missing;
  float cm = 0;
  uint32_t triggeredUs = 0;
};
class RangeBank {
 public:
  explicit RangeBank(bool bootHold = false) : bootHold_(bootHold) {}
  void record(uint8_t channel, RangeSample sample, uint32_t nowUs);
  void poll(uint32_t nowUs);
  void requireReady(uint32_t nowUs);
  bool acknowledgeAssessment(uint32_t nowUs);
  // Navigation may retry a held sonar fault while motors remain stopped.
  bool retryRecovery(uint32_t nowUs);
  Decision decide(Motion requested, uint32_t nowUs);
  // v1.3: while ONE sonar (`silent`) gets no echo at all (last sample NO_FALL) and the two
  // others are confirmed (3 good samples) and fresh, a pivot (TurnLeft / TurnRight only) may
  // run so the silent sonar looks at the surface from another angle. Everything else stops.
  // The caller bounds the pulse in time and chooses the side (see kZzNudgeUs in zigzag.hpp).
  Decision decideNudge(Motion requested, uint8_t silent, uint32_t nowUs);
  RangeHealth health() const { return health_; }
  const RangeSample& sample(uint8_t channel) const { return samples_.at(channel); }
  bool fresh(uint8_t channel, uint32_t nowUs) const;
  uint8_t consecutive(uint8_t channel) const { return good_.at(channel); }
 private:
  bool allConfirmed(uint32_t nowUs) const;
  void recover(uint32_t nowUs);
  std::array<RangeSample, 3> samples_{};
  std::array<uint8_t, 3> good_{};
  RangeHealth health_ = RangeHealth::Initializing;
  uint32_t recoveryUs_ = 0;
  bool assessmentPending_ = true;
  bool bootHold_ = false;
};
const char* rangeKindName(RangeKind kind);
const char* rangeHealthName(RangeHealth health);
}  // namespace robot
