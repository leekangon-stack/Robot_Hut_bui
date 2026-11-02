#pragma once
#include "range_bank.hpp"

namespace robot {
struct TriggerRequest {
  bool fire = false;
  uint8_t channel = 0;
  uint32_t token = 0;
};
class SonarSweep {
 public:
  explicit SonarSweep(RangeBank& bank) : bank_(bank) {}
  TriggerRequest tick(uint32_t nowUs, const std::array<bool, 3>& echoHigh);
  void onEdge(uint8_t channel, uint32_t token, bool high, uint32_t atUs);
  void overflow(uint32_t nowUs);
  bool active() const { return active_; }
  uint8_t channel() const { return channel_; }
  uint32_t token() const { return token_; }
 private:
  void complete(RangeKind kind, uint32_t atUs, float cm = 0);
  RangeBank& bank_;
  uint8_t channel_ = 0;
  uint32_t token_ = 0;
  uint32_t startedUs_ = 0;
  uint32_t risingUs_ = 0;
  bool hasStarted_ = false;
  bool active_ = false;
  bool hasRise_ = false;
};
}  // namespace robot
