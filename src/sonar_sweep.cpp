#include "range_timing.hpp"
#include "sonar_sweep.hpp"
namespace robot {
TriggerRequest SonarSweep::tick(uint32_t nowUs, const std::array<bool, 3>& echoHigh) {
  if (active_) {
    if (nowUs - startedUs_ >= kEchoDeadlineUs) {
      complete(hasRise_ ? RangeKind::NoFall : RangeKind::NoRise, nowUs);
    }
    return {};
  }
  if (hasStarted_ && nowUs - startedUs_ < kTriggerGapUs) return {};
  startedUs_ = nowUs;
  hasStarted_ = true;
  hasRise_ = false;
  active_ = true;
  ++token_;
  if (token_ == 0) ++token_;
  if (echoHigh[channel_]) {
    complete(RangeKind::Busy, nowUs);
    return {};
  }
  return {true, channel_, token_};
}
void SonarSweep::complete(RangeKind kind, uint32_t atUs, float cm) {
  bank_.record(channel_, {kind, cm, startedUs_}, atUs);
  active_ = false;
  channel_ = (channel_ + 1) % 3;
}
void SonarSweep::onEdge(uint8_t channel, uint32_t token, bool high, uint32_t atUs) {
  if (!active_ || channel != channel_ || token != token_ ||
      static_cast<int32_t>(atUs - startedUs_) < 0 ||
      atUs - startedUs_ > kEchoDeadlineUs) return;
  if (high && !hasRise_) {
    hasRise_ = true;
    risingUs_ = atUs;
  } else if (!high && hasRise_) {
    const uint32_t width = atUs - risingUs_;
    const float cm = width / 58.0f;
    // v1.1 (2026-11-16): an echo shorter than 2 cm is an object touching the sonar, not a
    // broken sensor: it is reported as a VALID 2 cm range, so every planner sees the nearest
    // possible obstacle and moves away from it. Floor logs 16/11 (3 runs): the reading went
    // 3.0 cm -> OUT_OF_RANGE, the range bank held the robot in SENSOR_RECOVERY and it stood
    // 7..35 s until a person moved it. (Reading SHORTER than the truth is the safe direction.)
    // Still OUT_OF_RANGE: an echo under 1 cm (58 us, a glitch: the HC-SR04 cannot answer that
    // fast) and above 400 cm (no echo that far in a room). Both are sensor faults.
    if (cm >= 1.0f && cm < 2.0f) complete(RangeKind::Valid, atUs, 2.0f);
    else complete(cm >= 2.0f && cm <= 400.0f ? RangeKind::Valid : RangeKind::OutOfRange, atUs, cm);
  } else {
    complete(RangeKind::Malformed, atUs);
  }
}
void SonarSweep::overflow(uint32_t nowUs) {
  if (active_) complete(RangeKind::Overflow, nowUs);
}
}  // namespace robot
