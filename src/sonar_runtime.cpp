#include "range_timing.hpp"
#include "sonar_runtime.hpp"

namespace robot {
namespace {
constexpr uint8_t kTrig[] = {10, 11, 12};
constexpr uint8_t kEcho[] = {8, 13, 15};
}
void SonarRuntime::begin() {
  if (initialized_) return;
  for (uint8_t i = 0; i < 3; ++i) {
    digitalWrite(kTrig[i], LOW);
    pinMode(kTrig[i], OUTPUT);
    pinMode(kEcho[i], INPUT);
    contexts_[i] = {this, i};
    attachInterruptArg(kEcho[i], receive, &contexts_[i], CHANGE);
  }
  initialized_ = true;
}
void ARDUINO_ISR_ATTR SonarRuntime::receive(void* argument) {
  const auto& context = *static_cast<Context*>(argument);
  auto& self = *context.owner;
  const uint32_t atUs = micros();
  const bool high = digitalRead(kEcho[context.channel]) == HIGH;
  portENTER_CRITICAL_ISR(&self.mux_);
  if (self.armedChannel_ == context.channel) {
    if (self.count_ == 8) {
      self.overflow_ = true;
    } else {
      const uint8_t slot = (self.head_ + self.count_) % 8;
      self.queue_[slot] = {context.channel, self.armedToken_, high, atUs};
      ++self.count_;
    }
  }
  portEXIT_CRITICAL_ISR(&self.mux_);
}
void SonarRuntime::poll() {
  if (!initialized_) begin();
  Edge pending[8];
  uint8_t count;
  bool overflow;
  portENTER_CRITICAL(&mux_);
  count = count_;
  overflow = overflow_;
  for (uint8_t i = 0; i < count; ++i) pending[i] = queue_[(head_ + i) % 8];
  head_ = (head_ + count) % 8;
  count_ = 0;
  overflow_ = false;
  portEXIT_CRITICAL(&mux_);
  const uint32_t nowUs = micros();
  if (overflow) {
    sweep_.overflow(nowUs);
  } else {
    for (uint8_t i = 0; i < count; ++i) {
      const auto& e = pending[i];
      sweep_.onEdge(e.channel, e.token, e.high, e.atUs);
    }
  }
  std::array<bool, 3> echoHigh{};
  for (uint8_t i = 0; i < 3; ++i) echoHigh[i] = digitalRead(kEcho[i]) == HIGH;
  TriggerRequest request;
  // Also enforce the minimum interval on actual physical trigger times.
  if (sweep_.active() || !hasFired_ || nowUs - firedUs_ >= kTriggerGapUs) {
    request = sweep_.tick(nowUs, echoHigh);
  }
  portENTER_CRITICAL(&mux_);
  armedChannel_ = sweep_.active() ? static_cast<int8_t>(sweep_.channel()) : -1;
  armedToken_ = sweep_.token();
  portEXIT_CRITICAL(&mux_);
  if (request.fire) {
    digitalWrite(kTrig[request.channel], HIGH);
    firedUs_ = micros();
    hasFired_ = true;
    delayMicroseconds(10);
    digitalWrite(kTrig[request.channel], LOW);
  }
}
}  // namespace robot
