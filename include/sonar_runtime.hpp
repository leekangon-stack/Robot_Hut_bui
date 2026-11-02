#pragma once
#include <Arduino.h>
#include "sonar_sweep.hpp"

namespace robot {
class SonarRuntime {
 public:
  explicit SonarRuntime(RangeBank& bank) : sweep_(bank) {}
  void begin();
  void poll();
 private:
  struct Context { SonarRuntime* owner; uint8_t channel; };
  struct Edge { uint8_t channel; uint32_t token; bool high; uint32_t atUs; };
  static void ARDUINO_ISR_ATTR receive(void* argument);
  SonarSweep sweep_;
  Context contexts_[3]{};
  Edge queue_[8]{};
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  uint8_t head_ = 0, count_ = 0;
  int8_t armedChannel_ = -1;
  uint32_t armedToken_ = 0;
  bool overflow_ = false;
  bool initialized_ = false;
  uint32_t firedUs_ = 0;
  bool hasFired_ = false;
};
}  // namespace robot
