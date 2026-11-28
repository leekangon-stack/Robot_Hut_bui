#include "Arduino.h"
#include "safety_runtime.hpp"
#include "range_bank.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace robot;
std::array<int, 49> levels{};
std::array<int, 49> modes{};
void pinMode(uint8_t pin, int mode) { modes.at(pin) = mode; }
unsigned gpioWrites = 0;
void digitalWrite(uint8_t pin, int value) { ++gpioWrites; levels.at(pin) = value; }
int digitalRead(uint8_t pin) { return levels.at(pin); }
uint32_t nowUs = 0;
uint32_t micros() { return nowUs; }
void delayMicroseconds(uint32_t us) { nowUs += us; }
void attachInterruptArg(uint8_t, void (*)(void*), void*, int) {}
HardwareSerial Serial;
std::string output;
void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::availableForWrite() { return 64; }
size_t HardwareSerial::write(const uint8_t* data, size_t length) {
  output.append(reinterpret_cast<const char*>(data), length);
  return length;
}
void setup();
void loop();

void require(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}
void requireStopped(const char* message) {
  require(levels[4] == LOW && levels[5] == LOW &&
          levels[6] == LOW && levels[7] == LOW, message);
}

int main() {
  levels.fill(HIGH);
  levels[16] = LOW;
  SafetyRuntime runtime;
  runtime.begin();
  requireStopped("RESET initialization outputs stop");
  require(modes[16] == INPUT_PULLUP, "M6: GPIO16 has pullup");
  runtime.tick(Motion::Forward);
  require(levels[4] == HIGH && levels[5] == LOW &&
          levels[6] == HIGH && levels[7] == LOW,
          "LOW permits requested forward at safety boundary");
  runtime.tick(Motion::Stop);
  runtime.tick(Motion::Reverse);
  require(levels[4] == LOW && levels[5] == HIGH &&
          levels[6] == LOW && levels[7] == HIGH,
          "reverse drives both wheels backwards at GPIO boundary");
  for (Motion turn : {Motion::TurnLeft, Motion::TurnRight}) {
    runtime.tick(turn);
    const bool left = turn == Motion::TurnLeft;
    require(levels[4] == (left ? LOW : HIGH) && levels[5] == (left ? HIGH : LOW) &&
            levels[6] == (left ? HIGH : LOW) && levels[7] == (left ? LOW : HIGH),
            "pivot drives one wheel forward and the other backward on all four pins");
    const auto writes = gpioWrites;
    for (unsigned ms = 0; ms < 800; ++ms) {
      nowUs += 1000;
      runtime.tick(turn);
      runtime.serviceWatchdog();
      require(gpioWrites == writes, "repeated turn commands and watchdog must not pulse GPIO");
    }
    runtime.tick(Motion::Stop);
  }
  levels[16] = HIGH;
  runtime.tick(Motion::Forward);
  requireStopped("T15: first HIGH read stops moving wheels");
  levels[16] = LOW;
  runtime.tick(Motion::TurnRight);
  requireStopped("T28: request cannot override held fault");
  for (Motion motion : {Motion::Forward, Motion::Reverse, Motion::TurnLeft, Motion::TurnRight}) {
    levels[16] = LOW;
    SafetyRuntime next;
    next.begin();
    next.tick(motion);
    require(levels[4] == HIGH || levels[5] == HIGH,
            "movement request reaches physical output boundary");
    levels[16] = HIGH;
    require(next.tick(motion).reason == StopReason::NoFloorOrIrSignalLost,
            "T15/T16: HIGH reports held fault at GPIO boundary");
    requireStopped("T15/T16: HIGH stops motor outputs");
    levels[16] = LOW;
    next.tick(motion);
    requireStopped("T28: LOW does not resume outputs");
    next.begin();
    next.tick(motion);
    requireStopped("reinitialization is not a software fault reset");
  }
  levels[16] = HIGH;
  SafetyRuntime disconnected;
  disconnected.begin();
  disconnected.tick(Motion::TurnLeft);
  requireStopped("T02/M6: HIGH at boot blocks movement");
  levels[16] = LOW;
  SafetyRuntime rebooted;
  rebooted.begin();
  requireStopped("T27 partial: new boot initializes stopped");
  require(rebooted.tick(Motion::Stop).reason == StopReason::None,
          "T28 partial: new boot clears old held fault");
  SafetyRuntime stalled;
  stalled.begin();
  stalled.tick(Motion::Reverse);
  nowUs += 50000;
  stalled.serviceWatchdog();  // Timer runs while main is stalled.
  requireStopped("timer stops both motors without a control tick");
  require(stalled.tick(Motion::Forward).reason == StopReason::ControlTimeout,
          "late loop cannot restart after watchdog trip");
  for (uint32_t origin : {100000u, 0xffff0000u}) {
    for (Motion motion : {Motion::Reverse, Motion::TurnLeft, Motion::TurnRight}) {
      nowUs = origin;
      SafetyRuntime deadline;
      deadline.begin();
      const uint32_t end = origin + 195000u;
      deadline.tick(motion, StopReason::None, nowUs, true, end);
      for (uint32_t elapsed = 40000u; elapsed <= 160000u; elapsed += 40000u) {
        nowUs = origin + elapsed;
        deadline.tick(motion, StopReason::None, nowUs, true, end);
      }
      nowUs = origin + 194000u;
      deadline.tick(motion, StopReason::None, nowUs, true, end + 100000u);
      nowUs = end;
      deadline.serviceWatchdog();
      requireStopped("absolute deadline stops motor even with a recently renewed command");
      nowUs = origin + 243000u;
      require(deadline.tick(motion, StopReason::None, origin + 194000u, true, end).motion ==
              Motion::Stop, "delayed old segment cannot restart after timer stop");
      deadline.tick(Motion::Stop, StopReason::Settling, nowUs, false, 0);
      nowUs += 200000u;
      require(deadline.tick(Motion::Forward, StopReason::None, nowUs, false, 0).motion ==
              Motion::Forward, "fresh assessed motion allowed after stop acknowledgement");
      deadline.tick(Motion::Stop);
    }
    nowUs = origin;
    SafetyRuntime stale;
    stale.begin();
    const uint32_t issued = nowUs;
    nowUs += 1000000u;
    stale.serviceWatchdog();
    require(stale.tick(Motion::Forward, StopReason::None, issued, false, 0).reason ==
            StopReason::ControlTimeout, "one-second-old command rejected from standstill");
    requireStopped("stale command must never energize motors");
    require(stale.tick(Motion::Forward).reason == StopReason::ControlTimeout,
            "stale command fault stays latched");
  }
  nowUs = 0;
  setup();
  loop();
  requireStopped("CV01 standalone firmware never starts motors");
  levels[16] = HIGH;
  // 20 loops: the IR_HELD log line (2026-11-29) goes out before the status line.
  for (int i = 0; i < 20; ++i) { nowUs += 1000; loop(); }
  require(output.find("NO FLOOR OR SIGNAL LOST") != std::string::npos,
          "standalone firmware exposes ambiguous IR fault");
  levels[16] = LOW;
  loop();
  requireStopped("standalone firmware remains stopped after IR LOW");
  levels[16] = LOW;
  SafetyRuntime guarded;
  RangeBank ranges;
  guarded.begin();
  for (uint8_t n = 0; n < 3; ++n) {
    for (uint8_t i = 0; i < 3; ++i) {
      const uint32_t t = n * 195000 + i * 65000;
      ranges.record(i, {RangeKind::Valid, 50, t}, t + 3000);
    }
  }
  ranges.acknowledgeAssessment(523000);
  auto sensor = ranges.decide(Motion::Forward, 523000);
  guarded.tick(sensor.motion, sensor.reason);
  require(levels[4] == HIGH && levels[6] == HIGH, "assessed sensors permit requested movement");
  ranges.record(0, {RangeKind::NoRise, 0, 585000}, 615000);
  sensor = ranges.decide(Motion::Forward, 615000);
  guarded.tick(sensor.motion, sensor.reason);
  requireStopped("T18 integrated: timeout disables motor GPIO");
  levels[16] = HIGH;
  require(guarded.tick(Motion::Forward, StopReason::RangeRecovering).reason ==
          StopReason::NoFloorOrIrSignalLost, "T30: IR overrides sensor recovery");
  levels[16] = LOW;
  guarded.tick(Motion::Forward);
  requireStopped("IR latch survives apparent sensor recovery");
  std::puts("PASS: GPIO stop, pullup, held fault and firmware smoke tests");
}
