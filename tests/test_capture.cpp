#include "Arduino.h"
#include "sonar_runtime.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
using namespace robot;
std::array<int, 49> levels{};
std::array<void (*)(void*), 49> callbacks{};
std::array<void*, 49> arguments{};
uint32_t clockUs = 0;
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t pin, int level) { levels.at(pin) = level; }
int digitalRead(uint8_t pin) { return levels.at(pin); }
uint32_t micros() { return clockUs; }
void delayMicroseconds(uint32_t us) { clockUs += us; }
void attachInterruptArg(uint8_t pin, void (*handler)(void*), void* arg, int) {
  callbacks.at(pin) = handler;
  arguments.at(pin) = arg;
}
void edge(uint8_t pin, int level, uint32_t when) {
  clockUs = when;
  levels.at(pin) = level;
  callbacks.at(pin)(arguments.at(pin));
}
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
int main() {
  RangeBank bank;
  SonarRuntime runtime(bank);
  runtime.begin();
  runtime.poll();
  check(clockUs == 10 && levels[10] == LOW, "trigger pulse finishes without long wait");
  edge(15, HIGH, 100); // Inactive right channel must not affect left.
  edge(15, LOW, 200);
  edge(8, HIGH, 500);
  edge(8, LOW, 6300);
  runtime.poll();
  check(bank.sample(0).kind == RangeKind::Valid && bank.sample(0).cm == 100,
        "hardware interrupt boundary produces correct left sample");
  check(bank.sample(2).kind == RangeKind::Missing, "inactive edges do not create samples");
  clockUs = 65000;
  runtime.poll();
  clockUs = 95000;
  runtime.poll();
  check(bank.sample(1).kind == RangeKind::NoRise, "interrupt capture timeout classified");
  edge(13, HIGH, 96000);
  edge(13, LOW, 97000);
  runtime.poll();
  check(bank.sample(1).kind == RangeKind::NoRise, "late interrupt cannot replace timeout");
  clockUs = 130000;
  runtime.poll();
  for (uint32_t i = 0; i < 9; ++i) edge(15, i % 2 ? LOW : HIGH, 130500 + i * 10);
  runtime.poll();
  check(bank.sample(2).kind == RangeKind::Overflow, "overflow invalidates rather than guesses range");
  std::puts("PASS: GPIO interrupt capture, inactive/late edges and overflow");
}
