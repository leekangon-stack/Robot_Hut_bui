#pragma once
#include <cstdint>
#include <cstddef>
constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int OUTPUT = 1;
constexpr int INPUT_PULLUP = 2;
constexpr int INPUT = 0;
constexpr int CHANGE = 3;
#define ARDUINO_ISR_ATTR
struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE*) {}
void attachInterruptArg(uint8_t pin, void (*handler)(void*), void* arg, int mode);
uint32_t micros();
void delayMicroseconds(uint32_t us);
void pinMode(uint8_t pin, int mode);
void digitalWrite(uint8_t pin, int value);
int digitalRead(uint8_t pin);
class HardwareSerial {
 public:
  void begin(unsigned long baud);
  int availableForWrite();
  size_t write(const uint8_t* data, size_t length);
};
extern HardwareSerial Serial;
