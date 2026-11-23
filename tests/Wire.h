#pragma once
#include <cstddef>
#include <cstdint>
// Host-test stand-in for the Arduino Wire library: a tiny simulated MPU6050 at 0x68.
class TwoWire {
 public:
  bool begin(int sda, int scl, uint32_t frequency = 0);
  bool end();
  void setTimeOut(uint16_t timeOutMillis);
  bool setClock(uint32_t frequency);
  void beginTransmission(uint8_t address);
  uint8_t endTransmission(bool sendStop);
  uint8_t endTransmission(void);
  uint8_t requestFrom(uint8_t address, uint8_t size);
  size_t write(uint8_t value);
  int available(void);
  int read(void);
};
extern TwoWire Wire;
namespace wiremock {
struct State {
  bool present = true;       // a device ACKs at 0x68
  uint8_t whoAmI = 0x68;
  int16_t gyroZ = 0;         // value returned by GYRO_ZOUT
  unsigned failReads = 0;    // the next N gyro reads fail
  bool failAllReads = false;
  int sda = -1, scl = -1;
  uint32_t clock = 0;
  uint16_t timeoutMs = 50;
  uint8_t regs[256] = {};
  unsigned gyroReads = 0;
  unsigned begins = 0, ends = 0;  // bus (re)starts
};
extern State state;
}  // namespace wiremock
