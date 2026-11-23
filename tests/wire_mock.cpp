#include "Wire.h"

TwoWire Wire;
namespace wiremock {
State state;
}
namespace {
uint8_t pendingReg = 0;
int bytesWritten = 0;
uint8_t rx[4] = {};
int rxCount = 0, rxPos = 0;
}
bool TwoWire::begin(int sda, int scl, uint32_t frequency) {
  wiremock::state.sda = sda;
  wiremock::state.scl = scl;
  wiremock::state.clock = frequency;
  ++wiremock::state.begins;
  return true;
}
bool TwoWire::end() { ++wiremock::state.ends; return true; }
void TwoWire::setTimeOut(uint16_t timeOutMillis) { wiremock::state.timeoutMs = timeOutMillis; }
bool TwoWire::setClock(uint32_t frequency) { wiremock::state.clock = frequency; return true; }
void TwoWire::beginTransmission(uint8_t) { bytesWritten = 0; }
size_t TwoWire::write(uint8_t value) {
  if (bytesWritten == 0) pendingReg = value;
  else wiremock::state.regs[(pendingReg + bytesWritten - 1) & 0xff] = value;
  ++bytesWritten;
  return 1;
}
uint8_t TwoWire::endTransmission(bool) { return wiremock::state.present ? 0 : 2; }
uint8_t TwoWire::endTransmission(void) { return endTransmission(true); }
uint8_t TwoWire::requestFrom(uint8_t, uint8_t size) {
  auto& s = wiremock::state;
  rxCount = rxPos = 0;
  if (!s.present) return 0;
  if (pendingReg == 0x47) {
    ++s.gyroReads;
    if (s.failAllReads) return 0;
    if (s.failReads > 0) { --s.failReads; return 0; }
  }
  for (uint8_t i = 0; i < size && i < sizeof(rx); ++i) {
    const uint8_t reg = static_cast<uint8_t>(pendingReg + i);
    if (reg == 0x75) rx[i] = s.whoAmI;
    else if (reg == 0x47) rx[i] = static_cast<uint8_t>((static_cast<uint16_t>(s.gyroZ) >> 8) & 0xff);
    else if (reg == 0x48) rx[i] = static_cast<uint8_t>(static_cast<uint16_t>(s.gyroZ) & 0xff);
    else rx[i] = s.regs[reg];
    ++rxCount;
  }
  return static_cast<uint8_t>(rxCount);
}
int TwoWire::available(void) { return rxCount - rxPos; }
int TwoWire::read(void) { return rxPos < rxCount ? rx[rxPos++] : -1; }
