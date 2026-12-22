#include "imu_runtime.hpp"
#include <Wire.h>

namespace robot {
namespace {
constexpr uint8_t kRegSmplrtDiv = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegGyroZ = 0x47;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool readRegisters(uint8_t reg, uint8_t* out, uint8_t count) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kImuAddress, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) {
    if (Wire.available() <= 0) return false;
    out[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}
}  // namespace

void ImuRuntime::begin(uint32_t nowUs) {
  beginUs_ = nowUs;
  lastReadUs_ = nowUs;
  failures_ = 0;
  calAttempt_ = 0;
  status_ = ImuStatus::Missing;
  if (!Wire.begin(kImuSda, kImuScl, 400000u)) return;
  // The default I2C timeout is 50 ms, as long as the CONTROL_TIMEOUT limit. Keep it far below
  // that so a stuck bus can never stall the control loop into a motor fault.
  Wire.setTimeOut(5);
  uint8_t id = 0;
  if (!readRegisters(kRegWhoAmI, &id, 1)) return;  // nothing answers at 0x68
  whoAmI_ = id;  // clones report other ids; only logged, not rejected
  if (!configure()) return;
  tracker_.beginCalibration();
  calAttempt_ = 1;
  status_ = ImuStatus::Calibrating;
}

bool ImuRuntime::configure() {
  // Wake up with the gyro-X PLL clock, 1 kHz sampling with a 21 Hz low-pass, +-500 dps.
  return writeRegister(kRegPwrMgmt1, 0x01) && writeRegister(kRegSmplrtDiv, 0x00) &&
         writeRegister(kRegConfig, 0x04) && writeRegister(kRegGyroConfig, 0x08);
}

bool ImuRuntime::restartBus() {
  Wire.end();
  if (!Wire.begin(kImuSda, kImuScl, 400000u)) return false;
  Wire.setTimeOut(5);
  return configure();
}

bool ImuRuntime::recalibrate(uint32_t nowUs) {
  if (status_ != ImuStatus::CalibrationFailed && status_ != ImuStatus::Lost) return false;
  if (!restartBus()) {
    status_ = ImuStatus::Lost;
    return false;
  }
  failures_ = 0;
  reinits_ = 0;
  beginUs_ = nowUs;
  lastReadUs_ = nowUs;
  tracker_.beginCalibration();
  calAttempt_ = 1;
  status_ = ImuStatus::Calibrating;
  return true;
}

void ImuRuntime::poll(uint32_t nowUs) {
  if (status_ != ImuStatus::Calibrating && status_ != ImuStatus::Ready) return;
  if (nowUs - lastReadUs_ < kImuPeriodUs) return;
  lastReadUs_ = nowUs;
  uint8_t b[2] = {0, 0};
  if (!readRegisters(kRegGyroZ, b, 2)) {
    if (++failures_ >= kImuMaxFailures) {
      if (reinits_ < kImuMaxReinits && restartBus()) {
        ++reinits_;
        if (reinitsTotal_ < 255) ++reinitsTotal_;
        failures_ = 0;  // try reading again; the yaw gap is clamped by the tracker
      } else {
        status_ = ImuStatus::Lost;
      }
    }
    return;
  }
  failures_ = 0;
  const int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]);
  if (status_ == ImuStatus::Calibrating) {
    const uint32_t elapsed = nowUs - beginUs_;
    if (elapsed < kImuSettleUs) return;  // gyro warm-up
    if (elapsed < kImuSettleUs + kImuCalibrateUs) {
      tracker_.addCalibrationSample(raw);
      return;
    }
    if (!tracker_.finishCalibration()) {
      if (calAttempt_ < kImuMaxCalAttempts) {  // try again: settle + calibrate from now
        ++calAttempt_;
        beginUs_ = nowUs;
        tracker_.beginCalibration();
      } else {
        status_ = ImuStatus::CalibrationFailed;
      }
      return;
    }
    status_ = ImuStatus::Ready;
  }
  tracker_.update(raw, nowUs);
}
}  // namespace robot
