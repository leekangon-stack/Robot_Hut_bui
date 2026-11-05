#pragma once
#include <cstdint>

namespace robot {
// MPU6050 gyro full scale +-500 dps (GYRO_CONFIG = 0x08) -> 65.5 LSB per deg/s.
constexpr float kGyroLsbPerDps = 65.5f;
// Multiplier for a measured scale error: turn the robot by hand through 360 degrees and
// compare with YAW. Keep 1.0 until measured.
constexpr float kYawScale = 1.0f;
// +1: turning LEFT (counter-clockwise seen from above, module flat with Z up) increases yaw.
// Use -1 if the module is mounted the other way up.
constexpr float kYawSign = 1.0f;
// Rates below this after bias removal count as standing still (stops noise from adding drift).
constexpr float kYawDeadbandDps = 0.1f;
// A gap longer than this between two samples is clamped and counted as missed.
constexpr uint32_t kImuMaxDtUs = 50000UL;
// Calibration is rejected when the gyro is not quiet or its offset is implausible.
constexpr float kImuMaxNoiseDps = 1.0f;
constexpr float kImuMaxBiasDps = 30.0f;  // MPU6050 zero-rate tolerance is about +-20 dps
constexpr uint32_t kImuMinCalSamples = 100;

enum class ImuStatus { Missing, Calibrating, Ready, CalibrationFailed, Lost };
struct ImuReport {
  ImuStatus status = ImuStatus::Missing;
  float yawDeg = 0;
};
const char* imuStatusName(ImuStatus status);
// target - current wrapped to (-180, 180]; positive means the target is to the left.
float angleDiffDeg(float target, float current);

// Pure logic: raw gyro-Z samples and timestamps in, yaw angle out. No hardware access.
class YawTracker {
 public:
  void beginCalibration();
  void addCalibrationSample(int16_t rawZ);
  // True when the offset is plausible and the gyro was quiet. Yaw starts again from 0.
  bool finishCalibration();
  void update(int16_t rawZ, uint32_t nowUs);
  void zero() { yawDeg_ = 0; }
  bool calibrated() const { return calibrated_; }
  float yawDeg() const { return yawDeg_; }
  float biasDps() const { return biasRaw_ / kGyroLsbPerDps; }
  float noiseDps() const { return noiseRaw_ / kGyroLsbPerDps; }
  float rateDps() const { return rateDps_; }
  uint32_t gaps() const { return gaps_; }
 private:
  double sum_ = 0, sumSq_ = 0;
  uint32_t count_ = 0;
  float biasRaw_ = 0, noiseRaw_ = 0;
  bool calibrated_ = false;
  bool hasLast_ = false;
  uint32_t lastUs_ = 0;
  float yawDeg_ = 0, rateDps_ = 0;
  uint32_t gaps_ = 0;
};
}  // namespace robot
