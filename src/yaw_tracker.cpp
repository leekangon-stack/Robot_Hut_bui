#include "yaw_tracker.hpp"
#include <cmath>

namespace robot {
const char* imuStatusName(ImuStatus status) {
  switch (status) {
    case ImuStatus::Missing: return "MISSING";
    case ImuStatus::Calibrating: return "CAL";
    case ImuStatus::Ready: return "READY";
    case ImuStatus::CalibrationFailed: return "CAL_FAIL";
    case ImuStatus::Lost: return "LOST";
  }
  return "UNKNOWN";
}
float angleDiffDeg(float target, float current) {
  float d = std::fmod(target - current, 360.0f);
  if (d > 180.0f) d -= 360.0f;
  if (d <= -180.0f) d += 360.0f;
  return d;
}
void YawTracker::beginCalibration() {
  sum_ = sumSq_ = 0;
  count_ = 0;
  calibrated_ = false;
  hasLast_ = false;
  yawDeg_ = 0;
  rateDps_ = 0;
}
void YawTracker::addCalibrationSample(int16_t rawZ) {
  const double v = static_cast<double>(rawZ);
  sum_ += v;
  sumSq_ += v * v;
  ++count_;
}
bool YawTracker::finishCalibration() {
  calibrated_ = false;
  hasLast_ = false;
  yawDeg_ = 0;
  if (count_ < kImuMinCalSamples) return false;
  const double n = static_cast<double>(count_);
  const double mean = sum_ / n;
  double variance = sumSq_ / n - mean * mean;
  if (variance < 0) variance = 0;
  biasRaw_ = static_cast<float>(mean);
  noiseRaw_ = static_cast<float>(std::sqrt(variance));
  calibrated_ = std::fabs(biasDps()) <= kImuMaxBiasDps && noiseDps() <= kImuMaxNoiseDps;
  return calibrated_;
}
void YawTracker::update(int16_t rawZ, uint32_t nowUs) {
  if (!calibrated_) return;
  if (!hasLast_) {  // the first sample only sets the time base
    hasLast_ = true;
    lastUs_ = nowUs;
    return;
  }
  uint32_t dt = nowUs - lastUs_;  // unsigned: survives micros() rollover
  lastUs_ = nowUs;
  if (dt > kImuMaxDtUs) {
    ++gaps_;
    dt = kImuMaxDtUs;
  }
  float rate = (static_cast<float>(rawZ) - biasRaw_) / kGyroLsbPerDps;
  if (std::fabs(rate) < kYawDeadbandDps) rate = 0;
  rate *= kYawSign * kYawScale;
  rateDps_ = rate;
  yawDeg_ += rate * static_cast<float>(dt) * 1e-6f;
}
}  // namespace robot
