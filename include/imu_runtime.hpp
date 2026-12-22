#pragma once
#include "yaw_tracker.hpp"

namespace robot {
// MPU6050 on I2C: SDA = GPIO17, SCL = GPIO18, AD0 = GND (address 0x68).
constexpr uint8_t kImuSda = 17;
constexpr uint8_t kImuScl = 18;
constexpr uint8_t kImuAddress = 0x68;
// Gyro is read at most every 5 ms (200 Hz); a read takes about 0.2 ms.
constexpr uint32_t kImuPeriodUs = 5000UL;
// Calibration runs inside the 5 s boot hold, while the motors are certainly stopped.
constexpr uint32_t kImuSettleUs = 500000UL;
constexpr uint32_t kImuCalibrateUs = 3000000UL;
// A rejected calibration (gyro not quiet, e.g. the robot was touched; log 2026-11-07:
// YAW=?CAL_FAIL at boot left the zigzag in reactive mode for the whole run) is retried with
// the same settle + calibrate time. CalibrationFailed only after this many attempts
// (3 x 3.5 s: the robot waits at most ~10.5 s standing still).
constexpr uint8_t kImuMaxCalAttempts = 3;
// This many failed reads in a row mean the sensor is gone (about 100 ms).
constexpr uint8_t kImuMaxFailures = 20;
// v1.4 (2026-11-23): before giving up, restart the I2C bus and re-send the MPU6050 setup
// (motor noise can hang the bus; a supply dip can put the MPU back to sleep). The gyro bias is
// kept, the yaw goes on with the gap clamped (YawTracker::gaps). At most this many restarts
// per run; Lost (reactive mode until reset) only when a restart fails or they are used up.
// Before, the first 100 ms of failed reads ended the zigzag for the rest of the run.
constexpr uint8_t kImuMaxReinits = 3;

// Non-blocking: poll() every loop. A missing or failed MPU never stops the robot; the yaw is
// simply reported as unavailable (ready() == false) and the reactive behaviour carries on.
class ImuRuntime {
 public:
  void begin(uint32_t nowUs);
  void poll(uint32_t nowUs);
  // 2026-12-22 (C, user approved): "Chạy" on the phone after CalibrationFailed / Lost: restart the
  // bus and calibrate again (settle + calibrate, up to kImuMaxCalAttempts) instead of a reset.
  // Floor logs 12/12..21/12: 12 of 14 CAL_FAIL starts were driven by hand while calibrating.
  // Only with the motors stopped (the bus restart may take a few ms). False = nothing started.
  bool recalibrate(uint32_t nowUs);
  bool ready() const { return status_ == ImuStatus::Ready; }
  ImuStatus status() const { return status_; }
  float yawDeg() const { return tracker_.yawDeg(); }
  ImuReport report() const {
    ImuReport r;
    r.status = status_;
    r.yawDeg = status_ == ImuStatus::Ready ? tracker_.yawDeg() : 0.0f;
    return r;
  }
  uint8_t whoAmI() const { return whoAmI_; }
  // 1..kImuMaxCalAttempts: the calibration attempt running (or the last one).
  uint8_t calibrationAttempt() const { return calAttempt_; }
  uint8_t reinits() const { return reinitsTotal_; }  // v1.4 I2C restarts since boot (log)
  const YawTracker& tracker() const { return tracker_; }
 private:
  YawTracker tracker_;
  ImuStatus status_ = ImuStatus::Missing;
  uint32_t beginUs_ = 0;
  uint32_t lastReadUs_ = 0;
  uint8_t failures_ = 0;
  uint8_t whoAmI_ = 0;
  uint8_t calAttempt_ = 0;
  uint8_t reinits_ = 0;       // used of kImuMaxReinits (a recalibration starts a new count)
  uint8_t reinitsTotal_ = 0;
  bool configure();  // wake + gyro setup registers
  bool restartBus();
};
}  // namespace robot
