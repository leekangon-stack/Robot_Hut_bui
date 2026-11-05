#include <Arduino.h>
#include "safety_runtime.hpp"
#include "sonar_runtime.hpp"
#include "status_logger.hpp"
#include "boot_drive.hpp"
#include "imu_runtime.hpp"

namespace {
robot::SafetyRuntime safety;
robot::RangeBank ranges(true);
robot::SonarRuntime sonar(ranges);
robot::StatusLogger logger;
robot::BootDrive drive(ranges);
robot::ImuRuntime imu;

// Real output level of motor pins GPIO4..7 (bit0 = GPIO4), for diagnostics only.
uint8_t motorPins() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 4; ++i)
    if (digitalRead(4 + i) == HIGH) mask |= static_cast<uint8_t>(1u << i);
  return mask;
}
}  // namespace

void setup() {
  // Stop motor outputs before starting diagnostics. No serial commands.
  safety.begin();
  drive.begin(micros());
  Serial.begin(115200);
  sonar.begin();
  imu.begin(micros());  // calibrates inside the 5 s boot hold; a missing MPU never stops the robot
}

void loop() {
  // Observe IR without repeatedly pulsing running motors off/on.
  const auto ir = safety.observeIr();
  sonar.poll();
  imu.poll(micros());
  const uint32_t issuedUs = micros();
  const bool controlFault = ir.reason == robot::StopReason::ControlTimeout;
  const bool floorFault = ir.reason == robot::StopReason::NoFloorOrIrSignalLost;
  const auto request = controlFault ? ir : drive.tick(floorFault, issuedUs);
  const auto decision = safety.tick(request.motion, request.reason, issuedUs,
                                   drive.motionBounded(), drive.motionDeadlineUs());
  // Catch an IR fault first sampled by the final motor-output guard too.
  if (decision.reason == robot::StopReason::NoFloorOrIrSignalLost) {
    drive.tick(true, micros());
  }
  logger.poll(ranges, decision, digitalRead(16) == HIGH, micros(),
              decision.reason == robot::StopReason::ControlTimeout ? robot::DrivePhase::FaultHeld : drive.phase(),
              drive.turnDirection(), drive.turnSegments(), motorPins(), imu.report());
}
