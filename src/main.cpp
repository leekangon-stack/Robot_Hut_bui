#include <Arduino.h>
#include "safety_runtime.hpp"
#include "sonar_runtime.hpp"
#include "status_logger.hpp"
#include "boot_drive.hpp"
#include "imu_runtime.hpp"
#include "robot_mode.hpp"
#include "zigzag.hpp"
#include "wifi_log.hpp"
#include <cstdio>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_system.h>
#endif

namespace {
robot::SafetyRuntime safety;
robot::RangeBank ranges(true);
robot::SonarRuntime sonar(ranges);
robot::StatusLogger logger;
robot::BootDrive drive(ranges);
#if ROBOT_ZIGZAG_MODE
robot::ZigzagDrive zig(ranges, drive);
int zzPhase = -1, zzStep = -1, zzCal = -1;
#endif
robot::ImuRuntime imu;
bool brownoutHold = false;  // v1.4: started after a BROWNOUT reset (ROBOT_BROWNOUT_HOLD)

// 2026-11-29 cliff back-off (safety_interlock.hpp): one log line per finished back-off and
// one when the IR stop is held (why). Returns true while the safety layer backs off an edge
// (the planner is not ticked then). `onCliff` tells the planner a back-off just finished.
bool loggedIrHeld = false;
template <typename OnCliff>
bool cliffStep(const robot::Decision& ir, OnCliff onCliff) {
  char line[96];
  if (safety.takeCliff()) {
    const uint32_t backedUs = safety.lastCliffBackOffUs();
    onCliff(micros(), backedUs);
    snprintf(line, sizeof line, "CLIFF n=%u backed_ms=%lu: floor edge, backed off, turning away\n",
             static_cast<unsigned>(safety.cliffs()), static_cast<unsigned long>(backedUs / 1000u));
    logger.note(line);
  }
  if (!loggedIrHeld && ir.reason == robot::StopReason::NoFloorOrIrSignalLost) {
    snprintf(line, sizeof line, "IR_HELD why=%s: stopped until reset\n",
             robot::irFaultWhyName(safety.irFaultWhy()));
    loggedIrHeld = logger.note(line);
  }
  return ir.reason == robot::StopReason::CliffRecovery;
}

// Real output level of motor pins GPIO4..7 (bit0 = GPIO4), for diagnostics only.
uint8_t motorPins() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 4; ++i)
    if (digitalRead(4 + i) == HIGH) mask |= static_cast<uint8_t>(1u << i);
  return mask;
}

#ifdef ARDUINO_ARCH_ESP32
// Why the ESP32 started (it remembers the cause of the previous reset). Added 12/11 because
// the robot restarted right after every motor start (suspected battery sag -> BROWNOUT;
// PANIC/WDT would mean a software fault instead).
const char* resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "POWERON";     // switched on / USB plugged in
    case ESP_RST_EXT: return "EXT_PIN";         // EN pin (RESET button, upload)
    case ESP_RST_SW: return "SOFTWARE";         // esp_restart()
    case ESP_RST_PANIC: return "PANIC";         // crash (software fault)
    case ESP_RST_INT_WDT: return "INT_WDT";     // interrupt watchdog (software hang)
    case ESP_RST_TASK_WDT: return "TASK_WDT";   // task watchdog (software hang)
    case ESP_RST_WDT: return "WDT";             // other watchdog
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";   // supply voltage dropped too low
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}
#endif

}  // namespace

void setup() {
  // Stop motor outputs before starting diagnostics. No serial commands.
  safety.begin();
  drive.begin(micros());
#if ROBOT_ZIGZAG_MODE
  zig.setMaxRunUs(static_cast<uint32_t>(ROBOT_MAX_RUN_MIN) * 60000000UL);
  zig.begin(micros());
#endif
  Serial.begin(115200);
#if ROBOT_WIFI_LOG
  // WiFi starts in its own task on core 0; setup() and the loop never wait for it.
  robot::wifiLogBegin();
  logger.setMirror(robot::wifiLogWrite);
  logger.note("WIFI_LOG AP=" ROBOT_WIFI_AP_SSID " page=http://192.168.4.1\n");
#endif
#ifdef ARDUINO_ARCH_ESP32
  {
    // First line of every run: why the previous run ended (e.g. RESET=BROWNOUT).
    char boot[64];
    const esp_reset_reason_t reason = esp_reset_reason();
    snprintf(boot, sizeof boot, "BOOT RESET=%s\n", resetReasonName(reason));
    logger.note(boot);
#if ROBOT_BROWNOUT_HOLD
    if (reason == ESP_RST_BROWNOUT) {
      brownoutHold = true;
      logger.note("BROWNOUT_HOLD: motors stay stopped - charge / check the battery, then switch "
                  "the power off and on\n");
#if ROBOT_ZIGZAG_MODE
      zig.hold("BROWNOUT");
#endif
    }
#endif
  }
#endif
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
#if ROBOT_ZIGZAG_MODE
  const float yaw = imu.yawDeg();
  const float rate = imu.tracker().rateDps();
  const bool backingOff = cliffStep(ir, [](uint32_t now, uint32_t backedUs) { zig.onCliff(now, backedUs); });
  const auto request = controlFault ? ir
                     : backingOff ? robot::Decision{robot::Motion::Stop, robot::StopReason::CliffRecovery}
                     : zig.tick(floorFault, issuedUs, imu.status(), yaw, rate);
  const auto decision = safety.tick(request.motion, request.reason, issuedUs,
                                   zig.motionBounded(), zig.motionDeadlineUs());
  // Catch an IR fault first sampled by the final motor-output guard too.
  if (decision.reason == robot::StopReason::NoFloorOrIrSignalLost) {
    zig.tick(true, micros(), imu.status(), yaw, rate);
  }
  logger.poll(ranges, decision, digitalRead(16) == HIGH, micros(),
              decision.reason == robot::StopReason::ControlTimeout ? robot::DrivePhase::FaultHeld : zig.drivePhase(),
              zig.turnDirection(), zig.turnSegments(), motorPins(), imu.report());
  // One ZZ line per zigzag state change (lane / turn / shift / hand-over / DONE) and per MPU
  // calibration attempt (imu=CAL2/3 while it recalibrates, CAL_FAIL3/3 when it gave up).
  const bool imuCal = imu.status() == robot::ImuStatus::Calibrating ||
                      imu.status() == robot::ImuStatus::CalibrationFailed;
  const int cal = imuCal ? imu.calibrationAttempt() * 2 +
                               (imu.status() == robot::ImuStatus::CalibrationFailed ? 1 : 0)
                         : 0;
  if (static_cast<int>(zig.phase()) != zzPhase || static_cast<int>(zig.step()) != zzStep ||
      cal != zzCal) {
    char imuText[40] = "";
    if (imuCal)
      snprintf(imuText, sizeof imuText, " imu=%s%u/%u", robot::imuStatusName(imu.status()),
               static_cast<unsigned>(imu.calibrationAttempt()),
               static_cast<unsigned>(robot::kImuMaxCalAttempts));
    else if (imu.reinits() > 0)  // v1.4: I2C bus restarted after lost reads
      snprintf(imuText, sizeof imuText, " imuRe=%u", static_cast<unsigned>(imu.reinits()));
    char line[224];
    const int n = snprintf(line, sizeof line,
                           "ZZ t=%lu phase=%s next=%s lane=%u heading=%.1f sweep=%.1f yaw=%.1f "
                           "realign=%u flips=%u trouble=%u fallback=%u stall=%u%s%s%s\n",
                           static_cast<unsigned long>(millis()), robot::zigPhaseName(zig.phase()),
                           robot::zigStepName(zig.step()), static_cast<unsigned>(zig.lanes()),
                           static_cast<double>(zig.laneHeadingDeg()),
                           static_cast<double>(zig.sweepHeadingDeg()), static_cast<double>(yaw),
                           static_cast<unsigned>(zig.realigns()), static_cast<unsigned>(zig.flips()),
                           static_cast<unsigned>(zig.turnTroubles()),
                           static_cast<unsigned>(zig.fallbacks()),
                           static_cast<unsigned>(zig.stalls()),
                           zig.lastHandOver()[0] ? " why=" : "", zig.lastHandOver(), imuText);
    // Sent whole by the status logger (never blocks, never mixed into another line).
    if (n > 0 && logger.note(line)) {
      zzPhase = static_cast<int>(zig.phase());
      zzStep = static_cast<int>(zig.step());
      zzCal = cal;
    }
  }
#else
  const bool backingOff = cliffStep(ir, [](uint32_t now, uint32_t) { drive.onCliff(now); });
  // v1.4: after a BROWNOUT reset nothing drives (an IR fault is still latched and logged).
  const auto request = controlFault ? ir
                     : backingOff ? robot::Decision{robot::Motion::Stop, robot::StopReason::CliffRecovery}
                     : brownoutHold ? (floorFault ? drive.tick(true, issuedUs)
                                                  : robot::Decision{robot::Motion::Stop,
                                                                    robot::StopReason::NavigationWait})
                     : drive.tick(floorFault, issuedUs);
  const auto decision = safety.tick(request.motion, request.reason, issuedUs,
                                   drive.motionBounded(), drive.motionDeadlineUs());
  // Catch an IR fault first sampled by the final motor-output guard too.
  if (decision.reason == robot::StopReason::NoFloorOrIrSignalLost) {
    drive.tick(true, micros());
  }
  logger.poll(ranges, decision, digitalRead(16) == HIGH, micros(),
              decision.reason == robot::StopReason::ControlTimeout ? robot::DrivePhase::FaultHeld : drive.phase(),
              drive.turnDirection(), drive.turnSegments(), motorPins(), imu.report());
#endif
}
