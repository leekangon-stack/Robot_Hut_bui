#include <Arduino.h>
#include "safety_runtime.hpp"
#include "sonar_runtime.hpp"
#include "status_logger.hpp"
#include "boot_drive.hpp"
#include "imu_runtime.hpp"
#include "robot_mode.hpp"
#include "turn_test.hpp"
#include "zigzag.hpp"
#include "wifi_log.hpp"
#ifdef ARDUINO_ARCH_ESP32
#include <esp_system.h>
#endif

namespace {
robot::SafetyRuntime safety;
robot::RangeBank ranges(true);
robot::SonarRuntime sonar(ranges);
robot::StatusLogger logger;
robot::BootDrive drive(ranges);
#if ROBOT_ZIGZAG_MODE && !ROBOT_TURN_TEST_MODE
robot::ZigzagDrive zig(ranges, drive);
int zzPhase = -1, zzStep = -1, zzCal = -1;
#endif
robot::ImuRuntime imu;
bool brownoutHold = false;  // v1.4: started after a BROWNOUT reset (ROBOT_BROWNOUT_HOLD)
#if ROBOT_TURN_TEST_MODE
robot::TurnTest turnTest;
uint32_t traceMs = 0;
#endif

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

#if ROBOT_TURN_TEST_MODE
// Turn-test lines go to Serial and, when enabled, to the WiFi log page.
void out(const char* line) {
  Serial.print(line);
#if ROBOT_WIFI_LOG
  robot::wifiLogWrite(line, strlen(line));
#endif
}

// TURN TEST mode (robot_mode.hpp): pivot-only measurement, same safety path to the motors.
void turnTestLoop() {
  const auto ir = safety.observeIr();
  sonar.poll();
  imu.poll(micros());
  const uint32_t issuedUs = micros();
  const bool fault = ir.reason == robot::StopReason::ControlTimeout ||
                     ir.reason == robot::StopReason::NoFloorOrIrSignalLost;
  const auto request = turnTest.tick(issuedUs, imu.ready(), imu.yawDeg(),
                                     imu.tracker().rateDps(), fault);
  const auto decision = safety.tick(request.motion, request.reason, issuedUs,
                                    turnTest.bounded(), turnTest.deadlineUs());
  if (decision.reason == robot::StopReason::NoFloorOrIrSignalLost ||
      decision.reason == robot::StopReason::ControlTimeout) {
    turnTest.tick(micros(), imu.ready(), imu.yawDeg(), 0, true);
  }
  char line[200];
  robot::TurnResult result;
  if (turnTest.takeResult(result)) {
    robot::formatTurnResult(line, sizeof line, result);
    out(line);
  }
  if (turnTest.takeSummary()) {
    robot::formatTurnSummary(line, sizeof line, true, turnTest.left());
    out(line);
    robot::formatTurnSummary(line, sizeof line, false, turnTest.right());
    out(line);
    snprintf(line, sizeof line, "TURNTEST_END state=%s base=%.1f yaw=%.1f\n",
                  robot::turnTestStateName(turnTest.state()),
                  static_cast<double>(turnTest.baseDeg()), static_cast<double>(imu.yawDeg()));
    out(line);
  }
  // Trace: every 50 ms while turning (to see the coast), otherwise every 500 ms.
  const uint32_t nowMs = millis();
  const uint32_t period = turnTest.state() == robot::TurnTestState::Turning ? 50u : 500u;
  if (nowMs - traceMs >= period) {
    traceMs = nowMs;
    const uint8_t pins = motorPins();
    char yaw[16];
    if (imu.ready()) snprintf(yaw, sizeof yaw, "%.1f", static_cast<double>(imu.yawDeg()));
    else snprintf(yaw, sizeof yaw, "?%s", robot::imuStatusName(imu.status()));
    snprintf(line, sizeof line, "TT t=%lu state=%s yaw=%s target=%.1f rate=%.0f PINS=%u%u%u%u IR=%d\n",
                  static_cast<unsigned long>(nowMs), robot::turnTestStateName(turnTest.state()),
                  yaw, static_cast<double>(turnTest.turn().targetDeg()),
                  static_cast<double>(imu.tracker().rateDps()),
                  pins & 1u, (pins >> 1) & 1u, (pins >> 2) & 1u, (pins >> 3) & 1u,
                  digitalRead(16) == HIGH ? 1 : 0);
    out(line);
  }
}
#endif
}  // namespace

void setup() {
  // Stop motor outputs before starting diagnostics. No serial commands.
  safety.begin();
  drive.begin(micros());
#if ROBOT_ZIGZAG_MODE && !ROBOT_TURN_TEST_MODE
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
#if ROBOT_TURN_TEST_MODE
    out(boot);
#else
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
#endif
  }
#endif
  sonar.begin();
  imu.begin(micros());  // calibrates inside the 5 s boot hold; a missing MPU never stops the robot
#if ROBOT_TURN_TEST_MODE
  turnTest.begin(micros(), ROBOT_TURN_TEST_SAME_DIR ? robot::TurnPattern::SameDirection
                                                    : robot::TurnPattern::Alternate);
  Serial.printf("MODE=TURN_TEST PATTERN=%s: pivot only, 10x LEFT 90 / 10x RIGHT 90, no obstacle"
                " avoidance. Set ROBOT_TURN_TEST_MODE to 0 in include/robot_mode.hpp for normal"
                " driving.\n", robot::turnPatternName(turnTest.pattern()));
#endif
}

void loop() {
#if ROBOT_TURN_TEST_MODE
  turnTestLoop();
  return;
#endif
  // Observe IR without repeatedly pulsing running motors off/on.
  const auto ir = safety.observeIr();
  sonar.poll();
  imu.poll(micros());
  const uint32_t issuedUs = micros();
  const bool controlFault = ir.reason == robot::StopReason::ControlTimeout;
  const bool floorFault = ir.reason == robot::StopReason::NoFloorOrIrSignalLost;
#if ROBOT_ZIGZAG_MODE && !ROBOT_TURN_TEST_MODE
  const float yaw = imu.yawDeg();
  const float rate = imu.tracker().rateDps();
  const auto request = controlFault ? ir : zig.tick(floorFault, issuedUs, imu.status(), yaw, rate);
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
  // v1.4: after a BROWNOUT reset nothing drives (an IR fault is still latched and logged).
  const auto request = controlFault ? ir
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
