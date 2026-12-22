#include <Arduino.h>
#include "safety_runtime.hpp"
#include "sonar_runtime.hpp"
#include "status_logger.hpp"
#include "boot_drive.hpp"
#include "imu_runtime.hpp"
#include "robot_mode.hpp"
#include "straight_hold.hpp"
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
    // 2026-12-22 (B): all but STILL_NO_FLOOR can be released from the phone (remoteStep).
    const robot::IrFaultWhy why = safety.irFaultWhy();
    snprintf(line, sizeof line, "IR_HELD why=%s: stopped until %s\n", robot::irFaultWhyName(why),
             why == robot::IrFaultWhy::StillNoFloor ? "reset" : "Run / Pause on the phone or reset");
    loggedIrHeld = logger.note(line);
  }
  return ir.reason == robot::StopReason::CliffRecovery;
}

#if ROBOT_WIFI_LOG
// 2026-11-29 phone control (remote_control.hpp). The web task fills the inbox; here it becomes
// planner actions (pause / resume / restart / e-stop) and manual motions. Manual motions go
// through gateManual (sonar limits), RangeBank::decide and SafetyRuntime like any other.
robot::RemoteControl remote;
robot::RemoteInbox inbox;
uint32_t seenTime = 0;
uint32_t statusMs = 0;

void remoteNote(const char* what) {
  char line[64];
  snprintf(line, sizeof line, "REMOTE %s\n", what);
  logger.note(line);
}

// 2026-12-22 (B): Run / Pause on the phone releases a held IR stop once the floor has been seen
// for kIrUnlockUs. Not after a BROWNOUT reset. True = released, the planner must be cleared too.
bool unlockIr(robot::Decision& ir) {
  if (ir.reason != robot::StopReason::NoFloorOrIrSignalLost || brownoutHold) return false;
  if (!remote.unlockPressed(inbox) || !safety.releaseIr()) return false;
  ir = safety.observeIr();
  loggedIrHeld = false;
  remote.restartOnResume();
  remoteNote("UNLOCK");
  return true;
}

// Phone buttons -> planner action, with the log lines for mode changes and refused runs.
robot::RemoteAction remoteStep(const robot::Decision& ir, uint32_t nowUs) {
  const bool held = ir.reason == robot::StopReason::NoFloorOrIrSignalLost;
  const bool noFloor = ir.reason == robot::StopReason::FloorWait;
  const bool calibrating = imu.status() == robot::ImuStatus::Calibrating;
  const auto act = remote.update(inbox, nowUs, !held && !noFloor,
                                 !held && !noFloor && !calibrating);
  if (remote.modeChanged()) remoteNote(remote.avoid() ? "MODE avoid" : "MODE zigzag");
  if (remote.runRefused()) remoteNote(held ? "RUN refused (IR held)" : "RUN refused (no floor)");
  return act;
}

// Motion while the planner is paused (phone: PAUSED or ESTOP).
robot::Decision manualRequest(uint32_t nowUs, bool floorFault) {
  using robot::Motion;
  // 2026-12-22: nobody retried the sonars while paused, so one sonar silent for 2 s locked the
  // manual drive until Run / Resume (logs 12/12..21/12: 31 starts, in 19 of them a press was
  // refused with all three sonars reading). Now a new recovery window opens at once; it still
  // takes 3 good samples in a row of every sonar before decide() lets a motion through.
  if (ranges.health() == robot::RangeHealth::FaultHeld) ranges.retryRecovery(nowUs);
  // 2026-12-22 (C): moving while the gyro calibrates spoils the calibration.
  if (imu.status() == robot::ImuStatus::Calibrating)
    return {Motion::Stop, robot::StopReason::BootWait};
  if (remote.mode() != robot::RemoteMode::Paused || brownoutHold || floorFault)
    return {Motion::Stop, robot::StopReason::RemoteStop};
  const Motion want = remote.manual(inbox, nowUs);
  if (want == Motion::Stop) return {Motion::Stop, robot::StopReason::RemoteStop};
  const Motion gated = robot::gateManual(want, ranges.sample(0).cm, ranges.sample(1).cm,
                                         ranges.sample(2).cm);
  if (gated == Motion::Stop) return {Motion::Stop, robot::StopReason::PathBlocked};
  if (remote.lastApplied() == Motion::Stop) ranges.acknowledgeAssessment(nowUs);
  return ranges.decide(gated, nowUs);
}

// Status for the page, every 100 ms.
void publishStatus(const robot::Decision& decision, bool planner, const char* phase,
                   const char* why, uint16_t lanes, uint32_t runUs, uint32_t limitUs, bool zz) {
  const uint32_t ms = millis();
  if (ms - statusMs < 100u) return;
  statusMs = ms;
  robot::RemoteStatus s;
  s.mode = static_cast<uint8_t>(remote.mode());
  snprintf(s.phase, sizeof s.phase, "%s", phase);
  snprintf(s.why, sizeof s.why, "%s", why);
  s.lanes = lanes;
  s.runS = runUs / 1000000u;
  s.limitS = limitUs / 1000000u;
  s.held = decision.reason == robot::StopReason::NoFloorOrIrSignalLost ? 1
         : decision.reason == robot::StopReason::ControlTimeout ? 2 : 0;
  if (s.held == 1) snprintf(s.irWhy, sizeof s.irWhy, "%s", robot::irFaultWhyName(safety.irFaultWhy()));
  s.brownout = brownoutHold ? 1 : 0;
  s.cliffs = safety.cliffs();
  s.driving = !planner && decision.motion != robot::Motion::Stop ? 1 : 0;
  s.zigzag = zz ? 1 : 0;
  s.newMode = remote.newMode() ? 1 : 0;
  s.cal = imu.status() == robot::ImuStatus::Calibrating ? 1 : 0;
  s.irWait = decision.reason == robot::StopReason::FloorWait ? 1 : 0;
  s.irOk = s.held == 1 && !brownoutHold && safety.irReleasable() ? 1 : 0;
  robot::wifiRemotePublish(s);
}
#endif

#if ROBOT_STRAIGHT_HOLD
// 2026-12-22 straight driving (straight_hold.hpp): after every decision, cut the faster wheel for
// a few ms if the robot leaves its heading. One log line per straight run of 0.8 s or more:
//   HOLD t=<ms> run=<ms> cutL=<ms> cutR=<ms> err=<deg> learned=<%>
// err: heading error at the end (+ = left of the heading, - = right, like YAW); learned: steady
// share cut from the left wheel (- = from the right one).
robot::StraightHold hold;
bool holdDriving = false;

void holdStraight(robot::Motion applied, bool hasTarget, float targetDeg) {
  const bool forward = applied == robot::Motion::Forward;
  safety.trim(hold.tick(forward, imu.ready(), imu.yawDeg(), imu.tracker().rateDps(), hasTarget,
                        targetDeg, micros()));
  if (holdDriving && !forward && imu.ready() && hold.runUs() >= 800000UL) {
    char line[112];
    snprintf(line, sizeof line, "HOLD t=%lu run=%lu cutL=%lu cutR=%lu err=%.1f learned=%.1f%%\n",
             static_cast<unsigned long>(millis()), static_cast<unsigned long>(hold.runUs() / 1000u),
             static_cast<unsigned long>(hold.cutLeftUs() / 1000u),
             static_cast<unsigned long>(hold.cutRightUs() / 1000u),
             static_cast<double>(hold.errDeg()), static_cast<double>(hold.learned() * 100.0f));
    logger.note(line);
  }
  holdDriving = forward;
}
#endif

// Real output level of motor pins GPIO4..7 (bit0 = GPIO4), for diagnostics only.
// With ROBOT_LEFT_MOTOR_REVERSED the GPIO4/GPIO5 levels are swapped back, so PINS= keeps
// the documented meaning (1010 forward, 0101 reverse, 0110 left, 1001 right). 2026-12-22: now
// and then 0010 / 1000 with MOTOR=FORWARD = left / right wheel cut for a moment (holdStraight).
uint8_t motorPins() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 4; ++i)
    if (digitalRead(4 + i) == HIGH) mask |= static_cast<uint8_t>(1u << i);
#if ROBOT_LEFT_MOTOR_REVERSED
  mask = static_cast<uint8_t>((mask & 0xCu) | ((mask & 1u) << 1) | ((mask >> 1) & 1u));
#endif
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
#if ROBOT_ZIGZAG_MODE
  {  // run time limit chosen on the phone (kept in flash), else ROBOT_MAX_RUN_MIN
    const uint8_t minutes = robot::wifiRemoteLoadMinutes(ROBOT_MAX_RUN_MIN);
    zig.setMaxRunUs(static_cast<uint32_t>(minutes) * 60000000UL);
    char line[48];
    snprintf(line, sizeof line, "RUN_LIMIT min=%u\n", static_cast<unsigned>(minutes));
    logger.note(line);
  }
#endif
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
#if !ROBOT_IR_ENABLED
  // robot_mode.hpp: floor IR switched off (temporary, broken LM393): no cliff protection.
  logger.note("IR_DISABLED: floor IR ignored (ROBOT_IR_ENABLED 0) - no drop protection\n");
#endif
  sonar.begin();
  imu.begin(micros());  // calibrates inside the 5 s boot hold; a missing MPU never stops the robot
}

void loop() {
  // Observe IR without repeatedly pulsing running motors off/on.
  auto ir = safety.observeIr();
  sonar.poll();
  imu.poll(micros());
#if ROBOT_WIFI_LOG
  robot::wifiRemoteRead(inbox);
  if (unlockIr(ir)) {
#if ROBOT_ZIGZAG_MODE
    zig.clearFault(micros());
#else
    drive.clearFloorHold(micros());
#endif
  }
#endif
  const uint32_t issuedUs = micros();
  const bool controlFault = ir.reason == robot::StopReason::ControlTimeout;
  const bool floorFault = ir.reason == robot::StopReason::NoFloorOrIrSignalLost;
#if ROBOT_ZIGZAG_MODE
  const float yaw = imu.yawDeg();
  const float rate = imu.tracker().rateDps();
#if ROBOT_WIFI_LOG
  if (inbox.time != seenTime) {
    seenTime = inbox.time;
    zig.setMaxRunUs(static_cast<uint32_t>(inbox.minutes) * 60000000UL);
    char what[24];
    snprintf(what, sizeof what, "TIME min=%u", static_cast<unsigned>(inbox.minutes));
    remoteNote(what);
  }
  switch (remoteStep(ir, issuedUs)) {
    case robot::RemoteAction::Pause: zig.pause(issuedUs); remoteNote("PAUSE"); break;
    case robot::RemoteAction::EStop: zig.pause(issuedUs); remoteNote("ESTOP"); break;
    case robot::RemoteAction::Resume: zig.resume(issuedUs); remoteNote("RESUME"); break;
    case robot::RemoteAction::Restart:
      // 2026-12-22 (C): a failed / lost MPU gets a new calibration instead of needing a reset.
      // Motors off first: the bus restart may take a few ms. Zigzag waits in BOOT meanwhile.
      if (!remote.avoid() && (imu.status() == robot::ImuStatus::CalibrationFailed ||
                              imu.status() == robot::ImuStatus::Lost)) {
        safety.tick(robot::Motion::Stop, robot::StopReason::BootWait);
        remoteNote(imu.recalibrate(micros()) ? "IMU recalibrate" : "IMU no answer");
      }
      zig.setReactiveOnly(remote.avoid());
      remoteNote(!zig.restart(issuedUs, yaw, imu.status()) ? "RUN refused (held)"
                 : remote.avoid()                          ? "RUN avoid"
                                                           : "RUN zigzag");
      break;
    default: break;
  }
  const bool planner = remote.plannerActive();
#else
  const bool planner = true;
#endif
  // 2026-12-22 (A): nobody drives now -> picking the robot up is not an IR fault.
  safety.setParked(!planner || zig.phase() == robot::ZigPhase::Done);
  const bool backingOff = cliffStep(ir, [&](uint32_t now, uint32_t backedUs) {
#if ROBOT_WIFI_LOG
    if (!planner) { remote.noteCliff(); return; }  // driven by hand: no forward until a pivot
#endif
    zig.onCliff(now, backedUs);
  });
  robot::Decision request{robot::Motion::Stop, robot::StopReason::None};
  bool bounded = false;
  uint32_t deadlineUs = 0;
  if (controlFault) {
    request = ir;
  } else if (backingOff) {
    request = {robot::Motion::Stop, robot::StopReason::CliffRecovery};
  } else if (planner) {
    request = zig.tick(floorFault, issuedUs, imu.status(), yaw, rate);
    bounded = zig.motionBounded();
    deadlineUs = zig.motionDeadlineUs();
  } else {
#if ROBOT_WIFI_LOG
    if (floorFault) zig.tick(true, issuedUs, imu.status(), yaw, rate);  // latch FAULT_HELD
    request = manualRequest(issuedUs, floorFault);
    bounded = remote.bounded();
    deadlineUs = remote.deadlineUs();
#endif
  }
  const auto decision = safety.tick(request.motion, request.reason, issuedUs, bounded, deadlineUs);
#if ROBOT_STRAIGHT_HOLD
  {
    float target = 0;
    const bool hasTarget = planner && zig.holdHeading(target);
    holdStraight(decision.motion, hasTarget, target);
  }
#endif
#if ROBOT_WIFI_LOG
  remote.applied(decision.motion, micros());
  publishStatus(decision, planner, robot::zigPhaseName(zig.phase()), zig.lastHandOver(),
                zig.lanes(), zig.runUs(), zig.maxRunUs(), true);
#endif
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
    // 2026-12-21: dead-end back-out pulses so far (BootDrive, kDeadEndMaxPulses), when any;
    // U-turns started/completed (A) and reverse pulses that did not move (C, zigzag + reactive).
    char backText[64] = "";
    {
      int k = 0;
      if (drive.backOutPulses() > 0)
        k += snprintf(backText + k, sizeof backText - k, " backout=%u",
                      static_cast<unsigned>(drive.backOutPulses()));
      if (zig.uturns() > 0 && k >= 0 && k < static_cast<int>(sizeof backText))
        k += snprintf(backText + k, sizeof backText - k, " uturn=%u/%u",
                      static_cast<unsigned>(zig.uturnsDone()), static_cast<unsigned>(zig.uturns()));
      const unsigned rear = static_cast<unsigned>(zig.rearStuck()) + drive.rearStuck();
      if (rear > 0 && k >= 0 && k < static_cast<int>(sizeof backText))
        snprintf(backText + k, sizeof backText - k, " rear=%u", rear);
    }
    char line[224];
    const int n = snprintf(line, sizeof line,
                           "ZZ t=%lu phase=%s next=%s lane=%u heading=%.1f sweep=%.1f yaw=%.1f "
                           "realign=%u flips=%u trouble=%u fallback=%u stall=%u%s%s%s%s\n",
                           static_cast<unsigned long>(millis()), robot::zigPhaseName(zig.phase()),
                           robot::zigStepName(zig.step()), static_cast<unsigned>(zig.lanes()),
                           static_cast<double>(zig.laneHeadingDeg()),
                           static_cast<double>(zig.sweepHeadingDeg()), static_cast<double>(yaw),
                           static_cast<unsigned>(zig.realigns()), static_cast<unsigned>(zig.flips()),
                           static_cast<unsigned>(zig.turnTroubles()),
                           static_cast<unsigned>(zig.fallbacks()),
                           static_cast<unsigned>(zig.stalls()), backText,
                           zig.lastHandOver()[0] ? " why=" : "", zig.lastHandOver(), imuText);
    // Sent whole by the status logger (never blocks, never mixed into another line).
    if (n > 0 && logger.note(line)) {
      zzPhase = static_cast<int>(zig.phase());
      zzStep = static_cast<int>(zig.step());
      zzCal = cal;
    }
  }
#else
#if ROBOT_WIFI_LOG
  switch (remoteStep(ir, issuedUs)) {
    case robot::RemoteAction::Pause: remoteNote("PAUSE"); break;
    case robot::RemoteAction::EStop: remoteNote("ESTOP"); break;
    case robot::RemoteAction::Resume:
    case robot::RemoteAction::Restart: drive.resume(issuedUs); remoteNote("RUN"); break;
    default: break;
  }
  const bool planner = remote.plannerActive();
#else
  const bool planner = true;
#endif
  safety.setParked(!planner);
  const bool backingOff = cliffStep(ir, [&](uint32_t now, uint32_t) {
#if ROBOT_WIFI_LOG
    if (!planner) { remote.noteCliff(); return; }
#endif
    drive.onCliff(now);
  });
  // v1.4: after a BROWNOUT reset nothing drives (an IR fault is still latched and logged).
  robot::Decision request{robot::Motion::Stop, robot::StopReason::None};
  bool bounded = false;
  uint32_t deadlineUs = 0;
  if (controlFault) {
    request = ir;
  } else if (backingOff) {
    request = {robot::Motion::Stop, robot::StopReason::CliffRecovery};
  } else if (brownoutHold) {
    request = floorFault ? drive.tick(true, issuedUs)
                         : robot::Decision{robot::Motion::Stop, robot::StopReason::NavigationWait};
  } else if (planner) {
    request = drive.tick(floorFault, issuedUs);
    bounded = drive.motionBounded();
    deadlineUs = drive.motionDeadlineUs();
  } else {
#if ROBOT_WIFI_LOG
    if (floorFault) drive.tick(true, issuedUs);
    request = manualRequest(issuedUs, floorFault);
    bounded = remote.bounded();
    deadlineUs = remote.deadlineUs();
#endif
  }
  const auto decision = safety.tick(request.motion, request.reason, issuedUs, bounded, deadlineUs);
#if ROBOT_STRAIGHT_HOLD
  holdStraight(decision.motion, false, 0);
#endif
#if ROBOT_WIFI_LOG
  remote.applied(decision.motion, micros());
  publishStatus(decision, planner,
                drive.phase() == robot::DrivePhase::BootWait ? "BOOT" : "REACTIVE", "", 0,
                micros(), 0, false);
#endif
  // Catch an IR fault first sampled by the final motor-output guard too.
  if (decision.reason == robot::StopReason::NoFloorOrIrSignalLost) {
    drive.tick(true, micros());
  }
  logger.poll(ranges, decision, digitalRead(16) == HIGH, micros(),
              decision.reason == robot::StopReason::ControlTimeout ? robot::DrivePhase::FaultHeld : drive.phase(),
              drive.turnDirection(), drive.turnSegments(), motorPins(), imu.report());
#endif
}
