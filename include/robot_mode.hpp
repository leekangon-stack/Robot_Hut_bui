#pragma once

// ROBOT_ZIGZAG_MODE
//   1 = zigzag lanes with the MPU6050 (falls back to obstacle avoidance when needed)
//   0 = obstacle avoidance only (autonomy-v4, as before the MPU)
// (Host tests on the PC build 0; the zigzag has its own 2D simulation test.)
#ifndef ROBOT_ZIGZAG_MODE
#ifdef ARDUINO_ARCH_ESP32
#define ROBOT_ZIGZAG_MODE 1
#else
#define ROBOT_ZIGZAG_MODE 0
#endif
#endif

// ROBOT_WIFI_LOG
//   1 = the robot makes its own WiFi (access point) and shows the live log on a web page:
//       connect the phone/laptop to ROBOT_WIFI_AP_SSID, open http://192.168.4.1
//       2026-11-29: the page also controls the robot (E-stop, run / pause / resume, run time
//       limit, hold-to-drive) - see remote_control.hpp. Serial log works as before.
//   0 = no WiFi at all (exactly the old firmware).
// Transmit power is kept low (ROBOT_WIFI_TX_QDBM, 0.25 dBm steps) to limit the radio
// current peaks: the sonar already loses its signal when the 5 V rail sags (log 10-11/11).
#ifndef ROBOT_WIFI_LOG
#ifdef ARDUINO_ARCH_ESP32
#define ROBOT_WIFI_LOG 1
#else
#define ROBOT_WIFI_LOG 0
#endif
#endif
#ifndef ROBOT_WIFI_AP_SSID
#define ROBOT_WIFI_AP_SSID "Robot Hutbui"  // 2026-12-12: renamed (was Robot-CV05)
#endif
#ifndef ROBOT_WIFI_AP_PASS
#define ROBOT_WIFI_AP_PASS "robotcv05"   // at least 8 characters
#endif
#ifndef ROBOT_WIFI_TX_QDBM
#define ROBOT_WIFI_TX_QDBM 34            // 8.5 dBm, plenty for one room
#endif

// ROBOT_MAX_RUN_MIN (zigzag mode only)
//   Minutes after power-on at which the robot stops for good (ZZ line: phase=DONE
//   why=TIME_LIMIT; reset to run again). 0 = no limit. At most 70 (micros() wraps at 71 min).
//   15 was an assumed safe value for the 3S 2200 mAh pack: the robot cannot measure its battery.
//   2026-12-22: 15 -> 10, the longest time the phone page offers now (3 / 5 / 10, user choice).
//   The time chosen on the page is kept in flash; a stored 15 falls back to this value.
#ifndef ROBOT_MAX_RUN_MIN
#define ROBOT_MAX_RUN_MIN 10
#endif
#if ROBOT_MAX_RUN_MIN < 0 || ROBOT_MAX_RUN_MIN > 70
#error "ROBOT_MAX_RUN_MIN must be 0..70"
#endif

// ROBOT_BROWNOUT_HOLD (v1.4, 2026-11-23)
//   1 = after a reset caused by a supply brownout (BOOT RESET=BROWNOUT) the robot does NOT
//       drive: motors stay stopped until the power is switched off and on again
//       (zigzag: ZZ ... phase=DONE why=BROWNOUT). A weak battery that resets the ESP32 at motor
//       starts would otherwise restart the run again and again - and every restart also
//       restarts the ROBOT_MAX_RUN_MIN clock, so the LiPo could be drained far too low
//       (floor log 19/11 21:02: two BROWNOUT boots, each drove on).
//   0 = drive after any reset (old behaviour).
#ifndef ROBOT_BROWNOUT_HOLD
#define ROBOT_BROWNOUT_HOLD 1
#endif

// ROBOT_IR_ENABLED (2026-11-30)
//   1 = floor IR (GPIO16, LM393) is used: HIGH = no floor -> stop / cliff back-off (normal).
//   0 = TEMPORARY: the IR is ignored (read as "floor seen"). NO cliff / drop protection and no
//       IR stop at all - only for a flat floor while the sensor is broken. Every boot logs
//       IR_DISABLED (the phone page no longer shows a warning for it, 2026-12-12).
//   2026-11-30: the user's LM393 module was faulty -> 0 on the ESP32 for a while.
//   2026-12-12: back to 1 on the ESP32 (user request).
#ifndef ROBOT_IR_ENABLED
#define ROBOT_IR_ENABLED 1
#endif

// ROBOT_STRAIGHT_HOLD (2026-12-22)
//   1 = while driving forward the MPU keeps the robot on its heading by cutting the faster wheel
//       for a few ms at a time (straight_hold.hpp). Needs a calibrated MPU, else nothing is cut.
//   0 = both wheels always at full voltage, as before (stop and turn back at 8 deg only).
#ifndef ROBOT_STRAIGHT_HOLD
#define ROBOT_STRAIGHT_HOLD 1
#endif

// ROBOT_LEFT_MOTOR_REVERSED (2026-12-18)
//   1 = the motor on L298N IN1/IN2 (GPIO4/5 = the LEFT wheel: turn left 0110 drives it
//       backward) is wired the other way round. The firmware swaps GPIO4 and GPIO5, so every
//       command keeps its meaning and the log still prints PINS=1010 for forward.
//   0 = wiring as before 18/12.
//   2026-12-18: new motors fitted. Phone test: forward -> turned LEFT, left -> forward,
//   reverse -> turned RIGHT (one pulse), right -> backward = exactly the IN1/IN2 motor running
//   backward while the IN3/IN4 motor is right. Swapping that motor's two wires at OUT1/OUT2 of
//   the L298N fixes the same thing in hardware - then set this back to 0.
#ifndef ROBOT_LEFT_MOTOR_REVERSED
#define ROBOT_LEFT_MOTOR_REVERSED 1
#endif
