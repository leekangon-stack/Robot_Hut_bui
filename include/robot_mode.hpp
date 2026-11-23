#pragma once

// ROBOT_TURN_TEST_MODE
//   1 = TURN TEST: after the 5 s start hold the robot only pivots in place,
//       10 x LEFT 90 deg and 10 x RIGHT 90 deg (alternating), prints one TURNTEST line per
//       turn and a TURNTEST_SUMMARY per direction, then stays stopped.
//       No obstacle avoidance, no forward driving. Put the robot in open floor space.
//   0 = normal autonomous obstacle avoidance (autonomy-v4).
// ==> Set to 1 to run the turn measurement again. <==
//
// ROBOT_TURN_TEST_SAME_DIR (only used when ROBOT_TURN_TEST_MODE is 1)
//   1 = 10 x LEFT in a row (H0+90 ... H0+900), then 10 x RIGHT back to H0.
//       The direction changes only once -> shows whether reversing (caster flip) causes stalls.
//   0 = alternate LEFT/RIGHT every turn (H0+90, H0, H0+90, ...), like the first turn test.
#ifndef ROBOT_TURN_TEST_SAME_DIR
#define ROBOT_TURN_TEST_SAME_DIR 1
#endif
#ifndef ROBOT_TURN_TEST_MODE
#define ROBOT_TURN_TEST_MODE 0
#endif

// ROBOT_ZIGZAG_MODE (normal driving, i.e. ROBOT_TURN_TEST_MODE 0)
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
//       Log only (one way): the page cannot drive the robot. Serial log works as before.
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
#define ROBOT_WIFI_AP_SSID "Robot-CV05"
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
//   15 is an assumed safe value for the 3S 2200 mAh pack: the robot cannot measure its battery.
#ifndef ROBOT_MAX_RUN_MIN
#define ROBOT_MAX_RUN_MIN 15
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
