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
