#pragma once
#include <cstdint>
#include "boot_drive.hpp"
#include "range_bank.hpp"
#include "turn_controller.hpp"
#include "yaw_tracker.hpp"

namespace robot {
// Zigzag (boustrophedon) coverage with the MPU6050 and the three sonars.
//
//   lane 0: drive along H0 until the front (or a side) is blocked
//   lane end: turn to the sweep heading S (H0-90 at first), drive sideways kZzShiftUs,
//             turn to the next lane heading (H0+180), drive back; then the same with H0 ...
//   All turns aim at ABSOLUTE headings (H0, H0+180, S), so turn errors do not add up.
//   If S is blocked (far wall reached) the sweep direction flips once (S += 180).
//   The second flip in one region (or the first one when lane 1 started against the wall on
//   the far side of the sweep) means the region is swept: phase DONE, motors stopped until reset.
//   If both sweep directions are blocked, a turn fails, a lane start keeps being blocked or
//   the robot is boxed in, it hands over to the reactive BootDrive (autonomy-v4) until it has
//   driven forward freely again, then restarts the lanes on the nearest grid heading.
//   While the MPU6050 (re)calibrates the robot stands still in BOOT; without a working MPU6050
//   it stays in reactive mode.
// Safety is unchanged: every motion goes through RangeBank::decide and the SafetyRuntime;
// IR fault holds until reset.

// Lanes run close to walls, so the lane ends nearer than the 30 cm of the reactive mode.
// Front is sampled every ~195 ms (6.6 cm at 34 cm/s) and the robot brakes a few cm more.
// v5 (2026-11-11): was 18 cm. Floor logs 2026-11-10/11: the stop was decided at a front reading
// of 12..17 cm and the robot ended 5..8 cm from the wall (log 2 lane 8: 6.9 cm with the left
// front corner at 3.0 cm; log 3: 5.3..8.2 cm; log 4: 5.6..6.7 cm), so almost every lane end
// needed a backup. 22 cm -> it should end ~10..15 cm from the wall. (24 was proposed; the 2D
// simulation then lost ~10 % coverage in the furnished room, below the reactive mode; 22 keeps
// v4 coverage: empty 69.5 %, furnished 32.5 %, 4.5 x 3.5 m 72.3 %.)
// 2026-12-12: 22 -> 18 (user request: get closer to walls). Floor log 12/12 (caster fitted):
// stops decided at a front reading of 19.2..23.3 cm settled at 15.6..17.9 cm (21.8 -> 17.9,
// 22.1 -> 16.1, 20.4 -> 15.9, 23.3 -> 16.8, 19.2 -> 15.6: 3.6..6.5 cm of coast), i.e. ~16 cm
// from the wall while a pivot needs only ~2 cm ahead (28 cm corner circle - 26 cm axle) + 3 cm
// margin. 18 should end ~12 cm from the wall (v4 with 18 once ended 5..8 cm, weak battery and
// no caster then). Not re-simulated (user no longer uses the simulation).
// 2026-12-17: 18 -> 10 (user request: the robot ends far from the wall, a pivot has room to
// spare ahead; wanted ~5 cm). A stop decided at threshold T ends ~T - 5 cm: each sonar is
// sampled every ~0.2 s (~4 cm at the 20.5 cm/s measured on 15/12 with the suction motor), and
// the robot coasts ~3 cm after the stop (15/12; 3.6..6.5 cm on 12/12, lighter). 10 -> ends
// ~3..7 cm. A threshold of 5 itself would end at the wall.
// 2026-12-18: 10 -> 15 (user request, +5 cm on all lane/shift stop limits). New motors fitted
// 18/12 (left one wired reversed, ROBOT_LEFT_MOTOR_REVERSED); the user sees the robot drive
// clearly faster, so it travels further between two sonar samples and coasts further after the
// stop (speed not measured yet: 17..21 cm/s on 17/12 with the old motors).
// 2026-12-20: 15 -> 20 (user approved). Floor log 20/12 (new motors, firmware 18/12 with the 10
// cm stop): forward 40..55 cm/s once up to speed (55.0 -> 15.6 cm in 1 s, 69.9 -> 18.9 cm in
// 0.87 s; ~10..17 cm in the first 0.5 s), 2.3 x the 17..21 cm/s of 17/12. The front sonar is
// sampled every ~0.2 s = ~9 cm of travel, and after the triggering sample the robot still moves
// 5..7 cm (9.1 -> 2.3, 9.5 -> 3.9, 9.8 -> 3.3, 7.8 -> 2.6 cm): 5..16 cm from the last sample to
// standstill. With 10, 7 of 9 front stops settled at <= 3.9 cm, 5 touching (2.0..2.3 cm). 20 ->
// worst case ~4 cm, typically ~5..14 cm (~10). 15 would still touch sometimes.
constexpr float kZzFrontStopCm = 20.0f;     // lane / shift: stop at this front distance
// A lane only starts with this much room ahead (stop + 6 cm, as before: was 25 with stop 18,
// 28 with stop 22, 24 with stop 18).
// 2026-12-18: 16 -> 21 with the front stop 10 -> 15 (faster new motors, user request +5 cm).
// 2026-12-20: 21 -> 26 with the front stop 15 -> 20 (stop + 6; speed measured 40..55 cm/s).
constexpr float kZzFrontStartCm = 26.0f;
// Side sonars look forward-diagonally: driving parallel to a wall (lanes along it, the shift
// along the end wall) they read ~1.4 x the gap + offset. Lower limits than the reactive 15 cm
// let lanes and shifts run close to walls; front limits still stop any head-on approach.
// 2026-12-12: lane side stop 13 -> 11 (~8 -> ~6.5 cm gap; user request). Floor log 12/12: driving
// by hand along walls was stopped at L 9.4..12.1 / R 10.8..11.2 cm. SIDE_CLOSING still ends a
// lane when a side reading falls fast. Shift side stop unchanged.
// 2026-12-17: lane 11 -> 8 (gap ~4 cm = 8 x sin 45 - 1.5), shift 13 -> 10 (gap ~5.5 cm), with the
// front stop 18 -> 10 (user request). Also the manual-drive side limit. Very close to a smooth
// wall a 45 deg sonar may get no echo at all; SIDE_CLOSING still catches fast approaches.
// 2026-12-18: lane 8 -> 13 (gap ~7.7 cm), shift 10 -> 15 (gap ~9 cm): new motors drive faster
// (user request +5 cm, speed not measured yet). Also the manual-drive side limit.
constexpr float kZzSideStopCm = 13.0f;      // lane: stop at this side distance (~7.7 cm gap)
constexpr float kZzShiftSideStopCm = 15.0f; // shift (end wall is ~25 cm beside the body)
// Lane end closer than this: one short backup (200 ms, ~5 cm) before pivoting. Measured
// 2026-11-07: lanes often end 9..10 cm from the wall and a pivot that close stalled once.
// 2026-12-12: 11 -> 8 with the front stop at 18 (lanes should now end ~12 cm, sometimes 8..11;
// the pivot needs ~5 cm ahead incl. margin, and the caster is fitted since that stall).
// 2026-12-17: 8 -> 5 with the front stop 18 -> 10 (lanes should end ~3..7 cm): the front
// corners swing ~2..4 cm ahead of the bumper in a pivot; below 5 one pulse (~6 cm) first.
// 2026-12-18: 5 -> 10 with the front stop 10 -> 15 (faster new motors, user request +5 cm):
// keeps the same relation to the front stop; lane ends may now back up more often.
constexpr float kZzReverseTriggerCm = 10.0f;
// Sideways shift needs this much room ahead (unchanged; 32 cost ~7 % coverage in the furnished
// simulation because fewer shifts were tried).
// 2026-12-12: 28 -> 24 with the front stop 22 -> 18 (stop + 6): the last lane runs ~4 cm closer
// to the side wall.
// 2026-12-17: 24 -> 16 with the front stop 18 -> 10 (stop + 6).
// 2026-12-18: 16 -> 21 with the front stop 10 -> 15 (faster new motors, user request +5 cm).
// 2026-12-20: 21 -> 26 with the front stop 15 -> 20 (stop + 6; speed measured 40..55 cm/s).
constexpr float kZzShiftMinFrontCm = 26.0f;
// v5: a half turn (>= this many degrees) may go either way: it goes to the side whose diagonal
// sonar reads more. Log 4 (2026-11-11, 59.8 s): a 178 deg turn always went left, the left
// sonar dropped to 4.0 cm, the retry went left again (3.6 cm) while the right read 43..50 cm.
// After a half turn got too close on its turning side, the following turns go the other way
// round (in steps of at most 179 deg) until the next lane or shift starts.
constexpr float kZzHalfTurnDeg = 170.0f;
// v5: the last shift ended with the far wall closer than kZzShiftMinFrontCm, so the next shift
// in this direction is impossible. If, at the end of the next lane, the side memory on the
// sweep side also reads below this (diagonal 35 cm ~ 23 cm gap: that wall runs beside the
// lane), the robot does not pivot toward it at all and flips / finishes at once.
// Log 1 (2026-11-10): the pivot toward that wall was only stopped at 9.2 cm (TURN_TOO_CLOSE).
constexpr float kZzFarWallSideCm = 35.0f;
// v5.1 (2026-11-11): escape from a dead end. When no side has room to pivot at the lane end,
// back straight out along the lane just driven (that floor and strip were clear moments ago)
// in the same bounded 200 ms reverse pulses, giving back the side memory of the strip left
// behind, until one side has room; only then hand over to the reactive mode. Floor log v5 #2
// (2026-11-11): in a ~55 cm wide pocket the reactive mode stood still for 3 x 20 s (60 of
// 125 s). Blind motion: at most kZzEscapeMaxCm and never more than this lane drove forward
// (minus kZzEscapeMarginCm), only while still facing the lane (kZzEscapeMaxDevDeg).
// v1.2: while backing out the planner also LOOKS: after every pulse the current diagonal
// readings are remembered with the standing-still rule (kZzSideNotEndWallRatio), because
// popSides only forgets. Floor log 16/11 (22:52, run 2): the memory held one bucket (taken
// standing at a blocked lane start), two pulses (14 cm) popped it, the robot believed the right
// side free although that sonar read 16.5..18.2 cm the whole time, and pivoted into the wall.
// The escape budget is the forward distance the robot KNOWS is clear behind it: this lane's
// forward time; after a hand-over the free forward run that ended the reactive mode (>=
// kZzFallbackForwardUs), 0 after a reactive time-out or after a shift (the floor behind is
// unknown there). Same log: the budget was the stale 22 cm of lane 1.
constexpr float kZzEscapeMaxCm = 40.0f;
constexpr float kZzEscapeMarginCm = 5.0f;
constexpr float kZzEscapeMaxDevDeg = 15.0f;
// 2026-12-15 (dead-end log 12/12 16:00, t = 87..140 s): after ONE escape pulse the right
// diagonal read 27 cm (>= 21), the robot pivoted, was cut by TURN_TOO_CLOSE at 12..17 deg and
// handed over; the reactive mode then needed ~50 s. Driven by hand the same pocket took ~22 cm
// of reversing (sides 16.5 / 22.5 -> 38 / 37.6) and one pivot. So while backing out and the
// escape budget still allows another pulse, a side needs this much before the pivot; a pivot
// of the escape still cut by TURN_TOO_CLOSE backs out further instead of handing over.
// When the budget is used up the normal kZzPivotSideCm applies again.
constexpr float kZzEscapePivotSideCm = 30.0f;
// Speeds used to convert motor time to distance: forward measured 34 cm/s (2026-11-06).
// Reverse measured 35 cm/s (2026-11-11 dead-end floor log: 4 escape pulses of 200 ms moved
// the front reading 15.1 -> 43.0 cm, +5.6/+8.1/+7.4/+6.8 cm, ~7 cm per pulse). Was ASSUMED
// 27 cm/s: the code then believed 21.6 cm while the robot had backed ~28 cm, using up almost
// all of the kZzEscapeMarginCm before the lane start.
// 2026-12-20: reverse 35 -> 30 cm/s (user approved). New motors: one 300 ms pulse moves 9 cm
// (user, by ruler); floor log 20/12 22:33: front reading +7..14 cm per pulse, median ~10. The
// 40 cm escape budget now allows 4 pulses (~36 cm) instead of 3. Forward stays 34 although the
// new motors drive 40..55 cm/s: underrating the forward run keeps the backing-out limit
// ("never further than this lane drove") on the safe side.
constexpr float kZzForwardCmPerS = 34.0f;
constexpr float kZzReverseCmPerS = 30.0f;
constexpr float kZzTurnAbortCm = 3.0f;      // any echo this close during a pivot: hand over
// The chassis is a 40 x 30 cm rectangle that pivots about the wheel axle 26 cm behind the
// front: the front corners sweep a ~28 cm circle, i.e. they need ~13 cm free beside the body
// on the side the robot turns to. No sonar looks straight sideways, so the planner remembers
// what the diagonal side sonars saw ahead while driving the lane (front still > 40 cm, so the
// end wall does not count): that strip is beside the robot when the lane ends.
// Diagonal reading for a 13 cm side gap: (13 + 1.5) / sin 45 = 20.5 cm.
constexpr float kZzPivotSideCm = 21.0f;
constexpr float kZzSideMemoryFrontCm = 40.0f;
// v5.2 (2026-11-11): standing at the lane start with the front at C <= 40 cm, a diagonal
// reading below this x C is still a SIDE object: the end wall straight ahead reads ~1.41 x C
// (45 deg) square on, ~1.04 x C with the robot 20 deg off it, ~0.9 x C at 30 deg. Floor log
// (dead end, run 1): lane started with C = 30 cm and L/R = 17.2 / 18.3 cm (0.58..0.61 x C),
// nothing was remembered, so both pivots were tried and only stopped at 6.9 / 4.9 cm.
// Only at the lane start: applied while driving (ratio 0.75..1.2) a corner seen at an angle
// was taken for a side wall and the 2D simulation started 20 deg off the walls fell to 13 %.
constexpr float kZzSideNotEndWallRatio = 0.8f;
// v1.1 (2026-11-16): WHILE DRIVING with the front at C <= 40 cm, a diagonal reading below this
// x C is a side object too. The end wall can never read that short: square on ~1.41 x C, the
// robot 30 deg off it ~0.9 x C, even 45 deg off ~0.71 x C (cos t / cos(45 - t)). Floor log 16/11
// (test 1, lane 1): the lane ran only ~24 cm, the side readings L = 9.8 cm (C = 38.3, 0.26 x C)
// and R = 16.9 cm (C = 37.3, 0.45 x C) were dropped, the memory was empty and both pivots at
// the lane end were only stopped at 6.8 / 5.6 cm. (0.75..1.2 while driving cost the 20 deg
// simulation a lot in v5.2; 0.5 keeps every corner seen at an angle out.)
constexpr float kZzSideNotEndWallDrivingRatio = 0.5f;
// v1.1: a diagonal reading that falls fast ends the lane before the next sample is too late.
// Each side sonar is sampled every ~195 ms (6.6 cm of travel at 34 cm/s); an object coming in
// at an angle (a corner, a chair leg, the robot drifting toward a wall) can fall far more than
// the 13 cm side stop allows between two samples. Floor logs 16/11: R 36.7 -> 16.6 -> 4.3 cm
// (bai 3, lane 7), L 39 -> 22.9 -> touching (bai 2, lane 3). Rule: reading <= kZzClosingMaxCm,
// fell >= kZzClosingMinDropCm since the previous sample of that sonar in this lane, and two
// more such steps (the next sample + braking) would reach kZzClosingPredictCm -> stop now.
// Why 5 (2D sim 16/11): predicting down to the 13 cm side stop also ended lanes at every face
// ahead of a front corner (a diagonal falls ~9 cm per sample toward any wall ahead): furnished
// room 32.5 -> 26.0 % (below the reactive mode). With 5 the coverage stays (32.4 %) and the
// floor cases still stop: R 16.6 cm falling ~8 per sample -> 0.6; L ~16 falling ~6.5 -> 3.
// The 30 cm cap is not critical (20..30 gave the same simulation).
// Driving parallel to a wall the reading stays within ~1 cm (noise), so it never triggers.
constexpr float kZzClosingMaxCm = 30.0f;
constexpr float kZzClosingMinDropCm = 3.0f;
constexpr float kZzClosingPredictCm = 5.0f;
// 2026-12-17 (floor log 17/12, front stop 10 cm): 25 of 32 lane ends were SIDE_CLOSING, only 5
// reached the front stop (those settled 2..5.5 cm from the wall, as wanted).
// (1) 10 were the END WALL seen by a diagonal sonar while driving straight at it: reading
// 1.07..1.35 x C, stop decided at C 12.5..20.7 cm, settled 8.4..18.6 cm. With the old 18 cm front
// stop the front always fired first. A diagonal reading >= this x C fits the wall ahead (square
// on ~1.41 x C, 30 deg off ~0.9 x C): no closing stop, the front stop ends the lane.
constexpr float kZzClosingEndWallRatio = 0.9f;
// (2) 4 were one bad sample: 73.9 -> 16.3 -> 69.7, 73.5 -> 19.8 -> 72.4, 54.2 -> 19.8 -> 48.6,
// 51.4 -> 17.9 -> 48.1 cm (C 41..64 cm, lanes cut in mid-room; suspects: suction motor noise, a
// cable/hose in front of a sonar). A fall larger than this in one sample must be confirmed by the
// next sample of that sonar (still <= kZzClosingMaxCm) before it stops the lane: one more sample
// (~0.2 s, ~4 cm at 17..21 cm/s). Real fast approaches on 16/11 fell 16..20 cm per sample
// (36.7 -> 16.6, 39 -> 22.9) and still stop at once; the side stop applies to every sample.
constexpr float kZzClosingJumpCm = 30.0f;
// Side memory = the smallest diagonal reading of each side over the last ~60 cm of the lane,
// counted in time the motors actually drive FORWARD (standing / pivoting does not age it):
// 60 cm / 34 cm/s (measured 2026-11-06) = 1.8 s, kept in 6 buckets of 0.3 s (~10 cm).
// It is NOT cleared by a realign stop or a sensor recovery inside the lane (log 2026-11-07: a
// realign at front ~33 cm wiped it, the right wall at 16 cm was forgotten and the robot pivoted
// right into it, down to 2..7 cm); only a new lane (after the shift / a hand-over / boot) clears it.
constexpr float kZzSideMemoryCm = 60.0f;
constexpr uint32_t kZzSideMemoryUs = 1800000UL;
constexpr uint8_t kZzSideBuckets = 6;
constexpr uint32_t kZzSideBucketUs = kZzSideMemoryUs / kZzSideBuckets;
constexpr uint32_t kZzMaxForwardStepUs = 50000UL;  // one loop gap counted at most this much
// Before any pivot: the diagonal sonar on the turning side must read at least this now.
// v1.2 (2026-11-17): 15 -> 21 = kZzPivotSideCm. The pivot needs a 13 cm gap beside the body
// (diagonal reading 20.5 cm); 15 cm is a 9 cm gap, a certain hit. Floor log 16/11 (22:52, run
// 2, 29.3 s): the side memory had just been emptied by the escape, the right sonar read 18.2 cm
// (gap ~11 cm), the pivot was allowed and stopped at 9.8 cm after 7 deg - the front corner hit
// the wall. During the pivot that sonar reading kZzPivotAbortCm stops the turn.
constexpr float kZzPivotNowCm = 21.0f;
// v1.4 (2026-11-23): a SMALL turn needs less room. kZzPivotNowCm (v1.2) was applied to every
// turn, also to an 8..9 deg realign: driving beside a wall with a 8..13 cm gap (diagonal
// ~17 cm) the realign toward the wall was refused and the zigzag handed over (reproduced in the
// scenario test; the 20 deg simulation stays at 60.3 %: that v1.2 drop comes from looking while
// backing out, not from this rule).
// Turning by t the front corner (26 cm ahead of the axle, 15 cm beside the centre line) moves
// sideways by 26 sin t - 15 (1 - cos t): 3.9 cm at 9 deg, 8.4 cm at 20 deg, 15 cm at 60 deg.
// Needed diagonal = (that + kZzPivotMarginCm + 1.5 cm sonar offset) / sin 45, at least
// kZzPivotMinCm, at most kZzPivotNowCm (reached at ~23 deg). Also used for correction / retry
// pulses that turn the other way (they were never checked before starting).
constexpr float kZzPivotMarginCm = 3.0f;
// 2026-12-12: the lower bound was kZzSideStopCm (13); that dropped to 11, the pivot room keeps 13.
constexpr float kZzPivotMinCm = 13.0f;
float pivotRoomCm(float turnDeg);  // diagonal reading needed on the turning side
constexpr float kZzPivotAbortCm = 10.0f;
// Sideways shift between lanes. Assumes ~30 cm/s forward -> ~21 cm (MUST be calibrated:
// lane spacing should be a bit less than the cleaning width).
// 2026-12-17: 700 -> 800 ms (user request: wider lanes). Log 15/12 (suction motor fitted):
// forward ~20.5 cm/s, so 700 ms moved only ~14 cm (+ ~3 cm coast); 800 ms ~16 cm (+ coast).
// Lane spacing vs. cleaning width still not measured.
// 2026-12-17: 800 -> 1200 ms (user choice). Floor log 17/12: 800 ms moved only ~10 cm (forward
// ~17 cm/s) to ~13 cm (~20.5 cm/s), coast included: moved ~ speed x (time - 0.2 s). 1200 ms
// should give ~17..20 cm.
// 2026-12-20: 1200 -> 600 ms (user approved). New motors (floor log 20/12): ~10..17 cm in the
// first ~0.5 s from standstill, then 40..55 cm/s, plus ~5 cm after the stop: 1200 ms would shift
// ~40 cm (lanes far wider than the robot, stripes left unswept). 600 ms -> ~15..22 cm, the
// ~17..20 cm chosen on 17/12. Not measured on the floor yet.
constexpr uint32_t kZzShiftUs = 600000UL;
constexpr uint32_t kZzSettleUs = 200000UL;
// 2026-12-15: 200 -> 300 ms. With the suction motor fitted (heavier robot) one 200 ms pulse
// moved only ~3.6 cm (median of 214 pulses, log 15/12; 12/12 it was ~5.6 cm). 300 ms should give
// back ~5.5..6 cm. kZzReverseCmPerS stays 35 on purpose: it over-estimates the distance, so the
// escape budget (lane distance, also over-estimated at 34 cm/s) still stops early, never late.
constexpr uint32_t kZzReverseUs = 300000UL;
constexpr uint8_t kZzMaxReverses = 2;       // per lane end
constexpr uint8_t kZzMaxBlockedStarts = 3;  // consecutive lane starts blocked at once
// Heading hold while driving a lane: stop and re-aim exactly at the lane heading when yaw is
// this far off. Was 4 deg with an aim 3 deg past the lane: logs (2026-11-07) show one short
// pivot pulse turns the robot 7..8 deg, so 4 deg (and the overshoot) made it correct back and
// forth. 8 deg, no overshoot.
constexpr float kZzRealignDeg = 8.0f;
// Before a lane / shift starts the robot must already face its heading within this (+ the turn
// tolerance), otherwise it turns first (unchanged from v3).
constexpr float kZzAimDeg = 4.0f;
// Hand-over to reactive mode: at least this long, then until it drove forward this long.
constexpr uint32_t kZzFallbackMinUs = 3000000UL;
constexpr uint32_t kZzFallbackForwardUs = 1500000UL;
// ...or at the latest after this long (the reactive mode can shuffle in a narrow passage).
// 2026-12-21: never while the reactive mode is backing out of a dead end (BootDrive::backingOut).
constexpr uint32_t kZzFallbackMaxUs = 20000000UL;
// 2026-12-21: after a NO_PIVOT_ROOM hand-over, the lanes do not restart toward the dead end:
// a grid heading closer than this to the heading at the hand-over is turned round (180 deg).
constexpr float kZzDeadEndAvoidDeg = 45.0f;
// 2026-12-21 (A, user approved): three-point U-turn in a dead end (ZigStep::UTurn).
// Floor log + video 21/12 (corridor ~60 cm wide, cabinet / wall / bag at the end): driven by
// hand the robot turned 180 deg twice (74.5..76.2 s, 418.2..420.9 s; lowest readings L 7.4,
// C 6.8, R 7.3 cm), but every automatic pivot was cut by TURN_TOO_CLOSE at 12..46 deg (10 times,
// diagonal 2.0..9.8 cm): one sonar sample (~0.2 s) is 25..30 deg of rotation at 110..150 deg/s,
// so a continuous pivot cannot be stopped in time. Here the robot turns in steps of
// kZzUTurnStepDeg toward ABSOLUTE targets (lane heading +-15, 30, ... 180), stops, settles and
// takes a fresh sweep before each step. A step needs the turning-side diagonal >=
// kZzUTurnSideCm and the front and the other diagonal >= kZzUTurnFrontCm (past ~70 deg the
// front and the other diagonal look at the wall the turn approaches). Not enough: one short
// BLIND reverse pulse (kZzUTurnReverseUs) at the reached angle, which moves the axle away from
// the turning-side wall, then the same direction again (never a flip: the 4 flips in that log
// were cut at 12..26 deg, diagonal 2.0..4.6 cm). Done once turned >= kZzUTurnDoneDeg with the
// front >= kZzFrontStartCm: a new lane out of the dead end.
// Started when: (1) at a lane end no side has the pivot room; (2) a sweep pivot at a lane end
// with the front blocked got TURN_TOO_CLOSE (it continues the same way); (3) the shift is
// blocked after a 90 deg turn and the other sweep side is blocked too (or already flipped).
// All values come from a 2D MODEL (geometry script, not in the repo: chamfered 40 x 30 cm body,
// diagonal sonars on the bumper chamfers, +-15 deg beams, +-5 deg overshoot, +-1 cm noise,
// 3.5 cm per pulse; offsets +-6 cm, front gap 10..20 cm): corridor 60 cm 101/120 turned round,
// 62 cm 116/120, 64+ cm all; 54 cm and less refused / gave up; no contact at any width (closest
// 3.4 cm). NOT measured on the floor.
constexpr float kZzUTurnStepDeg = 15.0f;
// Step from >= 15 deg: the corner's sideways travel over 15 deg + 5 deg overshoot is <= ~4.4 cm
// (model), the diagonal reads ~ the body gap from ~30 deg on: 8 cm leaves >= ~3 cm.
constexpr float kZzUTurnSideCm = 8.0f;
constexpr float kZzUTurnFrontCm = 5.0f;
// The FIRST step (from the lane heading) needs the side memory >= pivotRoomCm(this) (15 deg
// step + 5 deg overshoot = 17.7 cm) and the current diagonal >= kZzPivotMinCm.
constexpr float kZzUTurnFirstDeg = 20.0f;
constexpr float kZzUTurnDoneDeg = 160.0f;
// One U-turn reverse pulse. 2026-12-21 evening (A, user approved): 150 -> 300 ms, the same as one
// manual reverse press. Floor log 22:24:21 58.5 s: after the 150 ms pulse the right diagonal
// only went 2.3 -> 3.9 cm (too little to tell whether it moved); the user got out by hand with
// "turn until blocked, ONE 300 ms reverse, turn on the same way" (133..139 s, 162..169 s, at
// most 2 pulses). 300 ms = ~6 cm by the sonars (median 6.1 cm, log 21/12; ruler 9 cm).
constexpr uint32_t kZzUTurnReverseUs = 300000UL;
constexpr float kZzUTurnReverseCm = 6.0f;
// 2026-12-22 (A, user approved): 2 -> 4 pulses. Floor log 22/12 00:44 (log 2, 317.8..333 s,
// with video): the user got out of the ~63 cm passage by hand from the same spot as the
// automatic run 00:37:16 (L 18, C 13, R 33) with 4 reverse pulses at 0, 20, 33, 51 deg, always
// turning right (turning-side diagonal down to 6.4 cm), U-turn done in 15 s; no wall contact
// seen in the video.
constexpr uint8_t kZzUTurnMaxReverses = 4;
// Rear corners (no sensor) swing up to ~3.6 cm beyond the body side opposite the turn (model:
// chamfered rear corner at 18.6 cm from the axle, half width 15). Only checked when the U-turn
// starts: side gap estimate (0.7071 x diagonal - 1.5, as pivotRoomCm) - this -
// kZzUTurnRearMarginCm must be >= 0.
// 2026-12-22 (A, user approved): the sideways budget for the reverse pulses (sin(angle) x
// kZzUTurnReverseCm per pulse, summed with this swing) is gone. Run 00:37:16: estimate
// 18.2 x 0.7071 - 1.5 - 3.6 - 2 = 5.8 cm, the pulses at 26 and 43 deg counted 6.7 cm -> the
// U-turn gave up at 43 deg; by hand the same count reached ~10 cm without touching the wall.
// A rear that does not move is still caught by the rear check (kZzRearStuckPulses).
constexpr float kZzUTurnRearCm = 3.6f;
constexpr float kZzUTurnRearMarginCm = 2.0f;
// Past this the rear faces the dead end: no blind reverse any more.
constexpr float kZzUTurnMaxReverseDeg = 90.0f;
constexpr uint8_t kZzUTurnMaxSteps = 24;
// At most this many U-turns in a row without a shift (a closed narrow box: hand over instead).
constexpr uint8_t kZzUTurnMaxRepeat = 2;
// 2026-12-21 (C, user approved): a reverse pulse that did not move the robot (rear against
// something). Floor log 21/12: 21:24 41.8..48.8 s the front read 14.2 -> 17.2 -> 17.6 -> 17.7 ->
// 17.6 over 4 pulses; 21:25 48.9..51.1 s 18.9 cm for 3 pulses (video: body stuck diagonally).
// A pulse moves the front reading by ~its length and each diagonal by ~0.7 x that (6..9 cm for
// 300 ms, ~3.5 cm for the U-turn pulse). Front up by less than this and both diagonals changed
// by less than this: rear blocked, no more blind reverse until a lane / shift starts or
// kZzRearRetryUs passed.
constexpr float kZzRearStuckCm = 2.0f;
constexpr uint32_t kZzRearRetryUs = 10000000UL;
// 2026-12-21 evening (B, user approved): stricter "rear blocked". Floor log 22:24:21 58.5..70 s:
// one 150 ms pulse, the right diagonal 2.3 -> 3.9 cm, declared blocked, the robot then stood
// 10 s; at 70 s a 300 ms pulse moved it fine (R 4.3 -> 8.1). Now only pulses of at least
// kZzRearMinPulseUs are judged, a sonar reading under kZzRearMinCm (at the start or the end of
// the pulse: a few cm off a surface, the reading jumps) is not used, and the rear counts as
// blocked only after kZzRearStuckPulses judged pulses in a row did not move.
constexpr uint32_t kZzRearMinPulseUs = 250000UL;
constexpr float kZzRearMinCm = 5.0f;
constexpr uint8_t kZzRearStuckPulses = 2;
// 2026-12-21 evening (D, user approved): in a tight spot the sweep pivot at a lane end turns in
// kZzUTurnStepDeg steps (stop + settle + fresh sweep each), like the U-turn. Floor log 22:24:21
// 58.46 s: one continuous right pivot (R 55 cm at the start) was stopped at -35 deg with the
// diagonal at 6.7 cm and coasted to -49 deg, 2.3 cm from the cabinet. Tight = front under
// kZzFrontStartCm or the turning-side diagonal under kZzEscapePivotSideCm. A step that has no
// room (kZzUTurnSideCm etc.) = TURN_TOO_CLOSE -> the U-turn the same way (reverse 300 ms, go on
// turning), as before.
constexpr uint8_t kZzSweepMaxSteps = 12;
// 2026-12-22 (user approved): the sweep pivot is ONE continuous turn again. "Tight" above was true
// at almost every lane end (the front stops at ~10..20 cm): floor logs 22/12 16:36 and 17:29, 12
// stepped pivots, the finished ones 6.6..12.2 s against 1.5..2.3 s in one go - also with 61 cm
// free on the turning side. Steps stay only where the sides are still unknown: the robot drove
// less than this in the lane (side memory still empty) and the front is already under
// kZzFrontStartCm = set down in a dead end. Replayed on the logs 20/12..22/12: 7 one-go pivots
// started like that, 6 ended <= 10 cm from the turning side; in the ~60 cm passage (22/12 00h)
// 10 of 13 pivots stay stepped, all 10 that came to 2.6..7.8 cm. The other 98 one-go pivots:
// 16 ended <= 10 cm (lowest 4.2) - those stop at kZzPivotAbortCm and go on as a U-turn.
constexpr uint32_t kZzSidesUnknownUs = 300000UL;
// v1.3 (2026-11-19): only a hand-over made to REACH ANOTHER REGION (REGION_DONE) counts as a
// new region when the lanes restart. Before, every hand-over did (NO_PIVOT_ROOM, TURN_FAILED,
// ...): floor log 19/11 21:03 (run 4) reached DONE after 64 s and 4 lanes, the region count
// was 3 after two "stuck" hand-overs, the robot then stood still 74 s in a free room.
// Second flip of the sweep direction in one region = the region between two obstacles/walls
// is done (sweeping back would only re-clean it). In the first regions: wander reactively at
// least kZzExploreUs to reach another region, then start new lanes there. From region
// kZzDoneRegions on (or when lane 1 started at the edge): phase DONE, stopped until reset.
// Why 3 (2026-11-10, 2D sim, 10 min): DONE already in region 1 stopped the furnished room after
// 58 s at 16.8 % (v3 explored on: 47.5 %; reactive only: 29.3 %) - a sofa corner made the first
// region tiny; the empty rooms are hardly affected.
constexpr uint8_t kZzFlipsPerRegion = 2;
constexpr uint16_t kZzDoneRegions = 3;
constexpr uint32_t kZzExploreUs = 12000000UL;
// v1.4 (2026-11-23): "lane 1 started at the edge" (EDGE_DONE) needs the far side blocked over
// at least this many of the kZzSideBuckets memory buckets (~40 of the last 60 cm: a long wall).
// Before, one short object beside the end of lane 1 (a box, a chair leg) was enough and the
// first blocked sweep then ended the whole run.
constexpr uint8_t kZzEdgeWallBuckets = 4;
constexpr uint32_t kZzBootHoldUs = 5000000UL;
constexpr uint32_t kZzSensorRetryUs = 1000000UL;
// v1.3 NUDGE: one sonar silent (NO_FALL) during sensor recovery -> short bounded pivots.
// v1.4: the logic lives in sonar_nudge.hpp and is shared with the reactive mode (BootDrive).
constexpr uint32_t kZzNudgeAfterUs = kNudgeAfterUs;
constexpr uint32_t kZzNudgeUs = kNudgeUs;
constexpr uint8_t kZzNudgeMax = kNudgeMax;
// v1.0 (2026-11-14): NO_MOTION. The motors are told to drive FORWARD but the front sonar does
// not change: the robot is stuck (wheel on a cable / carpet edge, low object under the sonar
// beam, weak battery or a loose motor wire - all seen or suspected on the floor).
// Judged only while the front reads <= kZzStallMaxFrontCm: at 34 cm/s (measured 2026-11-06) the
// robot crosses the band 60 -> 22 cm in ~1.1 s and the reading must fall ~6.6 cm per sample, so
// kZzStallUs of forward motor time without a change of kZzStallProgressCm cannot happen while
// it really moves. Why not farther: driving beside a wall the front cone (+-15 deg) can keep
// seeing that wall at a constant ~89 cm or more (23 cm beside the sonar / sin 15), which would
// look like a stall. So a stall with nothing within 60 cm ahead is NOT detected (no wheel
// encoders). Pivots are already covered by the TurnController (TURN_FAILED).
// Reaction: stop, one 200 ms reverse pulse, try the lane again (in a shift: start the next
// lane; in reactive mode: only counted). The kZzMaxStalls-th stall without a normally finished
// lane in between: phase DONE (why=NO_MOTION), stopped until reset.
// NOT yet measured on the floor: these values are computed, not tuned.
// v1.4 (2026-11-23): the stall count also restarts after kZzStallResetCm of front-sonar
// progress (anywhere, reactive mode included). Before only a lane that reached the wall ahead
// reset it, so three stalls spread over 15 min (each one freed) ended the run.
constexpr float kZzStallResetCm = 50.0f;
constexpr float kZzStallMaxFrontCm = 60.0f;
constexpr float kZzStallProgressCm = 8.0f;
constexpr uint32_t kZzStallUs = 2000000UL;
constexpr uint8_t kZzMaxStalls = 3;
// 2026-11-29 (phone control): the clock counts only while the planner is ticked, so time
// spent paused / driven by hand does not count; a Run from the phone restarts it.
// v1.0: run time limit, counted from power-on: phase DONE (why=TIME_LIMIT), stopped until
// reset. The robot cannot measure its battery (no divider on an ADC pin) and a sagging 3S pack
// already reset the ESP32 at every motor start (2026-11-12, cells 3.88/3.78/3.96 V).
// (2026-12-22: ROBOT_MAX_RUN_MIN is 10, the phone offers 3 / 5 / 10 - user choice.)
// 15 min is an ASSUMED safe value (motor current not measured); set with setMaxRunUs
// (ROBOT_MAX_RUN_MIN in robot_mode.hpp), 0 = no limit. Must stay below 71 min (micros wraps).
constexpr uint32_t kZzMaxRunUs = 900000000UL;

enum class ZigPhase { Boot, Settle, Lane, Reverse, Turn, Shift, Recover, Fallback,
                      ReactiveOnly, FaultHeld, Done };
// What the robot decides after the next settle / turn.
enum class ZigStep { LaneStart, EndAssess, ShiftAssess, AfterShift, UTurn };
const char* zigPhaseName(ZigPhase phase);
const char* zigStepName(ZigStep step);

class ZigzagDrive {
 public:
  ZigzagDrive(RangeBank& ranges, BootDrive& fallback) : ranges_(ranges), fallback_(fallback) {}
  void begin(uint32_t nowUs);
  // imu: ImuStatus::Ready = yaw usable; Calibrating = wait in BOOT (standing still);
  // anything else = no MPU (reactive mode).
  Decision tick(bool irFault, uint32_t nowUs, ImuStatus imu, float yawDeg, float rateDps);
  void setMaxRunUs(uint32_t us) { maxRunUs_ = us; }  // 0 = no run time limit
  uint32_t maxRunUs() const { return maxRunUs_; }
  uint32_t runUs() const { return runUs_; }  // planner time since boot / the last restart
  // Phone control (2026-11-29, remote_control.hpp). While paused main.cpp does not tick the
  // planner. pause(): stop what runs (a turn is aborted). resume(): continue - the interrupted
  // motion is re-decided after a settle (lane -> LaneStart re-aims and goes on, shift ->
  // AfterShift, reverse -> EndAssess), the reactive mode starts with a fresh sweep.
  // restart(): a new zigzag from where the robot stands (also from DONE); refused (false)
  // while FAULT_HELD or after a BROWNOUT hold. Restarts the run clock. 2026-12-22 (C): with the
  // MPU calibrating (again) it waits in BOOT, standing still, like after power-on.
  void pause(uint32_t nowUs);
  void resume(uint32_t nowUs);
  bool restart(uint32_t nowUs, float yawDeg, ImuStatus imu);
  // 2026-12-22 (user request): "Né vật cản" chosen on the phone = obstacle avoidance only
  // (ReactiveOnly, why=AVOID_MODE), to film / compare with the zigzag. Used by the next
  // restart() or at the end of BOOT. Power-on is always zigzag.
  void setReactiveOnly(bool on) { reactiveChosen_ = on; }
  // 2026-12-22 (B): the held IR stop was released from the phone. Stands (DONE, why=UNLOCKED)
  // until restart().
  void clearFault(uint32_t nowUs);
  // v1.4: stop for good before driving (phase DONE, why = `why`); the IR check still latches.
  // main.cpp calls it after a BROWNOUT reset (see ROBOT_BROWNOUT_HOLD).
  void hold(const char* why);
  // 2026-11-29: the safety layer just backed off a floor edge (IR, safety_interlock.hpp) by
  // backedUs of reverse motor time. The edge counts as a wall ahead: a lane ends there
  // (EndAssess), a shift ends at the far wall; the reactive mode pivots away.
  // main.cpp does not tick the planner while the safety layer backs off.
  void onCliff(uint32_t nowUs, uint32_t backedUs);
  uint16_t cliffs() const { return cliffs_; }

  ZigPhase phase() const { return phase_; }
  ZigStep step() const { return step_; }
  bool motionBounded() const;
  uint32_t motionDeadlineUs() const;
  // For the status logger (NAV=, DIR=, TURNS=).
  DrivePhase drivePhase() const;
  Motion turnDirection() const;
  uint8_t turnSegments() const;
  // 2026-12-22 straight driving (straight_hold.hpp): the heading to keep while driving forward
  // now (lane or shift). False = no own heading (reactive mode): keep the one it has.
  bool holdHeading(float& deg) const {
    if (phase_ != ZigPhase::Lane && phase_ != ZigPhase::Shift) return false;
    deg = phase_ == ZigPhase::Lane ? laneHeading_ : sweepHeading_;
    return true;
  }
  // Diagnostics
  float laneHeadingDeg() const { return laneHeading_; }
  float sweepHeadingDeg() const { return sweepHeading_; }
  uint16_t lanes() const { return lanes_; }
  uint16_t fallbacks() const { return fallbacks_; }
  uint16_t realigns() const { return realigns_; }
  uint16_t flips() const { return flips_; }
  uint16_t pivotBlocked() const { return pivotBlocked_; }
  uint16_t regions() const { return regions_; }
  uint16_t turnTroubles() const { return turnTroubles_; }
  uint16_t escapes() const { return escapes_; }      // dead-end escapes started
  uint16_t stalls() const { return stallsTotal_; }   // NO_MOTION events since boot
  uint16_t closingStops() const { return closingStops_; }  // lanes ended by SIDE_CLOSING
  uint16_t nudges() const { return nudge_.total(); }  // NUDGE pulses since boot (zigzag)
  uint16_t uturns() const { return uturns_; }        // 2026-12-21: U-turns started (A)
  uint16_t uturnsDone() const { return uturnsDone_; }  // ...and completed
  uint16_t rearStuck() const { return rearStuck_; }  // reverse pulses that did not move (C)
  uint8_t sideBlockedBuckets(bool left) const;  // memory buckets below kZzPivotSideCm
  float escapedCm() const { return escapedCm_; }     // backed out at the current lane end
  const char* lastHandOver() const { return handOverWhy_; }
  bool startedAtEdge() const { return startedAtEdge_; }
  bool farWall() const { return farWall_; }
  int8_t avoidTurnDir() const { return avoidTurnDir_; }
  float sideMemory(bool left) const;
  const TurnController& turn() const { return turn_; }

 private:
  Decision plan(bool irFault, uint32_t nowUs, ImuStatus imu, float yawDeg, float rateDps);
  Decision watchStall(Decision d, uint32_t nowUs);  // NO_MOTION, see kZzStallUs
  Decision settle(ZigStep next, uint32_t nowUs);
  Decision decideStep(float l, float c, float r, float yaw, uint32_t nowUs);
  Decision startTurn(float target, ZigStep next, float yaw, float rate, uint32_t nowUs);
  // Start the TurnController toward target (no room checks: the caller made them).
  Decision beginTurn(float target, ZigStep next, float yaw, float rate, uint32_t nowUs);
  Decision startMotion(Motion m, uint32_t nowUs);
  // One bounded blind reverse pulse of `us`, then settle(next). Remembers the readings at its
  // start for the "did it move" check (kZzRearStuckCm).
  Decision startReverse(uint32_t us, ZigStep next, uint32_t nowUs);
  // 2026-12-21 (A) three-point U-turn, see kZzUTurnStepDeg. tryUTurn: start one if possible
  // (dir 0 = toward the side with more room; +1 left, -1 right), false = not possible here.
  bool tryUTurn(int8_t dir, bool settleFirst, float l, float c, float r, float yaw,
                uint32_t nowUs, Decision& out);
  Decision decideUTurn(float l, float c, float r, float yaw, uint32_t nowUs);
  Decision uturnGiveUp(const char* why, float yaw, uint32_t nowUs);
  Decision uturnHandOver(const char* why, uint32_t nowUs);  // hand-over + turn lock (22/12 B)
  Decision uturnDone(float yaw, uint32_t nowUs);
  // 2026-12-21 evening (D): one kZzUTurnStepDeg step of the sweep pivot. Since 2026-12-22 only
  // when set down in a dead end (kZzSidesUnknownUs).
  Decision sweepStep(float l, float c, float r, float yaw, uint32_t nowUs);
  float uturnProgress(float yaw) const;  // degrees turned from the lane heading, turn direction
  float sideEstimateCm(bool left) const;  // side memory, or the lane-end reading if shorter
  Decision handOver(const char* why, uint32_t nowUs, uint32_t minUs = kZzFallbackMinUs);
  Decision finish(const char* why);  // swept: DONE
  Decision regionDone(uint32_t nowUs);  // explore to the next region, or DONE
  // A pivot that stalled or got too close: back off / try the other sweep side before
  // giving up to the reactive mode.
  Decision turnTrouble(const char* why, float yaw, uint32_t nowUs);
  Decision backOff(ZigStep next, uint32_t nowUs);
  // No room to pivot at the lane end: back out along the lane, or hand over (see kZzEscapeMaxCm).
  Decision tryEscape(const char* why, float yaw, uint32_t nowUs);
  bool escapeBudgetLeft(float yaw) const;  // one more escape pulse is allowed (tryEscape rules)
  void popSides(float cm);  // backed out this far: drop the newest side memory
  bool flipSweep();  // false: region done
  bool sweepAfter(uint32_t us) const;
  void rememberSides(float l, float c, float r, bool atLaneStart = false);
  void startClosingWatch();     // new lane: the current side samples are the baseline
  bool sideClosingFast();       // see kZzClosingMaxCm
  void ageSides(bool forward, uint32_t nowUs);  // forward driving time moves the window
  void forgetSides();
  Decision stop(StopReason reason) const { return {Motion::Stop, reason}; }

  RangeBank& ranges_;
  BootDrive& fallback_;
  TurnController turn_;
  ZigPhase phase_ = ZigPhase::Boot;
  ZigStep step_ = ZigStep::LaneStart;
  ZigStep afterRecover_ = ZigStep::LaneStart;
  bool initialized_ = false;
  bool flippedThisEnd_ = false;
  bool realignPending_ = false;
  bool recoverPending_ = false;
  SonarNudge nudge_;          // v1.3/v1.4 NUDGE (sonar_nudge.hpp)
  bool brakeReverse_ = false;  // v1.4: a reverse pulse waits for the settle (see backOff)
  int8_t turnPulseDir_ = 0;    // v1.4: direction of the running turn pulse
  float escapeHeading_ = 0;    // v1.4: heading the escape budget was driven along
  float stallProgressCm_ = 0;  // v1.4: front progress since the last stall
  bool exploring_ = false;  // the running hand-over is a REGION_DONE exploration
  float h0_ = 0, laneHeading_ = 0, sweepHeading_ = -90, turnTarget_ = 0;
  uint8_t reverses_ = 0, blockedStarts_ = 0;
  ZigStep reverseNext_ = ZigStep::EndAssess;
  uint16_t turnTroubles_ = 0;
  uint16_t lanes_ = 0, fallbacks_ = 0, realigns_ = 0, flips_ = 0;
  uint32_t bootUs_ = 0, settleUs_ = 0, motionUs_ = 0, fallbackUs_ = 0, forwardSinceUs_ = 0,
           recoverUs_ = 0;
  bool fallbackForward_ = false;
  // 2026-12-15: the reactive forward run only counts as "freed" if the front sonar showed real
  // motion (see the Fallback phase in plan()).
  bool fallbackMoved_ = false;
  float fallbackBaseCm_ = 0;
  float side_[kZzSideBuckets][2] = {};  // [bucket][0 left, 1 right]; side_[0] = newest
  uint32_t sideForwardUs_ = 0;          // forward time in the newest bucket
  uint32_t sidesSeenUs_ = 0;            // forward time since forgetSides (kZzSidesUnknownUs)
  uint32_t laneTickUs_ = 0;
  bool laneForward_ = false;            // last LANE decision really drove forward
  bool startedAtEdge_ = false;
  bool farWall_ = false;      // last shift ended at the far wall (see kZzFarWallSideCm)
  bool escaping_ = false;     // backing out of a dead end (see kZzEscapeMaxCm)
  float escapedCm_ = 0, popCm_ = 0;
  uint32_t laneForwardUs_ = 0;  // forward motor time in this lane
  uint16_t escapes_ = 0;
  bool halfTurn_ = false;     // the running turn started as a half turn
  int8_t avoidTurnDir_ = 0;   // +1 / -1: turn the other way round (see kZzHalfTurnDeg)
  uint16_t pivotBlocked_ = 0;
  uint8_t flipsInRegion_ = 0;
  uint32_t fallbackMinUs_ = kZzFallbackMinUs;
  uint16_t regions_ = 1;
  const char* handOverWhy_ = "";
  uint32_t maxRunUs_ = kZzMaxRunUs;
  bool reactiveChosen_ = false;  // setReactiveOnly
  float stallBaseCm_ = -1;       // front reading the progress is measured from (-1: none)
  uint32_t stallUs_ = 0, stallTickUs_ = 0;  // forward motor time without progress
  bool stallForward_ = false;    // the previous decision drove forward
  bool stallBackOff_ = false;    // after the settle: one reverse pulse, then the lane again
  uint8_t stalls_ = 0;           // since the last normally finished lane
  uint16_t stallsTotal_ = 0;
  float closePrevCm_[2] = {0, 0};        // last side sample seen in this lane [0 L, 1 R]
  uint32_t closePrevUs_[2] = {0, 0};     // its trigger time
  bool closeSuspect_[2] = {false, false};  // last sample fell > kZzClosingJumpCm: confirm next
  uint16_t closingStops_ = 0;
  bool cliffAhead_ = false;      // the shift ended at a floor edge (far wall, see onCliff)
  bool farCliff_ = false;        // farWall_ comes from a floor edge (no sonar confirmation)
  uint16_t cliffs_ = 0;
  uint32_t runUs_ = 0, runTickUs_ = 0;  // run clock (see setMaxRunUs)
  bool runTicked_ = false;
  // 2026-12-21: heading of the dead end that caused a hand-over (NO_PIVOT_ROOM ...; since the
  // 2026-12-22 review the lane heading there, not the way the robot stood, see handOver).
  // When the reactive mode ends, a lane on the grid heading within kZzDeadEndAvoidDeg of it is
  // turned round (log 21/12 18:19: after each 20 s time-out the next lane drove back into the
  // dead end). Cleared when a lane starts.
  float yaw_ = 0;  // yaw of the latest plan() tick
  bool deadEndKnown_ = false;
  float deadEndHeading_ = 0;
  // 2026-12-21 (A) U-turn state.
  bool uturn_ = false;
  const char* uturnWhy_ = "";
  int8_t uturnDir_ = 0;        // +1 left, -1 right
  float uturnGrid_ = 0;        // heading INTO the dead end (the lane heading)
  uint8_t uturnReverses_ = 0, uturnSteps_ = 0, uturnsSinceShift_ = 0;
  // (D) stepped sweep pivot (set down in a dead end).
  bool sweepStepping_ = false;
  uint8_t sweepSteps_ = 0;
  uint8_t rearNoMove_ = 0;     // (B) judged pulses in a row that did not move
  uint16_t uturns_ = 0, uturnsDone_ = 0;
  float laneEndCm_[3] = {200, 200, 200};  // L, C, R standing at the last lane end (EndAssess)
  // Reverse pulses (C).
  uint32_t reversePulseUs_ = kZzReverseUs;
  float revStartCm_[3] = {0, 0, 0};
  bool rearCheck_ = false;     // a pulse just ended normally: compare at the next decision
  bool rearBlocked_ = false;
  uint32_t rearBlockedUs_ = 0;
  uint16_t rearStuck_ = 0;
};
}  // namespace robot
