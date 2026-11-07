#pragma once
#include <cstdint>
#include "boot_drive.hpp"
#include "range_bank.hpp"
#include "turn_controller.hpp"

namespace robot {
// Zigzag (boustrophedon) coverage with the MPU6050 and the three sonars.
//
//   lane 0: drive along H0 until the front (or a side) is blocked
//   lane end: turn to the sweep heading S (H0-90 at first), drive sideways kZzShiftUs,
//             turn to the next lane heading (H0+180), drive back; then the same with H0 ...
//   All turns aim at ABSOLUTE headings (H0, H0+180, S), so turn errors do not add up.
//   If S is blocked (far wall reached) the sweep direction flips once (S += 180).
//   If both sweep directions are blocked, a turn fails, a lane start keeps being blocked or
//   the robot is boxed in, it hands over to the reactive BootDrive (autonomy-v4) until it has
//   driven forward freely again, then restarts the lanes on the nearest grid heading.
//   Without a working MPU6050 it stays in reactive mode.
// Safety is unchanged: every motion goes through RangeBank::decide and the SafetyRuntime;
// IR fault holds until reset.

// Lanes run close to walls (a pivot in place needs no extra room for a round robot), so the
// lane ends nearer than the 30 cm of the reactive mode. Front is sampled every ~195 ms, the
// robot moves <= 6 cm between samples: it stops 9..15 cm from the obstacle.
constexpr float kZzFrontStopCm = 18.0f;     // lane / shift: stop at this front distance
constexpr float kZzFrontStartCm = 25.0f;    // a lane only starts with this much room ahead
// Side sonars look forward-diagonally: driving parallel to a wall (lanes along it, the shift
// along the end wall) they read ~1.4 x the gap + offset. Lower limits than the reactive 15 cm
// let lanes and shifts run close to walls; front limits still stop any head-on approach.
constexpr float kZzSideStopCm = 13.0f;      // lane: stop at this side distance (~8 cm gap)
constexpr float kZzShiftSideStopCm = 13.0f; // shift (end wall is ~25 cm beside the body)
// Lane end closer than this: one short backup (200 ms, ~5 cm) before pivoting. Measured
// 2026-11-07: lanes often end 9..10 cm from the wall and a pivot that close stalled once.
constexpr float kZzReverseTriggerCm = 11.0f;
constexpr float kZzShiftMinFrontCm = 28.0f; // sideways shift needs this much room ahead
constexpr float kZzTurnAbortCm = 3.0f;      // any echo this close during a pivot: hand over
// The chassis is a 40 x 30 cm rectangle that pivots about the wheel axle 26 cm behind the
// front: the front corners sweep a ~28 cm circle, i.e. they need ~13 cm free beside the body
// on the side the robot turns to. No sonar looks straight sideways, so the planner remembers
// what the diagonal side sonars saw ahead while driving the lane (front still > 40 cm, so the
// end wall does not count): that strip is beside the robot when the lane ends.
// Diagonal reading for a 13 cm side gap: (13 + 1.5) / sin 45 = 20.5 cm.
constexpr float kZzPivotSideCm = 21.0f;
constexpr float kZzSideMemoryFrontCm = 40.0f;
// Before any pivot: the diagonal sonar on the turning side must read at least this now
// (an object right at that front corner would be swept by it). During the pivot that sonar
// reading this little stops the turn.
constexpr float kZzPivotNowCm = 15.0f;
constexpr float kZzPivotAbortCm = 10.0f;
constexpr uint32_t kZzSideMemoryUs = 1000000UL;  // two buckets -> last 1..2 s of the lane
// Sideways shift between lanes. Assumes ~30 cm/s forward -> ~21 cm (MUST be calibrated:
// lane spacing should be a bit less than the cleaning width).
constexpr uint32_t kZzShiftUs = 700000UL;
constexpr uint32_t kZzSettleUs = 200000UL;
constexpr uint32_t kZzReverseUs = 200000UL;
constexpr uint8_t kZzMaxReverses = 2;       // per lane end
constexpr uint8_t kZzMaxBlockedStarts = 3;  // consecutive lane starts blocked at once
// Heading hold while driving a lane: stop and re-aim when yaw is this far off the lane, and
// aim past the lane heading by half the error (the robot veers right ~1 deg/s), max 3 deg.
constexpr float kZzRealignDeg = 4.0f;
constexpr float kZzRealignOverDeg = 3.0f;
// Hand-over to reactive mode: at least this long, then until it drove forward this long.
constexpr uint32_t kZzFallbackMinUs = 3000000UL;
constexpr uint32_t kZzFallbackForwardUs = 1500000UL;
// ...or at the latest after this long (the reactive mode can shuffle in a narrow passage).
constexpr uint32_t kZzFallbackMaxUs = 20000000UL;
// Second flip of the sweep direction in one region = the region between two obstacles/walls
// is done (sweeping back would only re-clean it): wander reactively at least this long to
// reach another region, then start new lanes there.
constexpr uint8_t kZzFlipsPerRegion = 2;
constexpr uint32_t kZzExploreUs = 12000000UL;
constexpr uint32_t kZzBootHoldUs = 5000000UL;
constexpr uint32_t kZzSensorRetryUs = 1000000UL;

enum class ZigPhase { Boot, Settle, Lane, Reverse, Turn, Shift, Recover, Fallback,
                      ReactiveOnly, FaultHeld };
// What the robot decides after the next settle / turn.
enum class ZigStep { LaneStart, EndAssess, ShiftAssess, AfterShift };
const char* zigPhaseName(ZigPhase phase);
const char* zigStepName(ZigStep step);

class ZigzagDrive {
 public:
  ZigzagDrive(RangeBank& ranges, BootDrive& fallback) : ranges_(ranges), fallback_(fallback) {}
  void begin(uint32_t nowUs);
  Decision tick(bool irFault, uint32_t nowUs, bool imuOk, float yawDeg, float rateDps);

  ZigPhase phase() const { return phase_; }
  ZigStep step() const { return step_; }
  bool motionBounded() const;
  uint32_t motionDeadlineUs() const;
  // For the status logger (NAV=, DIR=, TURNS=).
  DrivePhase drivePhase() const;
  Motion turnDirection() const;
  uint8_t turnSegments() const;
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
  const char* lastHandOver() const { return handOverWhy_; }
  const TurnController& turn() const { return turn_; }

 private:
  Decision settle(ZigStep next, uint32_t nowUs);
  Decision decideStep(float l, float c, float r, float yaw, uint32_t nowUs);
  Decision startTurn(float target, ZigStep next, float yaw, float rate, uint32_t nowUs);
  Decision startMotion(Motion m, uint32_t nowUs);
  Decision handOver(const char* why, uint32_t nowUs, uint32_t minUs = kZzFallbackMinUs);
  // A pivot that stalled or got too close: back off / try the other sweep side before
  // giving up to the reactive mode.
  Decision turnTrouble(const char* why, uint32_t nowUs);
  Decision backOff(ZigStep next, uint32_t nowUs);
  bool flipSweep();  // false: region done
  bool sweepAfter(uint32_t us) const;
  void rememberSides(float l, float c, float r, uint32_t nowUs);
  void forgetSides(uint32_t nowUs);
  float sideMemory(bool left) const;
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
  float h0_ = 0, laneHeading_ = 0, sweepHeading_ = -90, turnTarget_ = 0;
  uint8_t reverses_ = 0, blockedStarts_ = 0;
  ZigStep reverseNext_ = ZigStep::EndAssess;
  uint16_t turnTroubles_ = 0;
  uint16_t lanes_ = 0, fallbacks_ = 0, realigns_ = 0, flips_ = 0;
  uint32_t bootUs_ = 0, settleUs_ = 0, motionUs_ = 0, fallbackUs_ = 0, forwardSinceUs_ = 0,
           recoverUs_ = 0;
  bool fallbackForward_ = false;
  float sideCur_[2] = {200, 200}, sidePrev_[2] = {200, 200};  // [0] left, [1] right
  uint32_t sideBucketUs_ = 0;
  uint16_t pivotBlocked_ = 0;
  uint8_t flipsInRegion_ = 0;
  uint32_t fallbackMinUs_ = kZzFallbackMinUs;
  uint16_t regions_ = 1;
  const char* handOverWhy_ = "";
};
}  // namespace robot
