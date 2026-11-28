#pragma once
#include "range_bank.hpp"
#include "sonar_nudge.hpp"

namespace robot {
// Continuous pivot: keep turning until a path is seen, at most this long per segment.
constexpr uint32_t kTurnMaxUs = 1000000UL;
// Minimum normal pivot; all hazard stops bypass this interval.
constexpr uint32_t kTurnMinUs = 800000UL;
// Confirm an opening with distinct front measurements, never repeated loop ticks.
constexpr uint8_t kTurnClearSamples = 2;
// Motors stay stopped at least this long after every pivot before fresh assessment.
constexpr uint32_t kSettleUs = 200000UL;
// Started segments per avoidance; sonar-aborted segments have their own equal cap.
constexpr uint8_t kMaxTurnSegments = 8;
// No rear sensor: bounded escape pulses only, never reverse until an echo clears.
constexpr uint32_t kReverseMaxUs = 200000UL;
// Request STOP early to leave scheduling margin (GPIO tests step at 1 ms).
constexpr uint32_t kReverseStopUs = kReverseMaxUs - 2000UL;
constexpr uint8_t kMaxReverseSegments = 2;
// Short recheck after the pivot budget is used up (the pivot budget is renewed afterwards).
constexpr uint32_t kNavigationRetryUs = 1000000UL;
// Blind reversing is rate limited, never exhausted for good: one unit returns per period.
constexpr uint32_t kReverseRefillUs = 5000000UL;
constexpr uint32_t kSensorRetryUs = 1000000UL;
// Reverse only when the front is this close (otherwise pivot first when a side is open).
constexpr float kReverseTriggerCm = 18.0f;
constexpr float kReverseReleaseCm = 35.0f;
// Once either side reaches 15 cm, require both sides above this before release.
constexpr float kSideReleaseCm = 18.0f;
// Side-lock escape: short bounded segments that move the robot out of a side lock.
// An escape pivot turns AWAY from the blocked side; escape reverse uses the shared reverse budget.
constexpr uint32_t kEscapePivotMaxUs = 500000UL;
// A segment may only end as "successful" after this long (aborts for danger are immediate).
constexpr uint32_t kEscapeMinUs = 150000UL;
// Abort an escape segment when the blocked side reading gets this much worse.
constexpr float kEscapeWorsenCm = 3.0f;
// Reserve one 5 ms watchdog interval before the segment limit.
constexpr uint32_t kMotionDeadlineMarginUs = 5000u;
class BootDrive {
 public:
  explicit BootDrive(RangeBank& ranges, bool enableReverse = true)
      : ranges_(ranges), enableReverse_(enableReverse) {}
  void begin(uint32_t nowUs);
  Decision tick(bool irFault, uint32_t nowUs);
  // Hand-over from another planner (zigzag): stop, settle, take a fresh sweep, then avoid as
  // usual. Budgets start fresh and the first move is a pivot (never straight back into the
  // obstacle that caused the hand-over). Does not clear a held IR fault.
  void resume(uint32_t nowUs);
  // 2026-11-29: the safety layer backed off a floor edge (IR): stop, settle, fresh sweep and
  // pivot first (never straight on toward the edge), like a hand-over.
  void onCliff(uint32_t nowUs) { resume(nowUs); }
  bool motionBounded() const {
    return escaping_ || nudge_.active() || phase_ == DrivePhase::Reversing ||
           phase_ == DrivePhase::TurningLeft || phase_ == DrivePhase::TurningRight;
  }
  uint32_t motionDeadlineUs() const {
    if (nudge_.active()) return nudge_.deadlineUs();
    if (escaping_)
      return escapeUs_ + (escapeReverse_ ? kReverseMaxUs : kEscapePivotMaxUs) -
             kMotionDeadlineMarginUs;
    return phase_ == DrivePhase::Reversing ? reverseUs_ + kReverseMaxUs - kMotionDeadlineMarginUs
                                          : turnUs_ + kTurnMaxUs - kMotionDeadlineMarginUs;
  }
  DrivePhase phase() const { return phase_; }
  Motion turnDirection() const { return turnDirection_; }
  uint8_t turnSegments() const { return turnSegments_; }
  uint8_t sensorAbortedTurns() const { return sensorAbortedTurns_; }
  uint8_t reverseSegments() const { return reverseSegments_; }
  uint16_t nudges() const { return nudge_.total(); }  // v1.4 NUDGE pulses (reactive mode)
 private:
  Decision settle(uint32_t nowUs);
  Decision reverse(uint32_t nowUs);
  Decision waitForPath(uint32_t nowUs);
  Decision startEscape(float left, float front, float right, uint32_t nowUs);
  Decision escapeStep(uint32_t nowUs);
  void refillReverseBudget(uint32_t nowUs);
  RangeBank& ranges_;
  const bool enableReverse_;
  SonarNudge nudge_;  // v1.4: one silent sonar during recovery (sonar_nudge.hpp)
  uint32_t bootUs_ = 0;
  bool initialized_ = false;
  bool bootFinished_ = false;
  bool needPostStopSamples_ = false;
  bool settledForEscape_ = false;
  bool sideBlocked_ = false;
  bool turnRequired_ = false;
  bool sensorRetryPending_ = false;
  bool escaping_ = false;
  bool escapeReverse_ = false;
  uint8_t lastEscape_ = 0;  // 0 none, 1 pivot, 2 reverse
  uint8_t escapeChannel_ = 0;
  float escapeStartCm_ = 0;
  float escapeOtherStartCm_ = 0;
  Motion escapeMotion_ = Motion::Stop;
  uint32_t escapeUs_ = 0;
  uint32_t reverseRefillUs_ = 0;
  uint32_t sensorRetryUs_ = 0;
  uint32_t navigationWaitUs_ = 0;
  uint8_t turnsSinceBackup_ = 0;
  uint32_t stoppedUs_ = 0;
  uint32_t turnUs_ = 0;
  uint32_t turnFrontSampleUs_ = 0;
  uint8_t turnClearSamples_ = 0;
  uint32_t reverseUs_ = 0;
  uint32_t forwardUs_ = 0;
  uint8_t turnSegments_ = 0;
  uint8_t sensorAbortedTurns_ = 0;
  uint8_t reverseSegments_ = 0;
  uint32_t settlingUs_ = 0;
  DrivePhase phase_ = DrivePhase::BootWait;
  Motion turnDirection_ = Motion::Stop;
  StopReason heldReason_ = StopReason::None;
};
}  // namespace robot
