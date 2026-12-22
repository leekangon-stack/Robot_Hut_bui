#pragma once
#include "range_bank.hpp"
#include "sonar_nudge.hpp"

namespace robot {
// Continuous pivot: keep turning until a path is seen, at most this long per segment.
// 2026-12-20: 1.0 -> 0.6 s and min 0.8 -> 0.5 s (user approved). New motors (18/12) pivot
// ~120..150 deg/s; floor log 20/12 22:33 (reactive mode): 0.8 s segments turned 65..77 deg and
// 1.0 s segments 98..108 deg, plus ~15..20 deg coast (old motors: ~50..60 deg per segment).
// Same log: 0.5 s ~36 deg, 0.6 s ~45..48 deg at the cut -> ~55..65 deg with the coast, as before.
constexpr uint32_t kTurnMaxUs = 600000UL;
// Minimum normal pivot; all hazard stops bypass this interval.
constexpr uint32_t kTurnMinUs = 500000UL;
// Confirm an opening with distinct front measurements, never repeated loop ticks.
constexpr uint8_t kTurnClearSamples = 2;
// Motors stay stopped at least this long after every pivot before fresh assessment.
constexpr uint32_t kSettleUs = 200000UL;
// Started segments per avoidance; sonar-aborted segments have their own equal cap.
constexpr uint8_t kMaxTurnSegments = 8;
// No rear sensor: bounded escape pulses only, never reverse until an echo clears.
// 2026-12-15: 200 -> 300 ms, heavier robot (suction motor): 200 ms moved ~3.6 cm (log 15/12),
// was ~5.6 cm on 12/12. Still at most kMaxReverseSegments pulses per kReverseRefillUs.
constexpr uint32_t kReverseMaxUs = 300000UL;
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
// 2026-12-21 dead-end back-out (user approved). Floor log 21/12 18:19: robot set in a narrow
// dead end (front 13 cm, both diagonals ~17 cm = ~10 cm beside the body, the passage ~50 cm
// wide by estimate; the 40 x 30 cm body needs ~56..60 cm to pivot). In 127 s it never got out:
// 2 reverse pulses then 1 per 5 s (mostly standing), 8..15 deg left/right escape pivots that
// brought the front corners to 5..7 cm of the walls (2.6 cm at 18:13), and every time it had
// backed to a front of ~45..50 cm (sides still ~17) it drove FORWARD into the dead end again.
// Now: front < kFrontStartCm and no diagonal reaching the pivot room = back straight out, one
// kReverseMaxUs pulse after another (settle + a fresh sweep between, no 5 s wait, no wiggle),
// until a diagonal reads the pivot room on kDeadEndOpenSamples sweeps in a row (single far
// echoes happen: at 18:13 one 37 cm reading led to a pivot cut at 9.5 cm), then pivot there.
// Until a pivot has been completed the robot never drives forward (see deadEndEpisode_).
// The robot has no rear sensor: these pulses are BLIND. At most kDeadEndMaxPulses (~9 cm each,
// ruler 20/12 -> ~70 cm) back to back; used pulses come back one per kReverseRefillUs, never on
// a hand-over, so blind backing stays bounded: once they are used up the robot stands and gets
// one pulse per 5 s (the old blind-reverse rate), still never driving forward.
constexpr uint8_t kDeadEndMaxPulses = 8;
constexpr uint8_t kDeadEndOpenSamples = 2;
// A back-out pulse stops when a diagonal gets kEscapeWorsenCm worse than at its start, or reads
// this close while getting worse (the body is angled into a wall).
constexpr float kDeadEndSideStopCm = 8.0f;
// 2026-12-21 (B, user approved): with a heading from the MPU (setYaw, zigzag mode) a dead-end
// episode ends only once the robot faces at least this far away from where it entered. Floor
// log 21/12 21:25 (41.3 s, 47.0 s): a ~30 deg reactive pivot ended the episode and the robot
// drove forward into the dead end again. Without a heading (ROBOT_ZIGZAG_MODE 0, no MPU) any
// completed pivot ends it, as before.
constexpr float kDeadEndExitDeg = 90.0f;
// ...and once it has turned more than this from the entry heading, no straight back-out pulse
// (backing at an angle swings the blind rear into a side wall): pivots only.
constexpr float kDeadEndBackOutDevDeg = 15.0f;
// 2026-12-21 (C, user approved): a reverse pulse that did not move the robot (rear against
// something; floor log 21/12 21:24 41.8..48.8 s: front 17.2 -> 17.6 -> 17.7 -> 17.6 cm over
// pulses, 21:25 48.9..51.1 s: 18.9 cm for 3 pulses, video: body stuck diagonally). Front up by
// less than this and both diagonals changed by less than this after a full pulse (one 300 ms
// pulse moves ~6..9 cm): no blind reverse until a pivot is completed, the robot drives forward,
// or kRearRetryUs passed (then one pulse is tried again).
constexpr float kRearStuckCm = 2.0f;
constexpr uint32_t kRearRetryUs = 10000000UL;
// Only a pulse that ran at least this long is judged (a side lock or a worsening diagonal can
// cut a pulse after a few ms; that one says nothing about the rear).
// 2026-12-21 evening (B, user approved): 200 -> 250 ms, readings under kRearMinCm are not used,
// blocked only after kRearStuckPulses judged pulses in a row (log 22:24:21 58.5 s: a false
// "blocked" after one short pulse, then 10 s standing; see kZzRearMinPulseUs).
constexpr uint32_t kRearMinPulseUs = 250000UL;
constexpr float kRearMinCm = 5.0f;
constexpr uint8_t kRearStuckPulses = 2;
// 2026-12-21 evening (C, user approved): where the robot used to stand still (side lock with no
// escape pivot allowed and no reverse left: rear blocked, reverse budget used, or turned away
// from the dead end), it now pivots one short step toward the side it stepped to last (or the
// wider diagonal), if that diagonal reads >= kStepPivotSideCm and the front >= kStepPivotFrontCm.
// Log 22:24:21: stood 59.8..70.0 s (rear "blocked") and 73..79.8 s (L 31, C 17, R 6.1: front
// too close for the escape pivot, reverse budget used). The user's manual way out was short
// turn presses (6..30 deg each). kStepPivotUs is an ESTIMATE (~10..25 deg incl. the coast at
// 110..150 deg/s), not measured.
constexpr uint32_t kStepPivotUs = 120000UL;
constexpr float kStepPivotSideCm = 8.0f;
constexpr float kStepPivotFrontCm = 5.0f;
// 2026-12-22 (C, user approved): turn lock in a dead end. Floor log 22/12 00:31:49 76..97 s:
// in a ~63 cm passage the reactive mode swung between -43 and +40 deg ~10 times in 20 s (side
// lock -> escape pivot toward the open side, then the normal pivot back the other way). The
// user's way out by hand (log 2, 317.8..333 s): always the same way, a 300 ms reverse whenever
// the turning-side diagonal got to ~7..9 cm (4 times), U-turn done in 15 s. In a dead-end
// episode the first pivot's direction (or the zigzag's U-turn direction, setTurnLock) is kept
// for every pivot until the episode ends (kDeadEndExitDeg); no room that way -> one reverse
// pulse (rear check, at most kLockMaxReverses, only while turned <= kDeadEndExitDeg).
// 2026-12-22 review (A, user approved): "never the other way" could stand for good once the
// pulses were used up. Scratch 2D MODEL of a 63 cm dead end (not a floor measurement), 100 runs:
// up to ~21 s standing with the MPU (until the zigzag's 20 s limit), 28 runs standing > 25 s
// without it, up to the 2 min end (MISSING / CAL_FAIL: nothing else ends the lock). Now the lock is given up when the
// locked way is used up and the other way has the step room; a used pulse comes back after
// kReverseRefillUs like every blind reverse, and giving up the lock does not renew them.
constexpr uint8_t kLockMaxReverses = 4;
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
  // 2026-12-22: a run started on the phone ("Né vật cản"): like resume, but as after power-on -
  // straight ahead when the way is clear (resume pivots first, it follows an obstacle).
  void startFresh(uint32_t nowUs) {
    resume(nowUs);
    turnRequired_ = false;
    turnDirection_ = Motion::Stop;
  }
  // 2026-12-22 (B): the held IR stop was released from the phone (SafetyInterlock::release).
  void clearFloorHold(uint32_t nowUs) {
    if (heldReason_ != StopReason::NoFloorOrIrSignalLost) return;
    heldReason_ = StopReason::None;
    phase_ = bootFinished_ ? DrivePhase::Assess : DrivePhase::BootWait;
    resume(nowUs);
  }
  // 2026-11-29: the safety layer backed off a floor edge (IR): stop, settle, fresh sweep and
  // pivot first (never straight on toward the edge), like a hand-over.
  void onCliff(uint32_t nowUs) { resume(nowUs); }
  // 2026-12-15: like resume, but the first move is one bounded reverse pulse (the shared,
  // rate-limited reverse budget): the zigzag saw NO_MOTION while this planner drove forward.
  // A dead-end hand-over (NO_PIVOT_ROOM / TOO_CLOSE) starts the same way.
  void resumeReversing(uint32_t nowUs) {
    resume(nowUs);
    reverseFirst_ = enableReverse_;
  }
  // 2026-12-21: hand-over NO_PIVOT_ROOM (dead end): back straight out first (kDeadEndMaxPulses).
  void resumeDeadEnd(uint32_t nowUs) {
    resume(nowUs);
    if (!enableReverse_) return;
    deadEndEpisode_ = true;
    deadEnd_ = true;
    deadEndOpen_[0] = deadEndOpen_[1] = 0;
    deadEndEntryYaw_ = yaw_;
    deadEndEntryValid_ = yawValid_;
  }
  // 2026-12-21 (B): heading from the zigzag every tick (valid = MPU ready). Never called in
  // ROBOT_ZIGZAG_MODE 0: then the dead-end episode ends at any completed pivot, as before.
  void setYaw(float yawDeg, bool valid) {
    yaw_ = yawDeg;
    yawValid_ = valid;
  }
  // 2026-12-21 (C): the zigzag's last reverse pulse did not move the robot.
  void setRearBlocked(uint32_t nowUs) {
    rearBlocked_ = true;
    rearBlockedUs_ = nowUs;
  }
  // 2026-12-22 (B, C): the zigzag gave up a U-turn turning `dir` from the dead-end heading
  // `entryYaw`: a dead-end episode from that heading, every pivot keeps turning `dir`.
  // Call after resume / resumeDeadEnd.
  void setTurnLock(Motion dir, float entryYaw) {
    lockDir_ = dir;
    lockReverses_ = 0;
    deadEndEpisode_ = true;
    deadEndEntryYaw_ = entryYaw;
    deadEndEntryValid_ = yawValid_;
  }
  // 2026-12-22 review (B): the dead end's real heading for the episode (the robot may stand
  // angled in it at the hand-over). Forward only after turning kDeadEndExitDeg from there.
  void setDeadEndEntry(float entryYaw) {
    deadEndEpisode_ = true;
    deadEndEntryYaw_ = entryYaw;
    deadEndEntryValid_ = yawValid_;
  }
  bool turnLocked() const { return deadEndEpisode_ && lockDir_ != Motion::Stop; }
  bool rearBlocked() const { return rearBlocked_; }
  uint16_t rearStuck() const { return rearStuck_; }
  // In a dead-end episode (backing out, or waiting for a pulse, until a pivot is completed):
  // the zigzag does not time out of the hand-over then (a new lane would only hand over again).
  // 2026-12-21: except when no back-out pulse can come (rear blocked, or turned away from the
  // entry heading): the zigzag's 20 s limit then applies again (no deadlock).
  bool backingOut() const { return deadEndEpisode_ && !rearBlocked_ && !deadEndAngled(); }
  uint16_t backOutPulses() const { return backOutPulses_; }
  bool motionBounded() const {
    return escaping_ || nudge_.active() || phase_ == DrivePhase::Reversing ||
           phase_ == DrivePhase::TurningLeft || phase_ == DrivePhase::TurningRight;
  }
  uint32_t motionDeadlineUs() const {
    if (nudge_.active()) return nudge_.deadlineUs();
    if (escaping_)
      return escapeUs_ + (escapeReverse_ ? kReverseMaxUs : escapePivotUs_) -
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
  // (C) one kStepPivotUs pivot instead of standing still; false = no side has the room.
  bool stepPivot(float left, float front, float right, uint32_t nowUs, Decision& out);
  // (22/12 C) under a turn lock: step the locked way, else one reverse pulse, else give up the
  // lock if the other way has room (returns false: plan as without a lock), else stand.
  bool lockedStep(float left, float front, float right, uint32_t nowUs, Decision& out);
  void lockFromTurn(Motion dir) {  // the first pivot of a dead-end episode sets the lock
    if (deadEndEpisode_ && lockDir_ == Motion::Stop) lockDir_ = dir;
  }
  Decision escapeStep(uint32_t nowUs);
  void refillReverseBudget(uint32_t nowUs);
  // Dead-end back-out (2026-12-21): start / go on backing out here?
  bool deadEndWanted(float left, float front, float right, uint32_t nowUs);
  // One step of the back-out; false = it ended (a side opened or no pulse left): plan normally.
  bool deadEndStep(float left, float right, uint32_t nowUs, Decision& out);
  void enterDeadEnd();       // episode starts (records the entry heading), see kDeadEndExitDeg
  bool deadEndAngled() const;  // turned > kDeadEndBackOutDevDeg from the entry heading
  void beginRearCheck();     // a reverse pulse starts: remember the readings (kRearStuckCm)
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
  bool reverseFirst_ = false;  // see resumeReversing
  // Dead-end back-out (kDeadEndMaxPulses). The episode lasts until a pivot is completed: no
  // forward drive, no escape wiggle in between; deadEnd_ = the straight back-out is running.
  bool deadEndEpisode_ = false;
  bool deadEnd_ = false;
  uint8_t deadEndUsed_ = 0;         // pulses used, one returns per kReverseRefillUs
  uint32_t deadEndRefillUs_ = 0;
  uint8_t deadEndOpen_[2] = {0, 0};      // sweeps in a row with the pivot room [0 L, 1 R]
  uint32_t deadEndSeenUs_[2] = {0, 0};   // trigger time of the last sample counted
  float deadEndStartCm_[2] = {0, 0};     // diagonals when the running pulse started
  uint16_t backOutPulses_ = 0;
  // 2026-12-21 (B) heading (from the zigzag) and the heading the dead-end episode started at.
  float yaw_ = 0;
  bool yawValid_ = false;
  float deadEndEntryYaw_ = 0;
  bool deadEndEntryValid_ = false;
  // 2026-12-21 (C) did the last reverse pulse move the robot?
  bool rearCheck_ = false, rearPulseEnded_ = false, rearBlocked_ = false;
  float rearStartCm_[3] = {0, 0, 0};
  uint32_t rearPulseStartUs_ = 0, rearPulseEndUs_ = 0, rearBlockedUs_ = 0;
  uint16_t rearStuck_ = 0;
  uint8_t rearNoMove_ = 0;                // (B) judged pulses in a row that did not move
  uint32_t escapePivotUs_ = kEscapePivotMaxUs;
  Motion stepDir_ = Motion::Stop;         // (C) direction of the last step pivot
  Motion lockDir_ = Motion::Stop;         // (22/12 C) turn lock in a dead-end episode
  uint8_t lockReverses_ = 0;              // reverse pulses used under a lock in this episode
  uint32_t lockRefillUs_ = 0;             // one returns per kReverseRefillUs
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
