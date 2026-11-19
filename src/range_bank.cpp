#include "range_timing.hpp"
#include "range_bank.hpp"
namespace robot {
void RangeBank::record(uint8_t channel, RangeSample sample, uint32_t nowUs) {
  if (health_ == RangeHealth::Ready) poll(nowUs);
  if (health_ == RangeHealth::Recovering && nowUs - recoveryUs_ > kRecoveryWindowUs) {
    health_ = RangeHealth::FaultHeld;
  }
  samples_.at(channel) = sample;
  const bool currentWindow = health_ != RangeHealth::Recovering ||
      static_cast<int32_t>(sample.triggeredUs - recoveryUs_) >= 0;
  if (sample.kind == RangeKind::Valid && currentWindow) {
    if (good_.at(channel) < 3) ++good_.at(channel);
  } else {
    good_.at(channel) = 0;
    if (health_ == RangeHealth::Ready && !bootHold_) recover(nowUs);
  }
  poll(nowUs);
}
void RangeBank::recover(uint32_t nowUs) {
  health_ = RangeHealth::Recovering;
  recoveryUs_ = nowUs;
  good_.fill(0);
  assessmentPending_ = true;
}
bool RangeBank::fresh(uint8_t channel, uint32_t nowUs) const {
  const auto& s = samples_.at(channel);
  return s.kind == RangeKind::Valid && nowUs - s.triggeredUs <= kFreshAgeUs;
}
bool RangeBank::allConfirmed(uint32_t nowUs) const {
  for (uint8_t i = 0; i < 3; ++i) {
    if (good_[i] < 3 || !fresh(i, nowUs)) return false;
  }
  return true;
}
void RangeBank::poll(uint32_t nowUs) {
  if (bootHold_) {
    health_ = allConfirmed(nowUs) ? RangeHealth::Ready : RangeHealth::Initializing;
    return;
  }
  if (health_ == RangeHealth::Ready) {
    for (uint8_t i = 0; i < 3; ++i) {
      if (!fresh(i, nowUs)) { recover(nowUs); break; }
    }
  }
  if (health_ == RangeHealth::Initializing && allConfirmed(nowUs)) {
    health_ = RangeHealth::Ready;
  }
  if (health_ == RangeHealth::Recovering) {
    if (nowUs - recoveryUs_ <= kRecoveryWindowUs && allConfirmed(nowUs)) {
      health_ = RangeHealth::Ready;
    } else if (nowUs - recoveryUs_ >= kRecoveryWindowUs) {
      health_ = RangeHealth::FaultHeld;
    }
  }
}
void RangeBank::requireReady(uint32_t nowUs) {
  bootHold_ = false;
  poll(nowUs);
  if (health_ == RangeHealth::Initializing) recover(nowUs);
}
bool RangeBank::retryRecovery(uint32_t nowUs) {
  if (health_ != RangeHealth::FaultHeld) return false;
  recover(nowUs);
  return true;
}
bool RangeBank::acknowledgeAssessment(uint32_t nowUs) {
  poll(nowUs);
  if (health_ != RangeHealth::Ready) return false;
  assessmentPending_ = false;
  return true;
}
Decision RangeBank::decide(Motion requested, uint32_t nowUs) {
  poll(nowUs);
  if (health_ == RangeHealth::Recovering) return {Motion::Stop, StopReason::RangeRecovering};
  if (health_ == RangeHealth::FaultHeld) return {Motion::Stop, StopReason::RangeFault};
  if (health_ == RangeHealth::Initializing) return {Motion::Stop, StopReason::RangeInitializing};
  if (assessmentPending_) return {Motion::Stop, StopReason::AssessmentRequired};
  return {requested, StopReason::None};
}
Decision RangeBank::decideNudge(Motion requested, uint8_t silent, uint32_t nowUs) {
  poll(nowUs);
  const Decision hold{Motion::Stop, StopReason::RangeRecovering};
  if (requested != Motion::TurnLeft && requested != Motion::TurnRight) return hold;
  if (health_ == RangeHealth::Ready || health_ == RangeHealth::Initializing) return hold;
  if (silent > 2 || samples_.at(silent).kind != RangeKind::NoFall) return hold;
  for (uint8_t i = 0; i < 3; ++i) {
    if (i == silent) continue;
    if (good_[i] < 3 || !fresh(i, nowUs)) return hold;
  }
  return {requested, StopReason::None};
}
const char* rangeKindName(RangeKind kind) {
  switch (kind) {
    case RangeKind::Missing: return "MISSING";
    case RangeKind::Valid: return "VALID";
    case RangeKind::NoRise: return "NO_RISE";
    case RangeKind::NoFall: return "NO_FALL";
    case RangeKind::Busy: return "BUSY";
    case RangeKind::Stale: return "STALE";
    case RangeKind::OutOfRange: return "OUT_OF_RANGE";
    case RangeKind::Malformed: return "MALFORMED";
    case RangeKind::Overflow: return "OVERFLOW";
  }
  return "UNKNOWN";
}
const char* rangeHealthName(RangeHealth health) {
  switch (health) {
    case RangeHealth::Initializing: return "INITIALIZING";
    case RangeHealth::Ready: return "READY";
    case RangeHealth::Recovering: return "RECOVERING";
    case RangeHealth::FaultHeld: return "FAULT_HELD";
  }
  return "UNKNOWN";
}
}  // namespace robot
