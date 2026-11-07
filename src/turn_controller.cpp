#include "turn_controller.hpp"
#include "yaw_tracker.hpp"
#include <cmath>

namespace robot {
const char* turnFailureName(TurnFailure failure) {
  switch (failure) {
    case TurnFailure::None: return "OK";
    case TurnFailure::Timeout: return "TIMEOUT";
    case TurnFailure::Stalled: return "STALLED";
    case TurnFailure::ImuLost: return "IMU_LOST";
    case TurnFailure::Aborted: return "ABORTED";
  }
  return "UNKNOWN";
}

void TurnController::start(float targetDeg, float yawDeg, uint32_t nowUs) {
  targetDeg_ = targetDeg;
  startYawDeg_ = yawDeg;
  startUs_ = endUs_ = nowUs;
  failure_ = TurnFailure::None;
  corrections_ = 0;
  retries_ = 0;
  retryCause_ = TurnFailure::None;
  mainCut_ = false;
  coastMeasured_ = false;
  cutYawDeg_ = cutRateDps_ = coastDeg_ = 0;
  lastYaw_ = yawDeg;
  lastUs_ = nowUs;
  const float err = angleDiffDeg(targetDeg, yawDeg);
  errorDeg_ = err;
  if (std::fabs(err) <= kTurnToleranceDeg) {
    finish(TurnState::Done, TurnFailure::None, yawDeg, nowUs);
    return;
  }
  mainDirection_ = err > 0 ? 1 : -1;
  beginPulse(mainDirection_, yawDeg, nowUs);
}

void TurnController::beginPulse(int8_t direction, float yawDeg, uint32_t nowUs) {
  direction_ = direction;
  state_ = TurnState::Turning;
  pulseUs_ = nowUs;
  stallCheckUs_ = nowUs;
  stallCheckYaw_ = yawDeg;
}

void TurnController::finish(TurnState state, TurnFailure failure, float yawDeg, uint32_t nowUs) {
  state_ = state;
  failure_ = failure;
  errorDeg_ = angleDiffDeg(targetDeg_, yawDeg);
  endUs_ = nowUs;
}

void TurnController::abort() {
  if (!active()) return;
  finish(TurnState::Failed, TurnFailure::Aborted, lastYaw_, lastUs_);
}

Motion TurnController::retryOrFail(TurnFailure cause, float yawDeg, uint32_t nowUs) {
  if (retries_ >= kTurnMaxRetries) {
    finish(TurnState::Failed, cause, yawDeg, nowUs);
    return Motion::Stop;
  }
  ++retries_;
  retryCause_ = cause;
  state_ = TurnState::Resting;
  restUs_ = nowUs;
  return Motion::Stop;
}

bool TurnController::withinTolerance() const {
  return state_ == TurnState::Done && std::fabs(errorDeg_) <= kTurnToleranceDeg;
}

Motion TurnController::tick(float yawDeg, float rateDps, bool imuOk, uint32_t nowUs) {
  if (!active()) return Motion::Stop;
  if (!imuOk) {
    finish(TurnState::Failed, TurnFailure::ImuLost, lastYaw_, nowUs);
    return Motion::Stop;
  }
  lastYaw_ = yawDeg;
  lastUs_ = nowUs;

  if (state_ == TurnState::Resting) {
    if (nowUs - restUs_ < kTurnRetryRestUs) return Motion::Stop;
    const float err = angleDiffDeg(targetDeg_, yawDeg);
    if (std::fabs(err) <= kTurnToleranceDeg) {
      finish(TurnState::Done, TurnFailure::None, yawDeg, nowUs);
      return Motion::Stop;
    }
    beginPulse(err > 0 ? 1 : -1, yawDeg, nowUs);
    // fall through: the retry pulse starts in this same tick
  }

  if (state_ == TurnState::Settling) {
    if (nowUs - settleUs_ < kTurnSettleUs) return Motion::Stop;
    if (mainCut_ && !coastMeasured_) {
      coastDeg_ = (yawDeg - cutYawDeg_) * mainDirection_;
      coastMeasured_ = true;
    }
    const float err = angleDiffDeg(targetDeg_, yawDeg);
    if (std::fabs(err) <= kTurnToleranceDeg || corrections_ >= kTurnMaxCorrections) {
      finish(TurnState::Done, TurnFailure::None, yawDeg, nowUs);
      return Motion::Stop;
    }
    ++corrections_;
    beginPulse(err > 0 ? 1 : -1, yawDeg, nowUs);
    // fall through: the correction pulse starts in this same tick
  }

  // Turning
  const float remaining = angleDiffDeg(targetDeg_, yawDeg) * direction_;
  float lead = std::fabs(rateDps) * kTurnCoastSec;
  if (lead < kTurnLeadMinDeg) lead = kTurnLeadMinDeg;
  if (lead > kTurnLeadMaxDeg) lead = kTurnLeadMaxDeg;
  if (remaining <= lead) {
    if (!mainCut_) {
      mainCut_ = true;
      cutYawDeg_ = yawDeg;
      cutRateDps_ = std::fabs(rateDps);
    }
    state_ = TurnState::Settling;
    settleUs_ = nowUs;
    return Motion::Stop;
  }
  if (nowUs - pulseUs_ >= kTurnPulseMaxUs) return retryOrFail(TurnFailure::Timeout, yawDeg, nowUs);
  if (nowUs - stallCheckUs_ >= kTurnStallUs) {
    if (std::fabs(yawDeg - stallCheckYaw_) < kTurnStallDeg)
      return retryOrFail(TurnFailure::Stalled, yawDeg, nowUs);
    stallCheckUs_ = nowUs;
    stallCheckYaw_ = yawDeg;
  }
  return direction_ > 0 ? Motion::TurnLeft : Motion::TurnRight;
}
}  // namespace robot
