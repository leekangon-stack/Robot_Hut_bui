#include "turn_test.hpp"
#include <cmath>
#include <cstdio>

namespace robot {
const char* turnTestStateName(TurnTestState state) {
  switch (state) {
    case TurnTestState::WaitImu: return "WAIT_IMU";
    case TurnTestState::Pause: return "PAUSE";
    case TurnTestState::Turning: return "TURNING";
    case TurnTestState::Finished: return "FINISHED";
    case TurnTestState::Aborted: return "ABORTED";
  }
  return "UNKNOWN";
}

const char* turnPatternName(TurnPattern pattern) {
  return pattern == TurnPattern::SameDirection ? "SAME_DIR" : "ALTERNATE";
}

bool turnTestIsLeft(TurnPattern pattern, uint8_t index) {
  if (pattern == TurnPattern::SameDirection) return index < kTurnTestPairs;
  return (index % 2) == 0;
}

float turnTestOffsetDeg(TurnPattern pattern, uint8_t index) {
  if (pattern == TurnPattern::SameDirection) {
    const int steps = index < kTurnTestPairs ? index + 1 : 2 * kTurnTestPairs - 1 - index;
    return kTurnTestAngleDeg * static_cast<float>(steps);
  }
  return (index % 2) == 0 ? kTurnTestAngleDeg : 0.0f;
}

void TurnStats::add(const TurnResult& r) {
  ++count;
  retries += r.retries;
  if (r.failure != TurnFailure::None) {
    ++failures;
    return;  // a failed turn has no meaningful error; counted separately
  }
  const float a = std::fabs(r.errorDeg);
  sumErr += r.errorDeg;
  sumAbsErr += a;
  if (a > maxAbsErr) maxAbsErr = a;
  if (a > kTurnToleranceDeg) ++outOfTolerance;
  corrections += r.corrections;
  sumCoast += r.coastDeg;
  sumRate += r.cutRateDps;
  sumMs += r.durationMs;
}

void TurnTest::begin(uint32_t nowUs, TurnPattern pattern) {
  beginUs_ = nowUs;
  pattern_ = pattern;
  state_ = TurnTestState::WaitImu;
  completed_ = 0;
  hasResult_ = summaryPending_ = false;
  left_ = TurnStats();
  right_ = TurnStats();
}

void TurnTest::end(TurnTestState state) {
  state_ = state;
  summaryPending_ = true;
}

void TurnTest::record(float yawDeg) {
  TurnResult r;
  r.index = static_cast<uint8_t>(completed_ + 1);
  r.left = turnTestIsLeft(pattern_, completed_);
  r.targetDeg = turn_.targetDeg();
  r.yawDeg = yawDeg;
  r.errorDeg = turn_.errorDeg();
  r.turnedDeg = yawDeg - turn_.startYawDeg();
  r.coastDeg = turn_.coastDeg();
  r.cutRateDps = turn_.cutRateDps();
  r.durationMs = turn_.elapsedUs() / 1000u;
  r.corrections = turn_.corrections();
  r.retries = turn_.retries();
  r.failure = turn_.failure();
  (r.left ? left_ : right_).add(r);
  pending_ = r;
  hasResult_ = true;
  ++completed_;
}

Decision TurnTest::tick(uint32_t nowUs, bool imuOk, float yawDeg, float rateDps, bool irFault) {
  if (state_ == TurnTestState::Finished) return {Motion::Stop, StopReason::NavigationWait};
  if (state_ == TurnTestState::Aborted) return {Motion::Stop, StopReason::NoFloorOrIrSignalLost};
  if (irFault) {
    if (turn_.active()) {
      turn_.abort();
      record(yawDeg);
    }
    end(TurnTestState::Aborted);
    return {Motion::Stop, StopReason::NoFloorOrIrSignalLost};
  }
  switch (state_) {
    case TurnTestState::WaitImu:
      if (nowUs - beginUs_ < kTurnTestStartUs || !imuOk) return {Motion::Stop, StopReason::BootWait};
      baseDeg_ = yawDeg;
      state_ = TurnTestState::Pause;
      pauseUs_ = nowUs;
      return {Motion::Stop, StopReason::Settling};
    case TurnTestState::Pause: {
      if (nowUs - pauseUs_ < kTurnTestPauseUs) return {Motion::Stop, StopReason::Settling};
      if (!imuOk) {
        end(TurnTestState::Aborted);
        return {Motion::Stop, StopReason::SensorWait};
      }
      turn_.start(baseDeg_ + turnTestOffsetDeg(pattern_, completed_), yawDeg, nowUs);
      state_ = TurnTestState::Turning;
      [[fallthrough]];  // start moving in the same tick
    }
    case TurnTestState::Turning: {
      const Motion m = turn_.tick(yawDeg, rateDps, imuOk, nowUs);
      if (!turn_.finished()) return {m, StopReason::None};
      record(yawDeg);
      if (turn_.state() == TurnState::Failed) {
        end(TurnTestState::Aborted);
        return {Motion::Stop, StopReason::SensorWait};
      }
      if (completed_ >= 2 * kTurnTestPairs) {
        end(TurnTestState::Finished);
        return {Motion::Stop, StopReason::NavigationWait};
      }
      state_ = TurnTestState::Pause;
      pauseUs_ = nowUs;
      return {Motion::Stop, StopReason::Settling};
    }
    default:
      return {Motion::Stop, StopReason::Settling};
  }
}

bool TurnTest::takeResult(TurnResult& out) {
  if (!hasResult_) return false;
  out = pending_;
  hasResult_ = false;
  return true;
}

bool TurnTest::takeSummary() {
  if (!summaryPending_) return false;
  summaryPending_ = false;
  return true;
}

int formatTurnResult(char* out, std::size_t size, const TurnResult& r) {
  return std::snprintf(out, size,
                       "TURNTEST n=%u dir=%c target=%.1f yaw=%.1f err=%+.1f turned=%.1f "
                       "coast=%.1f cut_rate=%.0f ms=%lu corr=%u retry=%u result=%s\n",
                       static_cast<unsigned>(r.index), r.left ? 'L' : 'R',
                       static_cast<double>(r.targetDeg), static_cast<double>(r.yawDeg),
                       static_cast<double>(r.errorDeg), static_cast<double>(r.turnedDeg),
                       static_cast<double>(r.coastDeg), static_cast<double>(r.cutRateDps),
                       static_cast<unsigned long>(r.durationMs),
                       static_cast<unsigned>(r.corrections), static_cast<unsigned>(r.retries),
                       turnFailureName(r.failure));
}

int formatTurnSummary(char* out, std::size_t size, bool left, const TurnStats& s) {
  return std::snprintf(out, size,
                       "TURNTEST_SUMMARY dir=%c n=%u mean_err=%+.1f mean_abs=%.1f max_abs=%.1f "
                       "out_tol=%u corr=%u retry=%u coast=%.1f cut_rate=%.0f ms=%lu fail=%u\n",
                       left ? 'L' : 'R', static_cast<unsigned>(s.count),
                       static_cast<double>(s.meanErr()), static_cast<double>(s.meanAbsErr()),
                       static_cast<double>(s.maxAbsErr), static_cast<unsigned>(s.outOfTolerance),
                       static_cast<unsigned>(s.corrections), static_cast<unsigned>(s.retries),
                       static_cast<double>(s.meanCoast()),
                       static_cast<double>(s.meanRate()), static_cast<unsigned long>(s.meanMs()),
                       static_cast<unsigned>(s.failures));
}
}  // namespace robot
