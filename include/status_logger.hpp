#pragma once
#include "range_bank.hpp"
#include <cstddef>

namespace robot {
// Bounded output at the serial boundary; sensor/IR decisions never wait on it.
class StatusLogger {
 public:
  void poll(const RangeBank& bank, Decision decision, bool irHigh, uint32_t nowUs,
            DrivePhase phase = DrivePhase::SensorOnly,
            Motion direction = Motion::Stop, uint8_t segments = 0);
 private:
  struct Event {
    RangeHealth health; StopReason reason; uint32_t atUs;
    int8_t channel; RangeKind kind;
    DrivePhase phase; Motion motion;
    char ranges[3][36]{};
    bool irHigh = false;
    Motion direction = Motion::Stop;
    uint8_t segments = 0;
  };
  void enqueue(Event event);
  Event events_[8]{};
  uint8_t head_ = 0, count_ = 0;
  uint32_t dropped_ = 0;
  bool seen_ = false;
  RangeHealth previousHealth_ = RangeHealth::Initializing;
  StopReason previousReason_ = StopReason::None;
  DrivePhase previousPhase_ = DrivePhase::SensorOnly;
  Motion previousMotion_ = Motion::Stop;
  Motion previousDirection_ = Motion::Stop;
  uint8_t previousSegments_ = 0;
  std::array<RangeKind, 3> previousKinds_{{RangeKind::Missing, RangeKind::Missing,
                                        RangeKind::Missing}};
  uint32_t snapshotUs_ = 0;
  char pending_[320]{};
  std::size_t length_ = 0, sent_ = 0;
};
const char* stopReasonName(StopReason reason);
}  // namespace robot
