#include "status_logger.hpp"
#include <Arduino.h>
#include <cstdio>
#include <cstring>

namespace robot {
const char* stopReasonName(StopReason reason) {
  switch (reason) {
    case StopReason::None: return "NONE";
    case StopReason::NavigationWait: return "WAIT_FOR_PATH; AUTO_RECHECK";
    case StopReason::SensorWait: return "SENSOR_WAIT; AUTO_RETRY";
    case StopReason::NoFloorOrIrSignalLost: return "NO FLOOR OR SIGNAL LOST; HELD";
    case StopReason::RangeInitializing: return "SENSORS_NOT_READY";
    case StopReason::RangeRecovering: return "SENSOR_RECOVERY";
    case StopReason::RangeFault: return "SENSOR_FAULT; AUTO_RETRY";
    case StopReason::AssessmentRequired: return "ASSESSMENT_REQUIRED";
    case StopReason::AvoidanceLimit: return "AVOIDANCE_LIMIT; RESET REQUIRED";
    case StopReason::ReverseLimit: return "REVERSE_LIMIT; RESET REQUIRED";
    case StopReason::ControlTimeout: return "CONTROL_TIMEOUT; RESET REQUIRED";
    case StopReason::SideBlocked: return "SIDE_BLOCKED";
    case StopReason::NoEscape: return "NO_ESCAPE; RESET REQUIRED";
    case StopReason::Settling: return "SETTLING";
    case StopReason::BootWait: return "BOOT_5S";
    case StopReason::PathBlocked: return "PATH_BLOCKED";
    case StopReason::FrontTooClose: return "FRONT_TOO_CLOSE; RESET REQUIRED";
    case StopReason::CliffRecovery: return "CLIFF_BACKOFF";
    case StopReason::RemoteStop: return "REMOTE_STOP";
    case StopReason::FloorWait: return "NO_FLOOR_WAIT";  // 22/12: picked up while parked
  }
  return "UNKNOWN";
}
namespace {
void formatRanges(const RangeBank& bank, uint32_t nowUs, char (&ranges)[3][36]) {
  for (uint8_t i = 0; i < 3; ++i) {
    const auto& sample = bank.sample(i);
    if (bank.fresh(i, nowUs)) {
      std::snprintf(ranges[i], sizeof(ranges[i]), "%.1fcm",
                    static_cast<double>(sample.cm));
    } else {
      std::snprintf(ranges[i], sizeof(ranges[i]), "?/%s",
                    sample.kind == RangeKind::Valid ? "STALE" : rangeKindName(sample.kind));
    }
  }
}
const char* drivePhaseName(DrivePhase phase) {
  switch (phase) {
    case DrivePhase::SensorOnly: return "SENSOR_ONLY";
    case DrivePhase::BootWait: return "BOOT_WAIT";
    case DrivePhase::Assess: return "ASSESS";
    case DrivePhase::TurningLeft: return "TURN_LEFT";
    case DrivePhase::TurningRight: return "TURN_RIGHT";
    case DrivePhase::Settling: return "SETTLING";
    case DrivePhase::Running: return "RUNNING";
    case DrivePhase::Reversing: return "REVERSING";
    case DrivePhase::SideBlocked: return "SIDE_BLOCKED";
    case DrivePhase::Recovering: return "RECOVERING";
    case DrivePhase::WaitForPath: return "WAIT_FOR_PATH";
    case DrivePhase::FaultHeld: return "FAULT_HELD";
  }
  return "UNKNOWN";
}
void formatYaw(const ImuReport& imu, char (&out)[16]) {
  if (imu.status == ImuStatus::Ready) {
    std::snprintf(out, sizeof(out), "%.1f", static_cast<double>(imu.yawDeg));
  } else {
    std::snprintf(out, sizeof(out), "?%s", imuStatusName(imu.status));
  }
}
const char* motionName(Motion motion) {
  switch (motion) {
    case Motion::Stop: return "STOP";
    case Motion::Forward: return "FORWARD";
    case Motion::Reverse: return "REVERSE";
    case Motion::TurnLeft: return "TURN_LEFT";
    case Motion::TurnRight: return "TURN_RIGHT";
  }
  return "UNKNOWN";
}
}  // namespace
void StatusLogger::enqueue(Event event) {
    if (count_ < 8) {
      events_[(head_ + count_) % 8] = event;
      ++count_;
    } else {
      ++dropped_;
    }
}
void StatusLogger::poll(const RangeBank& bank, Decision decision, bool irHigh,
                        uint32_t nowUs, DrivePhase phase, Motion direction, uint8_t segments,
                        uint8_t pins, ImuReport imu) {
  if (!seen_ || bank.health() != previousHealth_ || decision.reason != previousReason_ ||
      phase != previousPhase_ || decision.motion != previousMotion_ ||
      direction != previousDirection_ || segments != previousSegments_) {
    Event event{bank.health(), decision.reason, nowUs, -1, RangeKind::Missing,
                phase, decision.motion};
    formatRanges(bank, nowUs, event.ranges);
    event.irHigh = irHigh;
    event.direction = direction;
    event.segments = segments;
    event.pins = pins;
    event.imu = imu;
    enqueue(event);
    previousHealth_ = bank.health();
    previousReason_ = decision.reason;
    previousPhase_ = phase;
    previousMotion_ = decision.motion;
    previousDirection_ = direction;
    previousSegments_ = segments;
    seen_ = true;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    RangeKind kind = bank.sample(i).kind;
    if (kind == RangeKind::Valid && !bank.fresh(i, nowUs)) kind = RangeKind::Stale;
    if (kind != previousKinds_[i]) {
      enqueue({bank.health(), decision.reason, nowUs, static_cast<int8_t>(i), kind,
               phase, decision.motion});
      previousKinds_[i] = kind;
    }
  }
  if (sent_ == length_) {
    length_ = sent_ = 0;
    pending_[0] = '\0';
    if (noteCount_ > 0) {
      std::snprintf(pending_, sizeof(pending_), "%s", notes_[noteHead_]);
      noteHead_ = static_cast<uint8_t>((noteHead_ + 1) % 4);
      --noteCount_;
    } else if (count_ > 0) {
      const Event event = events_[head_];
      head_ = (head_ + 1) % 8;
      --count_;
      if (event.channel >= 0) {
        const char channels[] = "LCR";
        std::snprintf(pending_, sizeof(pending_), "EVENT t=%lu CHANNEL=%c RANGE=%s\n",
                      static_cast<unsigned long>(event.atUs / 1000),
                      channels[event.channel], rangeKindName(event.kind));
      } else {
        char yaw[16];
        formatYaw(event.imu, yaw);
        std::snprintf(pending_, sizeof(pending_), "EVENT FW=autonomy-v4 t=%lu SENSOR=%s NAV=%s MOTOR=%s STOP=%s L=%s C=%s R=%s IR=%d DIR=%s TURNS=%u PINS=%u%u%u%u YAW=%s\n",
                    static_cast<unsigned long>(event.atUs / 1000),
                    rangeHealthName(event.health), drivePhaseName(event.phase),
                    motionName(event.motion), stopReasonName(event.reason),
                    event.ranges[0], event.ranges[1], event.ranges[2], event.irHigh ? 1 : 0,
                    motionName(event.direction), static_cast<unsigned>(event.segments),
                    event.pins & 1u, (event.pins >> 1) & 1u,
                    (event.pins >> 2) & 1u, (event.pins >> 3) & 1u, yaw);
      }
    } else if (dropped_ > 0) {
      std::snprintf(pending_, sizeof(pending_), "LOG_DROPPED=%lu\n",
                    static_cast<unsigned long>(dropped_));
      dropped_ = 0;
    } else if (nowUs - snapshotUs_ >= 500000UL) {
      snapshotUs_ = nowUs;
      char ranges[3][36];
      formatRanges(bank, nowUs, ranges);
      char yaw[16];
      formatYaw(imu, yaw);
      std::snprintf(pending_, sizeof(pending_),
                    "FW=autonomy-v4 t=%lu L=%s C=%s R=%s IR=%d SENSOR=%s NAV=%s MOTOR=%s STOP=%s DIR=%s TURNS=%u PINS=%u%u%u%u YAW=%s\n",
                    static_cast<unsigned long>(nowUs / 1000),
                    ranges[0], ranges[1], ranges[2], irHigh ? 1 : 0,
                    rangeHealthName(bank.health()), drivePhaseName(phase),
                    motionName(decision.motion), stopReasonName(decision.reason),
                    motionName(direction), static_cast<unsigned>(segments),
                    pins & 1u, (pins >> 1) & 1u, (pins >> 2) & 1u, (pins >> 3) & 1u, yaw);
    }
    length_ = std::strlen(pending_);
    if (length_ == 0) return;
    if (mirror_ != nullptr) mirror_(pending_, length_);
  }
  const int room = Serial.availableForWrite();
  if (room <= 0) return;
  size_t chunk = length_ - sent_;
  if (chunk > 32) chunk = 32;
  if (chunk > static_cast<size_t>(room)) chunk = static_cast<size_t>(room);
  sent_ += Serial.write(reinterpret_cast<const uint8_t*>(pending_ + sent_), chunk);
}
bool StatusLogger::note(const char* text) {
  if (noteCount_ >= 4) return false;
  std::snprintf(notes_[(noteHead_ + noteCount_) % 4], sizeof(notes_[0]), "%s", text);
  ++noteCount_;
  return true;
}
}  // namespace robot
