// Scenario tests for the zigzag planner (v4 changes): side memory kept through a realign,
// standing still while the MPU recalibrates, 8 deg realign without overshoot, DONE after the
// second sweep flip and when lane 1 started at the edge of the room.
// The REAL ZigzagDrive / RangeBank / BootDrive run against a point robot in an empty
// rectangular room (x to the right, y forward at boot; yaw 0 = +y, left turn = positive yaw).
// Forward 34 cm/s, reverse 25 cm/s, pivot 60 deg/s (measured ranges, simplified: no coast).
#include "boot_drive.hpp"
#include "range_bank.hpp"
#include "yaw_tracker.hpp"
#include "zigzag.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
using namespace robot;

static void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

namespace {
constexpr float kPi = 3.14159265f;

struct Post { float x, y, r; };
struct Room {
  float w = 200, h = 200;
  std::vector<Post> posts;
  // Distance from (x, y) along math angle phi (deg, 0 = +x) to the walls / posts, clipped at
  // 200 cm.
  float ray(float x, float y, float phi) const {
    const float dx = std::cos(phi * kPi / 180.0f), dy = std::sin(phi * kPi / 180.0f);
    float t = 200;
    if (dx > 1e-4f) t = std::fmin(t, (w - x) / dx);
    if (dx < -1e-4f) t = std::fmin(t, -x / dx);
    if (dy > 1e-4f) t = std::fmin(t, (h - y) / dy);
    if (dy < -1e-4f) t = std::fmin(t, -y / dy);
    for (const auto& p : posts) {  // ray / circle
      const float ox = x - p.x, oy = y - p.y;
      const float b = ox * dx + oy * dy, c = ox * ox + oy * oy - p.r * p.r;
      const float disc = b * b - c;
      if (disc < 0) continue;
      const float hit = -b - std::sqrt(disc);
      if (hit > 0) t = std::fmin(t, hit);
    }
    return t < 2 ? 2 : t;
  }
};

struct Rig {
  Room room;
  RangeBank bank{true};
  BootDrive drive{bank};
  ZigzagDrive zig{bank, drive};
  float x = 100, y = 30, yaw = 0, rate = 0;
  uint32_t now = 0;
  ImuStatus imu = ImuStatus::Ready;
  bool ir = false;
  Decision last{Motion::Stop, StopReason::BootWait};
  float sonar(uint8_t ch) const {
    const float phi = 90.0f + yaw + (ch == 0 ? 45.0f : ch == 2 ? -45.0f : 0.0f);
    return room.ray(x, y, phi);
  }
  void tick() {
    const uint32_t ms = now / 1000u;
    if (ms % 65 == 1) {
      const uint8_t ch = static_cast<uint8_t>((ms / 65) % 3);
      bank.record(ch, {RangeKind::Valid, sonar(ch), now - 1000u}, now);
    }
    last = zig.tick(ir, now, imu, yaw, rate);
    const float dt = 0.001f;
    const float phi = (90.0f + yaw) * kPi / 180.0f;
    rate = 0;
    switch (last.motion) {
      case Motion::Forward: x += 34 * dt * std::cos(phi); y += 34 * dt * std::sin(phi); break;
      case Motion::Reverse: x -= 25 * dt * std::cos(phi); y -= 25 * dt * std::sin(phi); break;
      case Motion::TurnLeft: rate = 60; break;
      case Motion::TurnRight: rate = -60; break;
      default: break;
    }
    yaw += rate * dt;
    now += 1000u;
  }
  // Runs until pred() is true or `ms` elapsed; returns pred().
  template <class P> bool runUntil(uint32_t ms, P pred) {
    for (uint32_t i = 0; i < ms; ++i) {
      if (pred()) return true;
      tick();
    }
    return pred();
  }
};
}  // namespace

int main() {
  {  // VIỆC 1 – the field log (2026-11-07): right wall at a 16 cm diagonal reading, a realign
     // stop with the front at ~33 cm, lane ends beside that wall -> must pivot LEFT (flip).
    Rig r;
    r.room.w = 200; r.room.h = 180;
    r.x = 200 - 11.3f;  // right diagonal reads 11.3 / sin 45 = 16 cm
    r.y = 30;
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane 1 starts");
    check(std::fabs(r.sonar(2) - 16.0f) < 0.5f, "right diagonal reads ~16 cm");
    // Drive until the front reads ~33 cm, then knock the heading 9 deg to the right.
    check(r.runUntil(8000, [&] { return r.sonar(1) <= 33.0f; }), "front reaches 33 cm");
    r.yaw -= 9.0f;
    check(r.runUntil(3000, [&] { return r.zig.realigns() == 1 && r.zig.phase() == ZigPhase::Lane; }),
          "realign at front ~33 cm, then the same lane continues");
    check(r.zig.sideMemory(false) < kZzPivotSideCm, "right wall still remembered after the realign");
    check(r.zig.sideMemory(true) >= kZzPivotSideCm, "left side free in memory");
    // Lane end: the first pivot must be to the LEFT (sweep flipped away from the wall).
    check(r.runUntil(5000, [&] { return r.zig.step() == ZigStep::EndAssess; }), "lane ends");
    Motion firstTurn = Motion::Stop;
    r.runUntil(3000, [&] {
      if (r.last.motion == Motion::TurnLeft || r.last.motion == Motion::TurnRight) {
        firstTurn = r.last.motion;
        return true;
      }
      return false;
    });
    check(firstTurn == Motion::TurnLeft, "lane end beside the right wall pivots LEFT");
    check(std::fabs(angleDiffDeg(r.zig.sweepHeadingDeg(), 90.0f)) < 1.0f && r.zig.flips() == 1,
          "sweep direction flipped to the left");
    check(!r.zig.startedAtEdge(), "wall on the sweep side is not an edge start");
  }
  {  // VIỆC 1 – memory ages with forward driving only, kept while standing.
    Rig r;
    r.room.w = 300; r.room.h = 400;
    r.x = 40; r.y = 30;  // left diagonal ~57 cm
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane starts");
    const float mem = r.zig.sideMemory(true);
    check(std::fabs(mem - 40.0f / std::sin(kPi / 4)) < 1.5f, "LaneStart records the current reading");
    r.x = 100;  // the wall "falls away" (left diagonal now ~141 cm)
    r.runUntil(1000, [] { return false; });
    check(r.zig.sideMemory(true) < 60.0f, "the near wall is kept for the next ~60 cm");
    r.runUntil(1500, [] { return false; });  // 2.5 s ~ 85 cm forward in total
    check(r.zig.phase() == ZigPhase::Lane, "still in the lane");
    check(r.zig.sideMemory(true) > 130.0f, "readings older than ~60 cm of driving are dropped");
  }
  {  // VIỆC 2 – MPU recalibrating: BOOT, motors stopped, no reactive driving.
    Rig r;
    r.imu = ImuStatus::Calibrating;
    unsigned moved = 0;
    for (uint32_t i = 0; i < 10500; ++i) {
      r.tick();
      if (r.last.motion != Motion::Stop) ++moved;
    }
    check(moved == 0 && r.zig.phase() == ZigPhase::Boot, "no motion while the MPU recalibrates");
    check(r.last.reason == StopReason::BootWait, "waiting reported as BootWait");
    r.imu = ImuStatus::Ready;
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Lane; }),
          "lanes start once the calibration succeeds");
  }
  {  // VIỆC 2 – calibration failed for good / sensor missing: reactive mode as before.
    for (ImuStatus s : {ImuStatus::CalibrationFailed, ImuStatus::Missing, ImuStatus::Lost}) {
      Rig r;
      r.imu = s;
      r.runUntil(5200, [] { return false; });
      check(r.zig.phase() == ZigPhase::ReactiveOnly && std::strcmp(r.zig.lastHandOver(), "NO_IMU") == 0,
            "no usable MPU after boot: reactive only");
    }
  }
  {  // VIỆC 3 – realign at 8 deg, aimed exactly at the lane heading.
    Rig r;
    r.room.w = 400; r.room.h = 600;
    r.x = 200; r.y = 30;
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane starts");
    r.yaw -= 7.0f;
    r.runUntil(1500, [] { return false; });
    check(r.zig.realigns() == 0 && r.zig.phase() == ZigPhase::Lane, "7 deg off: no realign");
    r.yaw -= 2.0f;  // now 9 deg off
    check(r.runUntil(1000, [&] { return r.zig.phase() == ZigPhase::Turn; }), "9 deg off: realign turn");
    check(r.zig.realigns() == 1, "one realign");
    check(std::fabs(angleDiffDeg(r.zig.turn().targetDeg(), r.zig.laneHeadingDeg())) < 0.01f,
          "realign aims exactly at the lane heading (no overshoot)");
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane continues");
    check(std::fabs(angleDiffDeg(r.yaw, r.zig.laneHeadingDeg())) <= kTurnToleranceDeg,
          "back on the lane heading within the turn tolerance");
  }
  {  // VIỆC 4 – second flip in a region: regions 1 and 2 wander on to another region,
     // from region kZzDoneRegions on it is DONE, stopped until reset; IR still latches.
    Rig r;
    r.room.w = 150; r.room.h = 160;
    r.x = 60; r.y = 30;
    check(r.runUntil(240000, [&] { return r.zig.phase() == ZigPhase::Fallback; }),
          "region 1 swept: hand-over");
    check(r.zig.flips() == 2 && r.zig.regions() == 1 &&
          std::strcmp(r.zig.lastHandOver(), "REGION_DONE") == 0,
          "region 1: second flip explores on (REGION_DONE), no DONE yet");
    check(r.zig.lanes() >= 4, "lanes driven across the room and back");
    check(r.runUntil(900000, [&] { return r.zig.phase() == ZigPhase::Done; }), "finally DONE");
    check(r.zig.regions() >= kZzDoneRegions && std::strcmp(r.zig.lastHandOver(), "REGION_DONE") == 0,
          "DONE on a second flip from region 3 on");
    unsigned moved = 0;
    for (uint32_t i = 0; i < 10000; ++i) {
      r.tick();
      if (r.last.motion != Motion::Stop) ++moved;
    }
    check(moved == 0 && r.zig.phase() == ZigPhase::Done, "DONE holds the motors stopped");
    check(r.last.reason == StopReason::NavigationWait && r.zig.drivePhase() == DrivePhase::WaitForPath,
          "DONE reported as NavigationWait / WaitForPath");
    r.ir = true;
    r.tick();
    check(r.zig.phase() == ZigPhase::FaultHeld && r.last.reason == StopReason::NoFloorOrIrSignalLost,
          "IR fault in DONE -> FAULT_HELD");
    r.ir = false;
    r.runUntil(2000, [] { return false; });
    check(r.zig.phase() == ZigPhase::FaultHeld && r.last.motion == Motion::Stop, "FAULT_HELD until reset");
  }
  {  // VIỆC 4 – lane 1 along the wall opposite the sweep side: the first blocked sweep = DONE.
    Rig r;
    r.room.w = 150; r.room.h = 160;
    r.x = 12; r.y = 30;  // left diagonal 12 / sin 45 = 17 cm < kZzPivotSideCm
    check(r.runUntil(240000, [&] { return r.zig.phase() == ZigPhase::Done; }), "edge start: DONE");
    check(r.zig.startedAtEdge(), "edge start detected at the end of lane 1");
    check(r.zig.flips() == 1 && std::strcmp(r.zig.lastHandOver(), "EDGE_DONE") == 0,
          "DONE at the first blocked sweep direction (no sweeping back)");
    check(r.x > 100, "it swept across to the far wall first");
    // v5 C3: the last shift ended at the far wall, so the last lane end does not pivot toward
    // it (log 1, 2026-11-10: that pivot was stopped at 9.2 cm).
    check(std::fabs(angleDiffDeg(r.yaw, r.zig.laneHeadingDeg())) <= kZzAimDeg + kTurnToleranceDeg,
          "C3: DONE without pivoting toward the far wall");
    check(r.zig.turnTroubles() == 0, "C3: no pivot got too close");
  }
  {  // v5 C3 without an edge start: at the far wall the sweep flips at the lane end, without
     // first pivoting toward the wall.
    Rig r;
    r.room.w = 150; r.room.h = 160;
    r.x = 60; r.y = 30;
    float yawAtFlip = 999;
    check(r.runUntil(240000, [&] {
      if (r.zig.flips() == 1) { yawAtFlip = r.yaw; return true; }
      return false;
    }), "C3: first flip at the far wall");
    check(std::fabs(angleDiffDeg(yawAtFlip, r.zig.laneHeadingDeg())) <=
              kZzAimDeg + kTurnToleranceDeg,
          "C3: flipped at the lane end, still facing the lane (no pivot toward the far wall)");
    check(r.x > 110, "C3: that was the far (right) wall");
  }
  {  // v5 C2: a lane ends with the front reading at most kZzFrontStopCm (was 18 cm).
    Rig r;
    r.room.w = 300; r.room.h = 200;
    r.x = 150; r.y = 30;
    check(r.runUntil(10000, [&] { return r.zig.step() == ZigStep::EndAssess; }), "C2: lane ends");
    const float front = r.sonar(1);
    check(front <= kZzFrontStopCm + 0.5f && front >= kZzFrontStopCm - 8.0f,
          "C2: stops 14..22 cm from the wall (one sonar period at 34 cm/s, no braking in the rig)");
    check(front > kZzReverseTriggerCm, "C2: no backup needed at this lane end");
  }
  {  // v5 C1 (log 4, 2026-11-11, 59.8 s): at the lane end beside the end wall the shift is
     // blocked and the sweep flips: a half turn. It must go to the side with more room (here
     // right, away from the end wall); the old code always went left.
    Rig r;
    r.room.w = 200; r.room.h = 150;
    r.x = 175; r.y = 30;  // right wall 25 cm away: room to pivot right, no room to shift right
    check(r.runUntil(20000, [&] { return r.zig.flips() == 1; }), "C1: shift blocked -> flip");
    check(r.zig.phase() == ZigPhase::Turn, "C1: half turn started");
    check(std::fabs(angleDiffDeg(r.zig.sweepHeadingDeg(), 90.0f)) < 1.0f, "C1: sweep now left");
    check(r.sonar(2) > r.sonar(0), "C1: (setup) the right diagonal reads more than the left");
    check(r.last.motion == Motion::TurnRight, "C1: half turn goes right, toward more room");
    check(r.runUntil(15000, [&] { return r.zig.phase() == ZigPhase::Shift; }),
          "C1: shift starts after the half turn");
    check(std::fabs(angleDiffDeg(r.yaw, 90.0f)) <= kZzAimDeg + kTurnToleranceDeg,
          "C1: facing the new sweep direction");
  }
  {  // v5 C1 retry: the half turn gets too close on its turning side (a post behind the right
     // corner, only reached while pivoting) -> back off, then turn the other way round.
    Rig r;
    r.room.w = 200; r.room.h = 150;
    r.x = 175; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.flips() == 1; }), "C1 retry: flip");
    const float phi = (90.0f + r.yaw - 120.0f) * kPi / 180.0f;  // behind, to the right
    r.room.posts.push_back({r.x + 9.0f * std::cos(phi), r.y + 9.0f * std::sin(phi), 2.5f});
    check(r.runUntil(5000, [&] { return r.zig.turnTroubles() == 1; }),
          "C1 retry: half turn too close on the right");
    check(r.zig.avoidTurnDir() == -1, "C1 retry: avoid turning right");
    Motion next = Motion::Stop;
    r.runUntil(5000, [&] {
      if (r.zig.phase() == ZigPhase::Turn &&
          (r.last.motion == Motion::TurnLeft || r.last.motion == Motion::TurnRight)) {
        next = r.last.motion;
        return true;
      }
      return false;
    });
    check(next == Motion::TurnLeft, "C1 retry: the retry turns left (the other way round)");
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Shift; }),
          "C1 retry: reaches the sweep heading and shifts");
    check(std::fabs(angleDiffDeg(r.yaw, 90.0f)) <= kZzAimDeg + kTurnToleranceDeg,
          "C1 retry: facing the sweep direction");
    check(r.zig.fallbacks() == 0 && r.zig.turnTroubles() == 1, "C1 retry: no further trouble");
  }
  std::puts("PASS: zigzag v4/v5 (side memory through realign, MPU recalibration wait, 8 deg"
            " realign, DONE after 2nd flip / edge start, IR in DONE, front stop, half-turn side"
            " and retry, far wall without pivot)");
}
