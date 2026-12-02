// Scenario tests for the zigzag planner (v4 changes): side memory kept through a realign,
// standing still while the MPU recalibrates, 8 deg realign without overshoot, DONE after the
// second sweep flip and when lane 1 started at the edge of the room.
// The REAL ZigzagDrive / RangeBank / BootDrive run against a point robot in an empty
// rectangular room (x to the right, y forward at boot; yaw 0 = +y, left turn = positive yaw).
// Forward 34 cm/s, reverse 35 cm/s (both measured), pivot 60 deg/s (simplified: no coast).
#include "boot_drive.hpp"
#include "range_bank.hpp"
#include "yaw_tracker.hpp"
#include "zigzag.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>
using namespace robot;

static void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

namespace {
constexpr float kPi = 3.14159265f;

struct Post { float x, y, r; };
struct Box { float x0, y0, x1, y1; };
struct Room {
  float w = 200, h = 200;
  std::vector<Post> posts;
  std::vector<Box> boxes;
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
    for (const auto& q : boxes) {  // ray / axis-aligned box (slab method)
      float tmin = 0, tmax = 1e9f;
      const float o[2] = {x, y}, d[2] = {dx, dy}, lo[2] = {q.x0, q.y0}, hi[2] = {q.x1, q.y1};
      bool miss = false;
      for (int k = 0; k < 2 && !miss; ++k) {
        if (std::fabs(d[k]) < 1e-6f) {
          if (o[k] < lo[k] || o[k] > hi[k]) miss = true;
          continue;
        }
        float t0 = (lo[k] - o[k]) / d[k], t1 = (hi[k] - o[k]) / d[k];
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::fmax(tmin, t0);
        tmax = std::fmin(tmax, t1);
        if (tmin > tmax) miss = true;
      }
      if (!miss && tmin > 0) t = std::fmin(t, tmin);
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
  // NO_MOTION tests: the robot cannot drive forward past y = blockY (an object below the sonar
  // beam, a cable); dead = the motors do not move it at all (battery / wire).
  float blockY = 1e9f;
  bool dead = false;
  // Side sonar readings forced to these values when > 0 (objects the point-robot room cannot
  // model: seen only beside the robot, never ahead of it).
  float overrideL = -1, overrideR = -1;
  bool silentC = false;  // v1.3: the front sonar gets no echo at all (NO_FALL)
  Decision last{Motion::Stop, StopReason::BootWait};
  bool paused = false;  // phone pause (2026-11-29): main.cpp does not tick the planner
  // 2026-11-29 cliff tests: the real safety interlock between the planner and the wheels, and
  // a floor edge the sonars cannot see (the point robot = the front IR): y >= cliffY or
  // x >= cliffX is "no floor".
  bool safetyLayer = false;
  float cliffY = 1e9f, cliffX = 1e9f;
  SafetyInterlock guard;
  Motion applied = Motion::Stop;
  float maxY = -1e9f, maxX = -1e9f;  // farthest the IR got
  float sonar(uint8_t ch) const {
    const float phi = 90.0f + yaw + (ch == 0 ? 45.0f : ch == 2 ? -45.0f : 0.0f);
    return room.ray(x, y, phi);
  }
  void tick() {
    const uint32_t ms = now / 1000u;
    if (ms % 65 == 1) {
      const uint8_t ch = static_cast<uint8_t>((ms / 65) % 3);
      float d = sonar(ch);
      if (ch == 0 && overrideL > 0) d = overrideL;
      if (ch == 2 && overrideR > 0) d = overrideR;
      if (ch == 1 && silentC) bank.record(ch, {RangeKind::NoFall, 0, now - 1000u}, now);
      else bank.record(ch, {RangeKind::Valid, d, now - 1000u}, now);
    }
    if (paused) {
      last = {Motion::Stop, StopReason::NavigationWait};
    } else if (safetyLayer) {  // like main.cpp + SafetyRuntime
      guard.observeIr(y >= cliffY || x >= cliffX, applied, now);
      if (guard.takeCliff()) zig.onCliff(now, guard.lastBackOffUs());
      if (guard.recovering() || guard.fault()) {
        last = guard.decide(Motion::Stop);
      } else {
        last = zig.tick(false, now, imu, yaw, rate);
        last.motion = guard.decide(last.motion).motion;
      }
      applied = last.motion;
    } else {
      last = zig.tick(ir, now, imu, yaw, rate);
    }
    const float dt = 0.001f;
    const float phi = (90.0f + yaw) * kPi / 180.0f;
    rate = 0;
    switch (dead ? Motion::Stop : last.motion) {
      case Motion::Forward:
        x += 34 * dt * std::cos(phi);
        y += 34 * dt * std::sin(phi);
        if (y > blockY) y = blockY;
        break;
      case Motion::Reverse: x -= 35 * dt * std::cos(phi); y -= 35 * dt * std::sin(phi); break;
      case Motion::TurnLeft: rate = 60; break;
      case Motion::TurnRight: rate = -60; break;
      default: break;
    }
    yaw += rate * dt;
    now += 1000u;
    if (y > maxY) maxY = y;
    if (x > maxX) maxX = x;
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
  {  // v1.1: a pocket narrower than the 30 cm chassis (26 cm). The diagonals see the faces at its
     // mouth falling fast (SIDE_CLOSING): the lane ends BEFORE the mouth (the front corners
     // would hit those faces), then the robot shifts as usual. (v5.1 drove the point robot of
     // this test into the pocket and backed out again.)
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 165, 87, 200});    // left of the pocket
    r.room.boxes.push_back({113, 165, 200, 200}); // right of the pocket (pocket 26 cm wide)
    r.x = 100; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.step() == ZigStep::EndAssess; }),
          "v1.1 pocket: the lane ends");
    check(std::strcmp(r.zig.lastHandOver(), "SIDE_CLOSING") == 0 && r.zig.closingStops() == 1,
          "v1.1 pocket: ended by SIDE_CLOSING");
    check(r.y < 165.0f - 8.0f, "v1.1 pocket: stopped before the mouth");
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Shift; }),
          "v1.1 pocket: turns and shifts");
    // v1.2: the diagonals still read 19 cm at the stop (< kZzPivotNowCm 21): one pulse back
    // first, then the pivot - never a hand-over.
    check(r.zig.fallbacks() == 0 && r.zig.escapes() <= 1, "v1.1 pocket: no hand-over");
  }
  {  // v5.1 A: the lane runs along a wall close on the left (diagonal 18 cm: never room to pivot
     // left) and ends where a box appears on the right: no room either way at the lane end.
     // Back out along the lane until the right side (open further back) has room, then shift
     // as usual - no hand-over to the reactive mode.
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 0, 87, 200});      // wall along the whole lane on the left
    r.room.boxes.push_back({113, 165, 200, 200}); // box at the end on the right
    r.x = 100; r.y = 30;
    float yEnd = 0;
    check(r.runUntil(20000, [&] {
      if (r.zig.step() == ZigStep::EndAssess && yEnd == 0) yEnd = r.y;
      return r.zig.escapes() == 1;
    }), "A: no room to pivot at the lane end -> escape starts");
    check(r.zig.fallbacks() == 0, "A: no hand-over");
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Shift; }),
          "A: after backing out it turns and shifts");
    check(r.zig.fallbacks() == 0 && r.zig.escapes() == 1, "A: still no hand-over, one escape");
    check(r.zig.escapedCm() <= kZzEscapeMaxCm + 0.1f && r.zig.escapedCm() > 5.0f,
          "A: backed out within the limit");
    check(yEnd - r.y > 5.0f && yEnd - r.y <= kZzEscapeMaxCm, "A: really moved back along the lane");
  }
  {  // v5.1 A: a long dead-end corridor (no room anywhere in the side memory): back out at most
     // kZzEscapeMaxCm (never past the lane start), then hand over as before.
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 0, 87, 200});
    r.room.boxes.push_back({113, 0, 200, 200});
    r.x = 100; r.y = 30;
    float yEnd = 0;
    check(r.runUntil(20000, [&] {
      if (r.zig.step() == ZigStep::EndAssess && yEnd == 0) yEnd = r.y;
      return r.zig.phase() == ZigPhase::Fallback;
    }), "A: corridor -> hand-over in the end");
    check(r.zig.escapes() == 1 && std::strcmp(r.zig.lastHandOver(), "NO_PIVOT_ROOM") == 0,
          "A: escaped first, then NO_PIVOT_ROOM");
    check(yEnd - r.y <= kZzEscapeMaxCm + 1.0f, "A: never backs out more than the limit");
    check(r.y > 30.0f - 1.0f, "A: never backs out past the lane start");
  }
  {  // v5.1 A: a short lane (started near the dead end): backs out at most what it drove.
    Rig r;
    r.room.w = 200; r.room.h = 100;
    r.room.boxes.push_back({0, 0, 87, 100});
    r.room.boxes.push_back({113, 0, 200, 100});
    r.x = 100; r.y = 40;  // ~30 cm of lane before the stop
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Fallback; }),
          "A: short lane -> hand-over");
    check(r.y > 40.0f - 0.5f, "A: never behind the lane start");
  }
  {  // v5.2 (floor log, dead end run 1): the lane starts with the front at only 30 cm and both
     // diagonals at ~18 cm. Those readings are far too short to be the end wall (~1.41 x 30),
     // so they are sides: no pivot may be tried toward either side (the old code remembered
     // nothing below a 40 cm front and pivoted until the sonars read 6.9 / 4.9 cm).
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 0, 87, 200});
    r.room.boxes.push_back({113, 0, 200, 200});
    r.x = 100; r.y = 170;  // front wall 30 cm ahead, sides 13 cm (diagonals 18.4 cm)
    bool pivoted = false;
    check(r.runUntil(20000, [&] {
      if (r.last.motion == Motion::TurnLeft || r.last.motion == Motion::TurnRight) pivoted = true;
      return r.zig.phase() == ZigPhase::Fallback;
    }), "v5.2: narrow start -> hand-over");
    check(!pivoted, "v5.2: no pivot toward a side that was seen at 18 cm");
    check(r.zig.sideMemory(true) < kZzPivotSideCm && r.zig.sideMemory(false) < kZzPivotSideCm,
          "v5.2: both sides remembered although the front was below 40 cm");
    check(std::strcmp(r.zig.lastHandOver(), "NO_PIVOT_ROOM") == 0, "v5.2: NO_PIVOT_ROOM");
  }
  {  // v5.2: the end wall itself must still not count as a side (front 30 cm, open sides: the
     // diagonals see the end wall at ~42 cm > 1.2 x 30).
    Rig r;
    r.room.w = 300; r.room.h = 200;
    r.x = 150; r.y = 170;
    check(r.runUntil(10000, [&] { return r.zig.step() == ZigStep::EndAssess; }), "v5.2: lane ends");
    check(r.zig.sideMemory(true) >= kZzPivotSideCm && r.zig.sideMemory(false) >= kZzPivotSideCm,
          "v5.2: end wall not taken for a side wall");
  }
  {  // v1.0 NO_MOTION: an object the sonars do not see stops the robot with the front at 50 cm.
     // Each stall: stop, one reverse pulse, lane again; the 3rd stall in a row: DONE.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    r.blockY = 250;  // front wall then reads 50 cm
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "stall: lane starts");
    check(r.runUntil(12000, [&] { return r.zig.stalls() == 1; }), "stall: 1st NO_MOTION");
    check(r.last.motion == Motion::Stop && r.zig.phase() == ZigPhase::Settle,
          "stall: the robot stops first");
    check(std::strcmp(r.zig.lastHandOver(), "NO_MOTION") == 0, "stall: why=NO_MOTION");
    check(r.runUntil(2000, [&] { return r.last.motion == Motion::Reverse; }),
          "stall: then backs off");
    check(r.zig.motionBounded(), "stall: the reverse pulse is a bounded motion");
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Lane; }),
          "stall: the lane is tried again");
    check(r.y < 250 - 5, "stall: backed off ~7 cm");
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Done; }),
          "stall: 3rd NO_MOTION in a row -> DONE");
    check(r.zig.stalls() == kZzMaxStalls, "stall: exactly 3 stalls");
    check(std::strcmp(r.zig.lastHandOver(), "NO_MOTION") == 0, "stall: DONE why=NO_MOTION");
    bool moved = false;
    r.runUntil(5000, [&] { if (r.last.motion != Motion::Stop) moved = true; return false; });
    check(!moved, "stall: DONE keeps the motors stopped");
    r.ir = true;
    r.tick();
    check(r.zig.phase() == ZigPhase::FaultHeld, "stall: IR fault still latches after DONE");
  }
  {  // v1.0 NO_MOTION: the motors do not move the robot at all (battery / wire), front 40 cm.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 260;
    r.dead = true;
    check(r.runUntil(30000, [&] { return r.zig.phase() == ZigPhase::Done; }),
          "dead motors: DONE");
    check(std::strcmp(r.zig.lastHandOver(), "NO_MOTION") == 0, "dead motors: why=NO_MOTION");
  }
  {  // v1.0 NO_MOTION: stuck once, then free again: the lane finishes and the count starts over.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    r.blockY = 250;
    check(r.runUntil(20000, [&] { return r.zig.stalls() == 1; }), "one stall");
    r.blockY = 1e9f;
    check(r.runUntil(10000, [&] { return r.zig.step() == ZigStep::EndAssess; }),
          "one stall: the lane then reaches its end");
    check(r.runUntil(60000, [&] { return r.zig.lanes() >= 4; }), "one stall: lanes go on");
    check(r.zig.stalls() == 1 && r.zig.phase() != ZigPhase::Done, "one stall: no DONE");
  }
  {  // v1.0 NO_MOTION must not fire in normal driving (whole region swept, no stall counted).
    Rig r;
    r.room.w = 200; r.room.h = 200;
    check(r.runUntil(240000, [&] { return r.zig.phase() == ZigPhase::Done; }) ||
              r.zig.lanes() >= 6, "normal run sweeps on");
    check(r.zig.stalls() == 0, "normal run: no NO_MOTION");
  }
  {  // v1.0 run time limit: DONE (TIME_LIMIT) at the limit, also out of the middle of a lane.
    check(kZzMaxRunUs == 900000000UL, "default run time limit is 15 min");
    Rig r;
    r.room.w = 300; r.room.h = 400;
    r.x = 150; r.y = 30;
    r.zig.setMaxRunUs(7000000u);
    r.runUntil(6900, [] { return false; });
    check(r.zig.phase() == ZigPhase::Lane, "limit: lane runs before the limit");
    check(r.runUntil(200, [&] { return r.zig.phase() == ZigPhase::Done; }), "limit: DONE at 7 s");
    check(r.now <= 7002000u && r.last.motion == Motion::Stop, "limit: stopped on time");
    check(std::strcmp(r.zig.lastHandOver(), "TIME_LIMIT") == 0, "limit: why=TIME_LIMIT");
    r.ir = true;
    r.tick();
    check(r.zig.phase() == ZigPhase::FaultHeld, "limit: IR fault still latches");
  }
  {  // v1.0 run time limit off (0): keeps running.
    Rig r;
    r.room.w = 300; r.room.h = 400;
    r.zig.setMaxRunUs(0);
    r.runUntil(20000, [] { return false; });
    check(r.zig.phase() != ZigPhase::Done, "limit 0: no TIME_LIMIT");
  }
  {  // v1.1 SIDE_CLOSING (floor log 16/11, bai 3 lane 7: R 36.7 -> 16.6 -> 4.3 cm): a post
     // ahead-right that the front sonar does not see. The lane must end while the right
     // diagonal still reads well above the 13 cm side stop, and the robot must not touch it.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.room.posts.push_back({122, 150, 4});  // a chair leg 22 cm right of the lane, 120 cm ahead
    r.x = 100; r.y = 30;
    float minR = 200;
    check(r.runUntil(20000, [&] {
      if (r.zig.phase() == ZigPhase::Lane) minR = std::fmin(minR, r.sonar(2));
      return r.zig.step() == ZigStep::EndAssess;
    }), "closing: the lane ends");
    check(std::strcmp(r.zig.lastHandOver(), "SIDE_CLOSING") == 0, "closing: why=SIDE_CLOSING");
    check(minR > kZzSideStopCm, "closing: stopped before the 13 cm side stop was reached");
  }
  {  // v1.1: a wall right beside the lane (parallel, diagonal ~18 cm) never ends the lane early.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.room.boxes.push_back({0, 0, 87, 300});
    r.x = 100; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.step() == ZigStep::EndAssess; }), "parallel: ends");
    check(r.zig.closingStops() == 0 && r.sonar(1) <= kZzFrontStopCm + 1.0f,
          "parallel: the lane runs to the end wall");
  }
  {  // v1.1 side memory while driving (floor log 16/11 test 1, lane 1): the front is already
     // below 40 cm when an object shows up close on the sweep side (R 16.9 cm at C 37.3,
     // 0.45 x C). It must be remembered: the lane end must not pivot toward it (the floor run
     // did, and was only stopped at 6.8 cm), it sweeps the other way instead.
    Rig r;
    r.room.w = 300; r.room.h = 200;
    r.x = 150; r.y = 140;  // front 60 cm, sweep side = right
    check(r.runUntil(10000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "driving memory: lane");
    check(r.runUntil(5000, [&] { return r.sonar(1) <= 38.0f; }), "driving memory: front 38 cm");
    r.overrideR = 16.9f;
    check(r.runUntil(3000, [&] { return r.zig.step() == ZigStep::EndAssess; }),
          "driving memory: the lane ends");
    check(r.zig.sideMemory(false) < kZzPivotSideCm,
          "driving memory: the close right side is remembered below a 40 cm front");
    Motion first = Motion::Stop;
    r.runUntil(3000, [&] {
      if (r.zig.phase() == ZigPhase::Turn && r.last.motion != Motion::Stop) first = r.last.motion;
      return first != Motion::Stop;
    });
    check(first == Motion::TurnLeft, "driving memory: no pivot toward it, sweeps left instead");
  }
  {  // v1.2 (floor log 16/11 22:52, run 2, 27.7..30.6 s): the robot stands inside a 23 cm
     // corridor (diagonals ~16.6 cm both sides, like the real 52 cm pocket) with a wall 30 cm
     // ahead, hands over, and the reactive mode times out there. The lanes restart with a
     // blocked start -> escape. Old code: the stale lane budget allowed 2 pulses, they popped
     // the single memory bucket, the right side looked free, the pivot was allowed at 18.2 cm
     // and hit the wall. New: no pivot is ever started with the turning-side diagonal below
     // kZzPivotNowCm, and a reactive time-out leaves no escape budget.
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 0, 88.3f, 200});
    r.room.boxes.push_back({111.7f, 0, 200, 200});
    r.x = 100; r.y = 140;  // lane 1 drives ~38 cm (front 60 -> 22), then the pocket end
    unsigned badPivots = 0;
    int lastPhase = -1;
    r.runUntil(90000, [&] {
      if (static_cast<int>(r.zig.phase()) != lastPhase) {
        lastPhase = static_cast<int>(r.zig.phase());
        if (r.zig.phase() == ZigPhase::Turn) {
          const float side = r.zig.turn().direction() > 0 ? r.sonar(0) : r.sonar(2);
          if (side < kZzPivotNowCm - 0.5f) ++badPivots;
        }
      }
      return false;
    });
    check(badPivots == 0, "v1.2: no zigzag pivot started with the turning side below 21 cm");
    check(r.zig.fallbacks() >= 2, "v1.2: the corridor is handed over more than once");
    // (Later escapes are fine: each lane that really drove forward earns its own budget.)
    check(r.zig.escapes() >= 1, "v1.2: lane 1 backs out of the pocket end first");
    check(r.zig.turnTroubles() == 0, "v1.2: no TURN_TOO_CLOSE in the corridor");
  }
  {  // v1.2: looking while backing out. A wall right beside the lane on the right (diagonal
     // ~16.6 cm) but the lane itself is short (8 cm, lane start with the front at 30 cm is
     // blocked: 30 >= 28 ok -> starts, front 22 after 8 cm). The memory then holds one bucket;
     // the escape budget (8 - 5 cm) allows no pulse -> hand-over, never a pivot right.
    Rig r;
    r.room.w = 300; r.room.h = 200;
    r.room.boxes.push_back({111.7f, 0, 300, 200});  // wall 11.7 cm right of the lane
    r.x = 100; r.y = 170;
    bool pivotRight = false;
    r.runUntil(15000, [&] {
      if (r.zig.phase() == ZigPhase::Turn && r.zig.turn().direction() < 0) pivotRight = true;
      return r.zig.phase() == ZigPhase::Shift || r.zig.phase() == ZigPhase::Fallback;
    });
    check(!pivotRight, "v1.2 short lane: never pivots toward the wall at 16.6 cm");
    check(r.zig.sideMemory(false) < kZzPivotSideCm, "v1.2 short lane: the right wall is remembered");
  }
  {  // v1.2: after a shift the floor behind the next lane start is unknown: a blocked lane
     // start there hands over at once instead of backing out blind.
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 60, 60, 200});  // after the first shift (to the right) and the
    r.x = 100; r.y = 30;                        // 180 turn, lane 2 starts... (room geometry
    // keeps lanes running; this only checks the invariant below over a whole run)
    unsigned escapesAfterShift = 0;
    ZigStep prevStep = ZigStep::LaneStart;
    uint16_t prevEsc = 0;
    r.runUntil(120000, [&] {
      if (r.zig.escapes() != prevEsc) {
        prevEsc = r.zig.escapes();
        if (prevStep == ZigStep::AfterShift) ++escapesAfterShift;
      }
      prevStep = r.zig.step();
      return r.zig.phase() == ZigPhase::Done;
    });
    check(escapesAfterShift == 0, "v1.2: no blind escape right after a shift");
  }
  {  // v1.3 NUDGE (floor log 19/11 20:58, 117.6..137.3 s): the front sonar goes silent while
     // the robot stands at a lane end. After 3 s: short bounded pivots toward the wider side,
     // never forward / reverse, at most kZzNudgeMax; the echo comes back -> lanes go on.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.step() == ZigStep::EndAssess; }), "nudge: lane ends");
    r.silentC = true;
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Recover; }), "nudge: recovery");
    const uint32_t t0 = r.now;
    uint32_t firstTurnMs = 0, turnMs = 0, pulseMs = 0, longestPulse = 0;
    bool blindMove = false, unbounded = false;
    r.runUntil(9000, [&] {
      const bool turning = r.last.motion == Motion::TurnLeft || r.last.motion == Motion::TurnRight;
      if (r.last.motion == Motion::Forward || r.last.motion == Motion::Reverse) blindMove = true;
      if (turning) {
        if (!firstTurnMs) firstTurnMs = (r.now - t0) / 1000u;
        ++turnMs; ++pulseMs;
        if (pulseMs > longestPulse) longestPulse = pulseMs;
        if (!r.zig.motionBounded()) unbounded = true;
      } else {
        pulseMs = 0;
      }
      return false;
    });
    check(r.zig.nudges() >= 1 && r.zig.nudges() <= kZzNudgeMax, "nudge: 1..4 pulses");
    check(firstTurnMs >= kZzNudgeAfterUs / 1000u - 5, "nudge: not before 3 s in recovery");
    check(longestPulse <= kZzNudgeUs / 1000u + 2, "nudge: each pulse <= 150 ms");
    check(!blindMove, "nudge: never forward or reverse while the front is silent");
    check(!unbounded, "nudge: the pulse is a bounded motion with a deadline");
    check(std::strcmp(r.zig.lastHandOver(), "NUDGE") == 0, "nudge: why=NUDGE");
    r.silentC = false;
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Lane ||
                                         r.zig.phase() == ZigPhase::Shift; }),
          "nudge: the echo is back -> zigzag goes on");
  }
  {  // v1.3: front silent between two close walls (both diagonals ~16.6 cm < 21): no nudge.
    Rig r;
    r.room.w = 200; r.room.h = 300;
    r.room.boxes.push_back({0, 0, 88.3f, 300});
    r.room.boxes.push_back({111.7f, 0, 200, 300});
    r.x = 100; r.y = 30;
    check(r.runUntil(12000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "no nudge: lane");
    r.silentC = true;
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Recover; }), "no nudge: recovery");
    bool turned = false;
    r.runUntil(10000, [&] {
      if (r.last.motion != Motion::Stop) turned = true;
      return false;
    });
    check(!turned && r.zig.nudges() == 0, "no nudge: no room on either side -> stands still");
  }
  {  // v1.3 region count: a hand-over because the robot is stuck (NO_PIVOT_ROOM) is the same
     // region when the lanes restart; only REGION_DONE explorations count.
    Rig r;
    r.room.w = 200; r.room.h = 200;
    r.room.boxes.push_back({0, 0, 87, 200});
    r.room.boxes.push_back({113, 0, 200, 200});
    r.x = 100; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Fallback; }),
          "regions: corridor -> NO_PIVOT_ROOM hand-over");
    check(r.runUntil(30000, [&] { return r.zig.phase() != ZigPhase::Fallback; }),
          "regions: lanes restart");
    check(r.zig.regions() == 1, "regions: a stuck hand-over does not count as a new region");
  }
  {  // v1.4 #1: realign 9 deg AWAY from a wall 12 cm beside the lane (diagonal ~17 cm): the
     // small turn back toward the wall needs ~13 cm, not 21 -> the lane goes on (v1.2 handed
     // over to the reactive mode here).
    for (int side = 0; side < 2; ++side) {
      Rig r;
      r.room.w = 300; r.room.h = 400;
      if (side == 0) r.room.boxes.push_back({0, 0, 88, 400});
      else r.room.boxes.push_back({112, 0, 300, 400});
      r.x = 100; r.y = 30;
      check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "v1.4 realign: lane");
      r.runUntil(1500, [] { return false; });
      r.yaw += side == 0 ? -9.0f : 9.0f;
      check(r.runUntil(4000, [&] { return r.zig.realigns() == 1 && r.zig.phase() == ZigPhase::Lane; }),
            "v1.4 realign beside a wall: back on the lane");
      check(r.zig.fallbacks() == 0, "v1.4 realign beside a wall: no hand-over");
    }
    check(pivotRoomCm(9.0f) <= 13.5f && pivotRoomCm(90.0f) == kZzPivotNowCm &&
          pivotRoomCm(180.0f) == kZzPivotNowCm && pivotRoomCm(20.0f) < kZzPivotNowCm,
          "v1.4 pivotRoomCm grows with the angle, 21 cm from ~23 deg");
  }
  {  // v1.4 #2: a pivot stopped TURN_TOO_CLOSE is followed by a reverse only after the motors
     // stood still (>= 150 ms): no wheel reversal at full voltage.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.room.posts.push_back({168, 262, 4});  // ahead-right of the lane end: the right turn hits it
    r.x = 150; r.y = 30;
    Motion prev = Motion::Stop, moving = Motion::Stop;
    uint32_t stopMs = 0, worstGap = 100000;
    unsigned switches = 0;
    r.runUntil(60000, [&] {
      const Motion m = r.last.motion;
      if (m != Motion::Stop) {
        if (moving != Motion::Stop && m != moving) {
          ++switches;
          const uint32_t gap = prev == Motion::Stop ? r.now / 1000u - stopMs : 0;
          if (gap < worstGap) worstGap = gap;
        }
        moving = m;
      } else if (prev != Motion::Stop) {
        stopMs = r.now / 1000u;
      }
      prev = m;
      return false;
    });
    check(switches > 0 && worstGap >= 150, "v1.4: every change of motion waits >= 150 ms stopped");
  }
  {  // v1.4 #3: hold() (after a BROWNOUT reset): never moves, the IR fault still latches.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.zig.hold("BROWNOUT");
    bool moved = false;
    r.runUntil(15000, [&] { if (r.last.motion != Motion::Stop) moved = true; return false; });
    check(!moved && r.zig.phase() == ZigPhase::Done, "v1.4 hold: stays stopped (DONE)");
    check(std::strcmp(r.zig.lastHandOver(), "BROWNOUT") == 0, "v1.4 hold: why=BROWNOUT");
    r.ir = true;
    r.tick();
    check(r.zig.phase() == ZigPhase::FaultHeld, "v1.4 hold: IR fault still latches");
  }
  {  // v1.4 #6: two stalls, then the robot moves freely (lanes that end on a forced side stop,
     // never at the wall ahead): 50 cm of front progress restarts the count, so a third stall
     // later does not end the run.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    r.blockY = 250;
    check(r.runUntil(20000, [&] { return r.zig.stalls() == 2; }), "v1.4 stall reset: two stalls");
    r.blockY = 1e9f;
    r.runUntil(40000, [&] {  // lanes end by a side reading (front still > 22 cm: no old reset)
      r.overrideR = (r.zig.phase() == ZigPhase::Lane && r.sonar(1) <= 30.0f) ? 10.0f : -1.0f;
      return false;
    });
    r.overrideR = -1;
    check(r.zig.phase() != ZigPhase::Done, "v1.4 stall reset: still running");
    check(r.runUntil(60000, [&] {
      if (r.zig.phase() == ZigPhase::Lane && std::fabs(angleDiffDeg(r.zig.laneHeadingDeg(), 0)) < 5 &&
          r.y >= 245.0f && r.blockY > 1e8f)
        r.blockY = r.y + 1.0f;
      return r.zig.stalls() == 3;
    }), "v1.4 stall reset: a third stall later");
    check(r.zig.phase() != ZigPhase::Done, "v1.4 stall reset: the third stall is not DONE");
  }
  {  // v1.4 #7: a SHORT box beside the end of lane 1 on the far side is not "the edge of the
     // room" (a long wall is: see the v4 edge test) -> no EDGE_DONE.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.room.boxes.push_back({120, 252, 138, 266});  // 14 cm long, 12 cm left of the lane
    r.x = 150; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.step() == ZigStep::ShiftAssess ||
                                         r.zig.phase() == ZigPhase::Done; }), "v1.4 edge: lane 1 ends");
    check(!r.zig.startedAtEdge(), "v1.4 edge: a short box is not the edge of the room");
  }
  {  // v1.4 #8: SIDE_CLOSING also ends a sideways shift.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Shift; }), "v1.4 shift: shift");
    const uint16_t before = r.zig.closingStops();
    r.overrideL = 25.0f;
    r.overrideR = 25.0f;
    r.runUntil(140, [] { return false; });
    r.overrideL = 15.0f;
    r.overrideR = 15.0f;
    check(r.runUntil(400, [&] { return r.zig.phase() != ZigPhase::Shift; }), "v1.4 shift: ends early");
    check(r.zig.closingStops() == before + 1 && std::strcmp(r.zig.lastHandOver(), "SIDE_CLOSING") == 0,
          "v1.4 shift: by SIDE_CLOSING");
  }
  {  // v1.4 #9: a correction pulse the other way (after an overshoot) needs room on that side.
    Rig r;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.phase() == ZigPhase::Turn &&
                                         r.zig.step() == ZigStep::ShiftAssess; }), "v1.4 corr: sweep turn");
    check(r.runUntil(5000, [&] { return r.zig.turn().state() == TurnState::Settling; }),
          "v1.4 corr: main pulse done");
    r.yaw -= 12.0f;        // overshoot to the right: the correction would turn LEFT
    r.overrideL = 12.0f;   // ...but the left diagonal reads 12 cm (needs ~15 for 12 deg)
    bool turnedLeft = false;
    r.runUntil(3000, [&] { if (r.last.motion == Motion::TurnLeft) turnedLeft = true; return false; });
    check(!turnedLeft, "v1.4 corr: no correction pulse toward a side without room");
  }
  {  // v1.4 #5: NUDGE in the reactive mode too (no MPU -> reactive only), front sonar silent.
    Rig r;
    r.imu = ImuStatus::Missing;
    r.room.w = 300; r.room.h = 300;
    r.x = 150; r.y = 30;
    check(r.runUntil(12000, [&] { return r.last.motion == Motion::Forward; }), "v1.4 reactive: drives");
    r.silentC = true;
    check(r.runUntil(1000, [&] { return r.drive.phase() == DrivePhase::Recovering; }),
          "v1.4 reactive: sensor recovery");
    bool blind = false;
    r.runUntil(9000, [&] {
      if (r.last.motion == Motion::Forward || r.last.motion == Motion::Reverse) blind = true;
      return false;
    });
    check(r.drive.nudges() >= 1 && r.drive.nudges() <= kNudgeMax, "v1.4 reactive: NUDGE pulses");
    check(!blind, "v1.4 reactive: never forward / reverse while the front is silent");
    r.silentC = false;
    check(r.runUntil(10000, [&] { return r.last.motion == Motion::Forward; }),
          "v1.4 reactive: drives on when the echo is back");
  }
  std::puts("PASS: zigzag v1.4 (small turns, brake before reverse, hold, stall reset, edge wall,"
            " shift closing, correction room, reactive NUDGE)");
  std::puts("PASS: zigzag v1.3 (NUDGE with a silent sonar, regions only after REGION_DONE)");
  std::puts("PASS: zigzag v1.2 (look while backing out, pivot needs 21 cm now, escape budget)");
  std::puts("PASS: zigzag v1.1 (SIDE_CLOSING, side memory while driving below a 40 cm front)");
  std::puts("PASS: zigzag v1.0 (NO_MOTION: back off and retry, DONE after 3; run time limit)");
  {  // 2026-11-29 – floor edge across the lane (sonars see nothing): back off, lane end, shift.
    Rig r;
    r.room.w = 200; r.room.h = 300;
    r.safetyLayer = true;
    r.cliffY = 150;
    r.x = 100; r.y = 30;
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane 1 starts");
    check(r.runUntil(8000, [&] { return r.guard.recovering(); }), "IR edge starts a back-off");
    check(r.runUntil(2000, [&] { return r.zig.cliffs() == 1; }), "planner told after the back-off");
    check(!r.guard.fault(), "an edge is not a held stop");
    check(r.y <= 150.0f - 9.0f && r.y >= 150.0f - 13.0f, "backed off ~10 cm behind the edge");
    check(r.maxY < 150.5f, "the IR never went more than a few mm past the edge (no coast here)");
    check(r.zig.step() == ZigStep::EndAssess, "the edge ends the lane like a wall");
    check(r.runUntil(15000, [&] { return r.zig.lanes() == 2 && r.zig.phase() == ZigPhase::Lane; }),
          "pivot, shift and lane 2 back the other way");
    check(r.zig.fallbacks() == 0 && !r.guard.fault(), "no hand-over, no held stop");
    check(r.maxY < 150.5f, "never drove over the edge");
  }
  {  // 2026-11-29 – floor edge in the sweep direction: the shift ends there (far wall); the next
     // lane end sweeps back instead of shifting toward the invisible edge again.
    Rig r;
    r.room.w = 300; r.room.h = 200;
    r.safetyLayer = true;
    r.cliffX = 112;
    r.x = 100; r.y = 30;
    check(r.runUntil(20000, [&] { return r.zig.cliffs() == 1; }), "shift reaches the edge");
    check(r.runUntil(15000, [&] { return r.zig.lanes() == 2 && r.zig.phase() == ZigPhase::Lane; }),
          "lane 2 starts after the edge ended the shift");
    check(r.zig.farWall(), "the edge counts as the far wall");
    check(r.runUntil(20000, [&] { return r.zig.lanes() == 3 && r.zig.phase() == ZigPhase::Lane; }),
          "lane 3 starts");
    check(r.zig.cliffs() == 1 && r.zig.flips() >= 1, "swept back: no second run at the edge");
    check(r.maxX < 112.5f && !r.guard.fault(), "never over the edge, no held stop");
  }
  {  // 2026-11-29 – edge right after the pivot at a lane start (no straight floor behind): held.
    Rig r;
    r.room.w = 200; r.room.h = 300;
    r.safetyLayer = true;
    r.cliffY = 30.0f + 34.0f * 0.1f;  // 3.4 cm ahead: reached after 0.1 s forward
    r.x = 100; r.y = 30;
    check(r.runUntil(8000, [&] { return r.guard.fault(); }), "edge without known floor behind");
    check(r.guard.faultWhy() == IrFaultWhy::ShortPath, "held: SHORT_PATH");
    const float y = r.y;
    r.runUntil(3000, [] { return false; });
    check(r.y == y, "held stop: the robot does not move again");
  }
  std::puts("PASS: zigzag floor edge (back-off then lane end / far wall, sweep back, SHORT_PATH held)");
  {  // 2026-11-29 phone control – pause mid-lane, resume: same lane goes on, paused time
     // is not run time.
    Rig r;
    r.room.w = 200; r.room.h = 400;
    check(r.runUntil(8000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane 1 starts");
    r.runUntil(1000, [] { return false; });
    const float y0 = r.y;
    const uint32_t run0 = r.zig.runUs();
    r.zig.pause(r.now);
    r.paused = true;
    r.runUntil(3000, [] { return false; });
    check(r.y == y0 && r.zig.runUs() == run0, "paused: no motion, run clock stopped");
    r.paused = false;
    r.zig.resume(r.now);
    check(r.zig.phase() == ZigPhase::Settle && r.zig.step() == ZigStep::LaneStart,
          "resume: settle, then the lane start re-checks");
    check(r.runUntil(2000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "lane goes on");
    check(r.zig.lanes() == 1 && r.zig.fallbacks() == 0, "same lane, no hand-over");
    check(r.zig.runUs() < run0 + 2100000u, "run clock did not count the pause");
  }
  {  // pause during a pivot: the turn is aborted and redone after resume.
    Rig r;
    r.room.w = 200; r.room.h = 120;
    check(r.runUntil(15000, [&] { return r.zig.phase() == ZigPhase::Turn; }), "a turn starts");
    r.runUntil(300, [] { return false; });
    r.zig.pause(r.now);
    r.paused = true;
    r.runUntil(1000, [] { return false; });
    check(!r.zig.turn().active(), "pause aborts the turn");
    r.paused = false;
    r.zig.resume(r.now);
    check(r.runUntil(15000, [&] { return r.zig.lanes() == 2 && r.zig.phase() == ZigPhase::Lane; }),
          "turn redone, shift and lane 2 follow");
    check(r.zig.fallbacks() == 0, "no hand-over after the pause");
  }
  {  // restart (Run from the phone): new zigzag on the current heading, also out of DONE.
    Rig r;
    r.room.w = 300; r.room.h = 400;
    r.zig.setMaxRunUs(9000000u);
    check(r.runUntil(12000, [&] { return r.zig.phase() == ZigPhase::Done; }), "time limit reached");
    r.yaw = 37.0f;  // moved / turned by hand meanwhile
    check(r.zig.restart(r.now, r.yaw, ImuStatus::Ready), "run accepted after TIME_LIMIT");
    check(r.zig.runUs() == 0 && std::fabs(r.zig.laneHeadingDeg() - 37.0f) < 0.01f,
          "run clock restarted, lane heading = where the robot faces now");
    check(r.runUntil(3000, [&] { return r.zig.phase() == ZigPhase::Lane; }), "drives a new lane");
    check(r.zig.lanes() == 1, "lane count starts again");
    Rig b;
    b.zig.hold("BROWNOUT");
    check(!b.zig.restart(b.now, 0, ImuStatus::Ready) && b.zig.phase() == ZigPhase::Done,
          "no run from the phone after a BROWNOUT hold (power cycle needed)");
    Rig f;
    f.ir = true;
    f.runUntil(100, [] { return false; });
    check(!f.zig.restart(f.now, 0, ImuStatus::Ready), "no run while FAULT_HELD");
    Rig n;
    n.runUntil(6000, [&] { return n.zig.phase() == ZigPhase::Lane; });
    check(n.zig.restart(n.now, n.yaw, ImuStatus::Lost) && n.zig.phase() == ZigPhase::ReactiveOnly,
          "run without a usable MPU: reactive mode");
  }
  std::puts("PASS: zigzag phone control (pause/resume keeps the lane, pause in a turn, run clock, "
            "restart from DONE, refused after BROWNOUT / FAULT_HELD)");
  std::puts("PASS: zigzag v4/v5 (side memory through realign, MPU recalibration wait, 8 deg"
            " realign, DONE after 2nd flip / edge start, IR in DONE, front stop, half-turn side"
            " and retry, far wall without pivot)");
}
