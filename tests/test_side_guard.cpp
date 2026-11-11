#include "boot_drive.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <vector>
using namespace robot;
int failures = 0;
void expect(bool ok, const char* message) {
  if (!ok && failures++ < 40) std::fprintf(stderr, "FAIL: %s\n", message);
}
void require(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "SETUP FAIL: %s\n", message); std::exit(1); }
}
struct Seg { Motion motion; uint32_t startUs; uint32_t endUs; DrivePhase phase; };
// Round-robin sonar stream (one channel per 65 ms), controller ticked every 1 ms.
// `world` may change the simulated distances from the motion that was just commanded.
struct Robot {
  RangeBank bank{true};
  BootDrive drive;
  uint32_t now, nextSample;
  uint8_t channel = 0;
  std::array<float, 3> cm{{50, 50, 50}};
  Decision last{Motion::Stop, StopReason::None};
  Motion previous = Motion::Stop;
  bool ir = false;
  std::vector<Seg> segs;
  std::function<void(Robot&)> world;
  explicit Robot(bool enableReverse = true, uint32_t origin = 0)
      : drive(bank, enableReverse), now(origin), nextSample(origin) {
    drive.begin(now);
    run(5001000u);
    require(last.motion == Motion::Forward, "clear startup");
  }
  void step() {
    if (static_cast<int32_t>(now - nextSample) >= 0) {
      bank.record(channel, {RangeKind::Valid, cm[channel], now}, now);
      channel = static_cast<uint8_t>((channel + 1) % 3);
      nextSample = now + 65000u;
    }
    last = drive.tick(ir, now);
    if (world) world(*this);
    if (last.motion != previous) {
      if (previous != Motion::Stop) segs.back().endUs = now;
      if (last.motion != Motion::Stop) segs.push_back({last.motion, now, now, drive.phase()});
      previous = last.motion;
    }
    now += 1000u;
  }
  void run(uint32_t us) { for (uint32_t n = 0; n < us / 1000u; ++n) step(); }
  bool until(Motion motion, uint32_t us) {
    for (uint32_t n = 0; n < us / 1000u; ++n) { step(); if (last.motion == motion) return true; }
    return false;
  }
  void bring(Motion motion) {
    if (motion == Motion::TurnLeft) cm = {{50, 20, 20}};
    if (motion == Motion::TurnRight) cm = {{20, 20, 50}};
    if (motion == Motion::Reverse) cm = {{50, 10, 50}};
    if (motion != Motion::Forward) require(until(motion, 3000000u), "movement before side obstacle");
  }
  std::vector<Seg> escapes() const {
    std::vector<Seg> out;
    for (const auto& s : segs) if (s.phase == DrivePhase::SideBlocked) out.push_back(s);
    return out;
  }
};
int main() {
  // 1-2. Every movement is stopped by a side <= 15 cm, brakes for the full settle interval, and
  //      inside the lock only escape segments (pivot AWAY from the blocked side, or backup) move.
  for (Motion motion : {Motion::Forward, Motion::TurnLeft, Motion::TurnRight, Motion::Reverse}) {
    for (uint8_t side : {0, 2}) {
      for (float v : {3.0f, 15.0f}) {
        Robot r;
        r.bring(motion);
        r.cm[side] = v;
        const auto t0 = r.now;
        bool stopped = false;
        for (unsigned n = 0; n < 250 && !stopped; ++n) { r.step(); stopped = r.last.motion == Motion::Stop; }
        expect(stopped && r.now - t0 <= 250000u, "side <=15 stops every movement within one sweep");
        if (!stopped) continue;
        const auto stopAt = r.now;
        while (r.now - stopAt < kSettleUs - 10000u) {
          r.step();
          expect(r.last.motion == Motion::Stop, "stays stopped for the whole brake interval");
        }
        const Motion away = side == 0 ? Motion::TurnRight : Motion::TurnLeft;
        unsigned backups = 0;
        for (unsigned n = 0; n < 4000; ++n) {
          r.step();
          if (r.last.motion == Motion::Stop) continue;
          expect(r.drive.phase() == DrivePhase::SideBlocked, "inside the lock only escape segments move");
          expect(r.last.motion == away || r.last.motion == Motion::Reverse,
                 "escape never pivots toward the blocked side and never drives forward");
        }
        for (const auto& s : r.escapes()) {
          backups += s.motion == Motion::Reverse;
          expect(s.startUs - stopAt >= kSettleUs - 10000u, "no escape before the brake interval ends");
        }
        expect(backups <= kMaxReverseSegments, "escape backups respect the shared reverse budget");
        expect(!r.escapes().empty(), "the robot does try to get out (no standing still)");
      }
    }
  }
  // 3. Which escape is chosen first.
  struct Case { std::array<float, 3> cm; bool reverse; Motion first; const char* why; };
  const Case cases[] = {
      {{{50, 50, 12}}, true, Motion::TurnLeft, "right blocked, left open: pivot left (away)"},
      {{{12, 50, 50}}, true, Motion::TurnRight, "left blocked, right open: pivot right (away)"},
      {{{12, 50, 12}}, true, Motion::Reverse, "both sides blocked: only backing up is possible"},
      {{{20, 50, 12}}, true, Motion::Reverse, "other side has no room to pivot: back up"},
      {{{50, 15, 12}}, true, Motion::Reverse, "front too close to pivot: back up"},
      {{{50, 50, 12}}, false, Motion::TurnLeft, "reverse disabled: pivot away still works"},
  };
  for (const auto& c : cases) {
    Robot r(c.reverse);
    r.cm = c.cm;
    expect(r.until(Motion::Stop, 1000000u), "side lock stops the robot");
    bool seen = false;
    for (unsigned n = 0; n < 3000 && !seen; ++n) {
      r.step();
      if (r.last.motion == Motion::Stop) continue;
      seen = true;
      expect(r.last.motion == c.first && r.drive.phase() == DrivePhase::SideBlocked, c.why);
    }
    expect(seen, "an escape segment is started");
  }
  // 4. Reverse disabled and no pivot possible: nothing safe to do, so it holds - and resumes by itself.
  {
    Robot r(false);
    r.cm = {{12, 50, 12}};
    r.run(6000000u);
    expect(r.last.motion == Motion::Stop && r.escapes().empty(), "no safe motion exists: hold, no blind motion");
    expect(r.last.reason == StopReason::SideBlocked, "hold reason is visible");
    r.cm.fill(50);
    expect(r.until(Motion::Forward, 4000000u), "resumes by itself once the sides are clear");
  }
  // 5. Dynamics: a pivot away makes the right distance grow; the robot leaves the lock and drives on.
  {
    Robot r;
    r.world = [](Robot& x) {
      if (x.last.motion == Motion::TurnLeft) x.cm[2] += 0.03f;
      else if (x.last.motion == Motion::Reverse) x.cm[2] += 0.015f;
    };
    r.cm[2] = 12;
    expect(r.until(Motion::Stop, 1000000u), "dynamics: lock stops the robot");
    expect(r.until(Motion::Forward, 6000000u), "dynamics: robot leaves the side lock and drives on by itself");
    expect(r.cm[2] > kSideReleaseCm, "dynamics: it really moved away from the obstacle");
    const auto e = r.escapes();
    expect(!e.empty() && e[0].motion == Motion::TurnLeft && e[0].endUs - e[0].startUs <= 450000u,
           "dynamics: one short pivot away was enough");
  }
  // 6. Worsening: if the pivot swings the obstacle closer, it aborts early and backs up next.
  {
    Robot r;
    r.world = [](Robot& x) {
      if (x.last.motion == Motion::TurnLeft) x.cm[2] -= 0.03f;
      else if (x.last.motion == Motion::Reverse) x.cm[2] += 0.02f;
    };
    r.cm[2] = 12;
    expect(r.until(Motion::Stop, 1000000u), "worsening: lock stops the robot");
    r.run(3000000u);
    const auto e = r.escapes();
    expect(e.size() >= 2 && e[0].motion == Motion::TurnLeft && e[0].endUs - e[0].startUs <= 400000u,
           "worsening: a pivot that makes it worse is aborted early");
    expect(e.size() >= 2 && e[1].motion == Motion::Reverse, "worsening: the next try is a backup");
  }
  // 7. Both sides blocked, nothing changes: blind backups are rate limited, never exhausted for good.
  {
    Robot r;
    r.cm = {{12, 50, 12}};
    r.run(12000000u);
    const auto e = r.escapes();
    expect(e.size() >= 3, "backup budget returns with time, so the robot keeps trying");
    for (const auto& s : e) expect(s.motion == Motion::Reverse, "both blocked: only backups");
    if (e.size() >= 3)
      expect(e[2].startUs - e[1].startUs >= kReverseRefillUs - 1000u, "blind backups are rate limited");
  }
  // 7b. v5.2 (dead-end floor log): left locked at 14 cm, the open right side reads only 23 cm
  //     (21..30). An escape pivot AWAY (right) is allowed from 21 cm, so the robot keeps moving
  //     instead of standing for the 5 s reverse refill once its two backups are used.
  {
    Robot r;
    r.cm = {{14, 40, 23}};
    r.run(6000000u);
    const auto e = r.escapes();
    unsigned right = 0, left = 0;
    uint32_t longestIdle = 0;
    for (size_t i = 0; i < e.size(); ++i) {
      right += e[i].motion == Motion::TurnRight;
      left += e[i].motion == Motion::TurnLeft;
      if (i > 0) longestIdle = std::max(longestIdle, e[i].startUs - e[i - 1].endUs);
    }
    expect(right >= 1, "open side 23 cm: escape pivots away from the blocked side");
    expect(left == 0, "never pivots toward the blocked side");
    expect(e.size() >= 4 && longestIdle < 3000000u,
           "no 5 s stand-still while the open side has 21..30 cm");
  }
  // 7c. The open side below 21 cm still allows no pivot (only rate-limited backups).
  {
    Robot r;
    r.cm = {{14, 40, 19}};
    r.run(6000000u);
    for (const auto& s : r.escapes())
      expect(s.motion == Motion::Reverse, "open side < 21 cm: no escape pivot");
  }
  // 8. IR priority during an escape: stop at once, latch stays after LOW.
  {
    Robot r;
    r.cm[2] = 12;
    require(r.until(Motion::Stop, 1000000u), "ir: lock");
    bool moving = false;
    for (unsigned n = 0; n < 3000 && !moving; ++n) { r.step(); moving = r.last.motion != Motion::Stop; }
    require(moving, "ir: escape in progress");
    r.ir = true;
    r.step();
    expect(r.last.motion == Motion::Stop && r.last.reason == StopReason::NoFloorOrIrSignalLost,
           "IR stops an escape segment at once");
    r.ir = false;
    r.cm.fill(50);
    r.run(4000000u);
    expect(r.last.motion == Motion::Stop && r.drive.phase() == DrivePhase::FaultHeld,
           "clear sides cannot erase the IR latch");
  }
  // 9. Sensor fault during an escape: stop, recover, the lock persists, never forward while blocked.
  {
    Robot r;
    r.cm[2] = 12;
    require(r.until(Motion::Stop, 1000000u), "fault: lock");
    bool moving = false;
    for (unsigned n = 0; n < 3000 && !moving; ++n) { r.step(); moving = r.last.motion != Motion::Stop; }
    require(moving, "fault: escape in progress");
    r.bank.record(0, {RangeKind::NoRise, 0, r.now}, r.now);
    r.step();
    expect(r.last.motion == Motion::Stop && r.last.reason == StopReason::RangeRecovering,
           "sensor fault stops an escape segment");
    const auto before = r.segs.size();
    r.run(5000000u);
    for (size_t i = before; i < r.segs.size(); ++i)
      expect(r.segs[i].motion != Motion::Forward, "recovery cannot erase the side lock");
    r.cm.fill(50);
    expect(r.until(Motion::Forward, 8000000u), "after the sides clear the robot drives on");
  }
  // 10. Hysteresis: release only when both sides are > 18 cm, then it resumes normally.
  for (float v : {15.1f, 17.9f, 18.0f}) {
    Robot r;
    r.cm[2] = 15;
    r.run(1000000u);
    r.cm[2] = v;
    const auto before = r.segs.size();
    r.run(2500000u);
    for (size_t i = before; i < r.segs.size(); ++i)
      expect(r.segs[i].motion != Motion::Forward, "between 15 and 18 cm the lock is kept");
    r.cm[2] = 18.1f;
    expect(r.until(Motion::Forward, 8000000u), "just above 18 cm the lock releases and driving resumes");
  }
  // 11. A pre-settle clear echo cannot release the lock early.
  {
    Robot r;
    r.bring(Motion::Reverse);
    r.cm[0] = 3;
    require(r.until(Motion::Stop, 1000000u), "early release: lock");
    const auto stopAt = r.now;
    r.cm.fill(50);
    while (r.now - stopAt < kSettleUs - 2000u) {
      r.step();
      expect(r.last.motion == Motion::Stop, "clear echoes during the brake interval cannot restart motion");
    }
    r.run(4000000u);
    expect(r.until(Motion::Forward, 4000000u) || r.last.motion == Motion::Forward,
           "after release the robot resumes normal operation");
  }
  // 12. Front emergency latch (reverse disabled) is not erased by a side lock or by clearing.
  {
    Robot r(false);
    r.cm[0] = 3;
    r.run(300000u);
    r.cm[1] = 10;
    r.run(400000u);
    expect(r.last.reason == StopReason::FrontTooClose, "front emergency latches during a side lock");
    r.cm.fill(50);
    r.run(2000000u);
    expect(r.last.reason == StopReason::FrontTooClose, "clearing cannot erase the front emergency");
  }
  // 13. micros() rollover, and a lock that lasts longer than 35 minutes.
  {
    Robot r(true, 0xffffffffu - 5360000u);
    r.cm[2] = 3;
    r.run(3000000u);
    r.cm.fill(50);
    expect(r.until(Motion::Forward, 8000000u), "side escape survives micros rollover");
    Robot longWait;
    longWait.cm = {{3, 50, 50}};
    const auto before = longWait.segs.size();  // the start-up forward segment is not inside the lock
    longWait.run(0x80000000u + 300000u);
    for (size_t i = before; i < longWait.segs.size(); ++i)
      expect(longWait.segs[i].motion != Motion::Forward, "never forward inside the lock");
    longWait.cm.fill(50);
    expect(longWait.until(Motion::Forward, 8000000u), "release works after more than 35 minutes locked");
  }
  if (failures) { std::fprintf(stderr, "%d side guard failures\n", failures); return 1; }
  std::puts("PASS: side lock escape (pivot away / backup), brake, abort, rate limit, IR/fault priority, rollover");
}