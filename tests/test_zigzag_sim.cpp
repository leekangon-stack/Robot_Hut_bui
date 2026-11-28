// 2D simulation of the vacuum robot for the zigzag planner (and, as a baseline, the reactive
// BootDrive). The REAL planner code runs against a simulated room:
//   * robot (default = the real CV05 chassis, measured 2026-11-07): rectangle 40 x 30 cm with
//     chamfered corners, front bumper wings to +-17 cm, wheel track 21 cm, pivot point (wheel
//     axle) 26 cm behind the front edge -> the front corners sweep a ~28 cm radius when turning
//     in place. (A round 26 cm robot is kept as a comparison case.)
//     Forward 30 cm/s (ASSUMED, not measured yet), veers right 1 deg/s when driving straight
//     (measured), pivot 35..80 deg/s per turn (measured spread), coast ~0.045 s x rate
//   * sonars on the bumper: front at the bumper centre facing 0 deg, left/right on the bumper
//     wings facing +-45 deg (or +-90), 24 deg cone, 3 channels every 65 ms, +-0.7 cm noise,
//     clipped at 200 cm, fed through the real RangeBank
//   * gyro: scale error and bias drift (deg/s), fed to the planner as yaw / rate
//   * coverage: 2 cm grid, cleaning width 24 cm at the wheel axle (ASSUMED: no brush fitted yet)
//   * collisions: every point of the body outline, including while pivoting, must stay 0
// Set ZZ_SIM_PPM=1 to also write the coverage maps as .ppm images.
#include "boot_drive.hpp"
#include "range_bank.hpp"
#include "yaw_tracker.hpp"
#include "zigzag.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>
using namespace robot;

static void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

namespace {
constexpr float kPi = 3.14159265f;
float rad(float d) { return d * kPi / 180.0f; }

struct Rect { float x0, y0, x1, y1; };
struct Circle { float x, y, r; };

struct World {
  float w = 300, h = 250;
  std::vector<Rect> rects;
  std::vector<Circle> circles;
  // 2026-11-29: floor holes (stair opening, step down). Not solid: the sonars and the body
  // outline pass over them; only the floor IR (front edge centre) sees them.
  std::vector<Rect> holes;
  bool hole(float x, float y) const {
    for (const auto& r : holes)
      if (x > r.x0 && x < r.x1 && y > r.y0 && y < r.y1) return true;
    return false;
  }
  // Distance from point to nearest solid (walls included); negative/0 = inside.
  float clearance(float x, float y) const {
    float d = std::min(std::min(x, w - x), std::min(y, h - y));
    for (const auto& r : rects) {
      const float dx = std::max(std::max(r.x0 - x, 0.0f), x - r.x1);
      const float dy = std::max(std::max(r.y0 - y, 0.0f), y - r.y1);
      const bool inside = x > r.x0 && x < r.x1 && y > r.y0 && y < r.y1;
      d = std::min(d, inside ? 0.0f : std::sqrt(dx * dx + dy * dy));
    }
    for (const auto& c : circles) d = std::min(d, std::hypot(x - c.x, y - c.y) - c.r);
    return d;
  }
  // Ray march (2 mm accuracy is plenty for a sonar model).
  float ray(float x, float y, float deg, float maxCm) const {
    const float dx = std::cos(rad(deg)), dy = std::sin(rad(deg));
    float t = 0;
    while (t < maxCm) {
      const float c = clearance(x + dx * t, y + dy * t);
      if (c <= 0.2f) return t;
      t += std::max(c, 0.2f);
    }
    return maxCm;
  }
};

struct Config {
  const char* name = "";
  World world;
  float x = 40, y = 40, heading = 90;   // start pose (deg, 0 = +x, CCW positive)
  float sideMountDeg = 45;
  bool rectBody = true;                 // real chassis; false = round 26 cm robot
  float gyroScale = 1.01f;              // measured yaw = true * scale + bias * t
  float gyroBiasDps = 0.02f;
  float veerDps = -1.0f;                // true heading change while driving forward
  bool zigzag = true;
  uint32_t imuLostAtUs = 0;             // 0 = never
  uint32_t calReadyAtUs = 0;            // MPU still (re)calibrating until then (0 = ready)
  uint32_t dropoutEveryMs = 0;          // sonar echo lost (NO_RISE) once per period
  uint32_t irFaultAtMs = 0;             // 0 = never
  uint32_t seconds = 600;
  unsigned seed = 1;
};

struct Result {
  float coverage = 0;
  float cov2 = 0, cov4 = 0;
  unsigned bumpsForward = 0, bumpsReverse = 0, bumpsTurn = 0, bumpsTurnFallback = 0;
  unsigned movedWhileNotReady = 0, movedAfterIr = 0, unboundedBlindMs = 0;
  unsigned movedWhileCalibrating = 0, movedWhenDone = 0;
  uint32_t doneAtMs = 0;                // 0 = never reached DONE
  float distance = 0;
  uint32_t longestStillMs = 0;
  uint16_t lanes = 0, fallbacks = 0, realigns = 0, flips = 0, stalls = 0;
  // v1.4: a different motion started less than 50 ms after the last one (a wheel switched
  // direction without braking: current peak) - zigzag phases / reactive mode.
  unsigned hardSwitchesZz = 0, hardSwitchesReactive = 0;
  unsigned escapeOffTrack = 0;  // v1.4: escape reverse > 20 deg off the last forward heading
  // 2026-11-29 floor holes: ms with a wheel contact point over a hole (must be 0), finished
  // back-offs, and the held IR stop (why) if any.
  unsigned wheelOverHoleMs = 0;
  uint16_t cliffs = 0;
  bool irHeld = false;
  IrFaultWhy irWhy = IrFaultWhy::None;
  std::string lastHandOver;
};

unsigned rng = 1;
float frand(float a, float b) {
  rng = rng * 1103515245u + 12345u;
  return a + (b - a) * static_cast<float>((rng >> 8) & 0xffff) / 65535.0f;
}

struct Pt { float x, y; };  // robot frame: x forward from the wheel axle, y to the left
std::vector<Pt> outline(bool rect) {
  std::vector<Pt> poly;
  if (rect) {
    poly = {{26, 10}, {20, 17}, {18, 15}, {-11, 15}, {-14, 12}, {-14, -12}, {-11, -15},
            {18, -15}, {20, -17}, {26, -10}};
  } else {
    for (int i = 0; i < 24; ++i) poly.push_back({13 * std::cos(rad(15.0f * i)), 13 * std::sin(rad(15.0f * i))});
  }
  std::vector<Pt> pts;  // outline sampled every <= 1.5 cm
  for (size_t i = 0; i < poly.size(); ++i) {
    const Pt a = poly[i], b = poly[(i + 1) % poly.size()];
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 1.5f)));
    for (int k = 0; k < n; ++k) pts.push_back({a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n});
  }
  return pts;
}
bool hits(const World& w, const std::vector<Pt>& body, float maxR, float x, float y, float th) {
  if (w.clearance(x, y) > maxR + 0.5f) return false;
  const float c = std::cos(rad(th)), s = std::sin(rad(th));
  for (const auto& p : body)
    if (w.clearance(x + p.x * c - p.y * s, y + p.x * s + p.y * c) <= 0.0f) return true;
  return false;
}

Result run(const Config& cfg, const char* ppm = nullptr, bool trace = false) {
  rng = cfg.seed;
  const World& w = cfg.world;
  constexpr float kClean = 12.0f, kCell = 2.0f;
  const float R = cfg.rectBody ? 15.0f : 13.0f;  // half width (coverage reach at side walls)
  const std::vector<Pt> body = outline(cfg.rectBody);
  float maxR = 0;
  for (const auto& p : body) maxR = std::max(maxR, std::hypot(p.x, p.y));
  // Sonar mounts (robot frame) and directions.
  const Pt mountPos[3] = {cfg.rectBody ? Pt{23, 13.5f} : Pt{13 * std::cos(rad(cfg.sideMountDeg)), 13 * std::sin(rad(cfg.sideMountDeg))},
                          cfg.rectBody ? Pt{26, 0} : Pt{13, 0},
                          cfg.rectBody ? Pt{23, -13.5f} : Pt{13 * std::cos(rad(cfg.sideMountDeg)), -13 * std::sin(rad(cfg.sideMountDeg))}};
  const int gw = static_cast<int>(w.w / kCell), gh = static_cast<int>(w.h / kCell);
  std::vector<uint8_t> grid(static_cast<size_t>(gw * gh), 0);  // 0 free,1 covered,2 solid,3 path
  for (int j = 0; j < gh; ++j)
    for (int i = 0; i < gw; ++i)
      if (w.clearance((i + 0.5f) * kCell, (j + 0.5f) * kCell) <= 0 ||
          w.hole((i + 0.5f) * kCell, (j + 0.5f) * kCell))
        grid[j * gw + i] = 2;  // a hole is no floor to clean either

  RangeBank bank{true};
  BootDrive drive{bank};
  ZigzagDrive zig{bank, drive};
  uint32_t now = 0;
  drive.begin(now);
  zig.begin(now);
  // The real safety interlock (IR part) between planner and wheels, as in SafetyRuntime.
  SafetyInterlock guard;
  Motion applied = Motion::Stop;

  float x = cfg.x, y = cfg.y, th = cfg.heading;  // true pose
  float v = 0, omega = 0, turnRate = 60;
  Motion last = Motion::Stop;
  float trueTurned = 0;                           // integral of true omega (for gyro model)
  Result res;
  bool touching = false;
  uint32_t stillSince = 0;
  float px = x, py = y;
  const float h0True = th;

  Motion lastMoving = Motion::Stop;
  uint32_t stoppedSinceMs = 0;
  float lastForwardTh = th;
  for (uint32_t ms = 0; ms < cfg.seconds * 1000u; ++ms) {
    now = ms * 1000u;
    // Sonar: one channel every 65 ms (L, C, R), recorded 1 ms after its trigger.
    if (ms % 65 == 1) {
      const uint8_t ch = static_cast<uint8_t>((ms / 65) % 3);
      const float mount = ch == 1 ? 0.0f : (ch == 0 ? cfg.sideMountDeg : -cfg.sideMountDeg);
      const Pt mp = mountPos[ch];
      const float sx = x + mp.x * std::cos(rad(th)) - mp.y * std::sin(rad(th));
      const float sy = y + mp.x * std::sin(rad(th)) + mp.y * std::cos(rad(th));
      float d = 200;
      for (float off : {-12.0f, -6.0f, 0.0f, 6.0f, 12.0f})
        d = std::min(d, w.ray(sx, sy, th + mount + off, 200));
      d = std::max(2.0f, d + frand(-0.7f, 0.7f));
      const bool drop = cfg.dropoutEveryMs && ms > 6000 && (ms % cfg.dropoutEveryMs) < 70;
      bank.record(ch, {drop ? RangeKind::NoRise : RangeKind::Valid, drop ? 0.0f : d, now - 1000u},
                  now);
    }
    const bool imuOk = cfg.imuLostAtUs == 0 || now < cfg.imuLostAtUs;
    const ImuStatus imu = !imuOk ? ImuStatus::Lost
                        : now < cfg.calReadyAtUs ? ImuStatus::Calibrating : ImuStatus::Ready;
    const float t = static_cast<float>(ms) * 0.001f;
    const float yaw = trueTurned * cfg.gyroScale + cfg.gyroBiasDps * t;
    const float rate = omega * cfg.gyroScale + cfg.gyroBiasDps;
    const bool ir = cfg.irFaultAtMs && ms >= cfg.irFaultAtMs;
    // Floor IR at the front edge centre (26 cm ahead of the wheel axle).
    const bool irHole = w.hole(x + 26 * std::cos(rad(th)), y + 26 * std::sin(rad(th)));
    guard.observeIr(irHole, applied, now);
    if (guard.takeCliff()) {
      if (cfg.zigzag) zig.onCliff(now, guard.lastBackOffUs());
      else drive.onCliff(now);
    }
    const bool fromGuard = guard.recovering() || guard.fault();
    Decision d{Motion::Stop, StopReason::None};
    if (fromGuard) {
      d = guard.decide(Motion::Stop);
    } else {
      d = cfg.zigzag ? zig.tick(ir, now, imu, yaw, rate) : drive.tick(ir, now);
      d.motion = guard.decide(d.motion).motion;
    }
    applied = d.motion;
    const Motion m = d.motion;
    if (m != Motion::Stop && bank.health() != RangeHealth::Ready) ++res.movedWhileNotReady;
    if (m != Motion::Stop && ir) ++res.movedAfterIr;
    if (m != Motion::Stop && imu == ImuStatus::Calibrating) ++res.movedWhileCalibrating;
    const bool done = cfg.zigzag && zig.phase() == ZigPhase::Done;
    if (done && !res.doneAtMs) res.doneAtMs = ms;
    if (done && m != Motion::Stop) ++res.movedWhenDone;
    // Reverse and shift are blind/bounded motions: they must export a deadline.
    if (cfg.zigzag && !fromGuard && (m == Motion::Reverse ||
                       (m == Motion::Forward && zig.phase() == ZigPhase::Shift)) &&
        !zig.motionBounded())
      ++res.unboundedBlindMs;
    if (trace && ms % 2000 == 0 && zig.phase() == ZigPhase::Fallback)
      std::printf("    fb t=%6.1f pos=(%5.1f,%5.1f) th=%6.1f nav=%d m=%d L=%5.1f C=%5.1f R=%5.1f\n", t,
                  static_cast<double>(x), static_cast<double>(y), static_cast<double>(th),
                  static_cast<int>(drive.phase()), static_cast<int>(m),
                  static_cast<double>(bank.sample(0).cm), static_cast<double>(bank.sample(1).cm),
                  static_cast<double>(bank.sample(2).cm));
    if (trace && cfg.zigzag) {
      static int lp = -1, ls = -1;
      if (static_cast<int>(zig.phase()) != lp || static_cast<int>(zig.step()) != ls) {
        lp = static_cast<int>(zig.phase()); ls = static_cast<int>(zig.step());
        std::printf("  t=%6.2f %-8s %-12s pos=(%5.1f,%5.1f) th=%6.1f yaw=%6.1f lane=%6.1f sweep=%6.1f "
                    "L=%5.1f C=%5.1f R=%5.1f %s\n", t, zigPhaseName(zig.phase()), zigStepName(zig.step()),
                    static_cast<double>(x), static_cast<double>(y), static_cast<double>(th),
                    static_cast<double>(yaw), static_cast<double>(zig.laneHeadingDeg()),
                    static_cast<double>(zig.sweepHeadingDeg()), static_cast<double>(bank.sample(0).cm),
                    static_cast<double>(bank.sample(1).cm), static_cast<double>(bank.sample(2).cm),
                    zig.phase() == ZigPhase::Fallback ? zig.lastHandOver() : "");
      }
    }
    if (m != Motion::Stop) {
      if (last == Motion::Stop && lastMoving != Motion::Stop && m != lastMoving &&
          ms - stoppedSinceMs < 50) {
        const bool reactive = !cfg.zigzag || zig.phase() == ZigPhase::Fallback ||
                              zig.phase() == ZigPhase::ReactiveOnly;
        ++(reactive ? res.hardSwitchesReactive : res.hardSwitchesZz);
      }
      if (last != Motion::Stop && m != last) {  // switched without any stop tick
        const bool reactive = !cfg.zigzag || zig.phase() == ZigPhase::Fallback ||
                              zig.phase() == ZigPhase::ReactiveOnly;
        ++(reactive ? res.hardSwitchesReactive : res.hardSwitchesZz);
      }
      if (m == Motion::Reverse && last != Motion::Reverse && cfg.zigzag &&
          zig.phase() == ZigPhase::Reverse && std::strcmp(zig.lastHandOver(), "ESCAPE") == 0 &&
          std::fabs(angleDiffDeg(th, lastForwardTh)) > 20.0f)
        ++res.escapeOffTrack;
      if (m == Motion::Forward) lastForwardTh = th;
      lastMoving = m;
    } else if (last != Motion::Stop) {
      stoppedSinceMs = ms;
    }
    if ((m == Motion::TurnLeft || m == Motion::TurnRight) && m != last) turnRate = frand(35, 80);
    last = m;
    // Dynamics (1 ms)
    const float dt = 0.001f;
    float vT = 0, wT = 0;
    if (m == Motion::Forward) { vT = 30; wT = cfg.veerDps; }
    if (m == Motion::Reverse) { vT = -25; }
    if (m == Motion::TurnLeft) wT = turnRate;
    if (m == Motion::TurnRight) wT = -turnRate;
    v += (vT - v) * dt / (m == Motion::Stop ? 0.05f : 0.1f);
    omega += (wT - omega) * dt / (wT == 0 ? 0.045f : 0.08f);
    const float nth = th + omega * dt;
    const float nx = x + v * dt * std::cos(rad(nth)), ny = y + v * dt * std::sin(rad(nth));
    if (hits(w, body, maxR, nx, ny, nth)) {
      if (!touching && std::getenv("ZZ_BUMPS"))
        std::printf("    BUMP %s t=%.2f pose=(%.1f,%.1f,%.1f) v=%.1f w=%.1f zz=%s/%s nav=%d L=%.1f C=%.1f R=%.1f\n",
                    cfg.name, static_cast<double>(t), static_cast<double>(x), static_cast<double>(y),
                    static_cast<double>(th), static_cast<double>(v), static_cast<double>(omega),
                    zigPhaseName(zig.phase()), zigStepName(zig.step()), static_cast<int>(drive.phase()),
                    static_cast<double>(bank.sample(0).cm), static_cast<double>(bank.sample(1).cm),
                    static_cast<double>(bank.sample(2).cm));
      if (!touching) {
        const bool reactive = !cfg.zigzag || zig.phase() == ZigPhase::Fallback ||
                              zig.phase() == ZigPhase::ReactiveOnly;
        if (std::fabs(v) < 3.0f) ++(reactive ? res.bumpsTurnFallback : res.bumpsTurn);
        else if (v > 0) ++res.bumpsForward;
        else ++res.bumpsReverse;
      }
      touching = true;
      v = 0;
      omega = 0;
    } else {
      touching = false;
      res.distance += std::hypot(nx - x, ny - y);
      trueTurned += nth - th;
      x = nx; y = ny; th = nth;
    }
    {  // wheel contact points (axle, +-10.5 cm)
      const float c = std::cos(rad(th)), s = std::sin(rad(th));
      if (w.hole(x - 10.5f * s, y + 10.5f * c) || w.hole(x + 10.5f * s, y - 10.5f * c))
      {
        if (!res.wheelOverHoleMs && std::getenv("ZZ_HOLES"))
          std::printf("    WHEEL OVER HOLE %s t=%.2f pose=(%.1f,%.1f,%.1f) m=%d zz=%s/%s guard=%d\n",
                      cfg.name, static_cast<double>(t), static_cast<double>(x),
                      static_cast<double>(y), static_cast<double>(th), static_cast<int>(m),
                      zigPhaseName(zig.phase()), zigStepName(zig.step()),
                      static_cast<int>(guard.state()));
        ++res.wheelOverHoleMs;
      }
    }
    // Standing still after DONE (or a held IR stop) is the intended end, not a deadlock.
    if (done || guard.fault() || std::hypot(x - px, y - py) > 1.0f || std::fabs(omega) > 5) { stillSince = ms; px = x; py = y; }
    res.longestStillMs = std::max(res.longestStillMs, ms - stillSince);
    if (ms == 120000u || ms == 240000u) {
      unsigned fr = 0, cv = 0;
      for (int j = 0; j < gh; ++j)
        for (int i = 0; i < gw; ++i) {
          if (grid[j * gw + i] == 2) continue;
          if (w.clearance((i + 0.5f) * kCell, (j + 0.5f) * kCell) < R - kClean) continue;
          ++fr;
          if (grid[j * gw + i] != 0) ++cv;
        }
      (ms == 120000u ? res.cov2 : res.cov4) = 100.0f * static_cast<float>(cv) / static_cast<float>(fr);
    }
    if (ms % 10 == 0) {
      const int ci = static_cast<int>(x / kCell), cj = static_cast<int>(y / kCell);
      const int rr = static_cast<int>(kClean / kCell) + 1;
      for (int j = cj - rr; j <= cj + rr; ++j)
        for (int i = ci - rr; i <= ci + rr; ++i) {
          if (i < 0 || j < 0 || i >= gw || j >= gh) continue;
          const float cx = (i + 0.5f) * kCell - x, cy = (j + 0.5f) * kCell - y;
          if (cx * cx + cy * cy <= kClean * kClean && grid[j * gw + i] == 0) grid[j * gw + i] = 1;
        }
      if (ppm) {
        const int k = cj * gw + ci;
        if (ci >= 0 && cj >= 0 && ci < gw && cj < gh && grid[k] != 2) grid[k] = 3;
      }
    }
  }
  (void)h0True;
  // Coverage of the area a 13 cm-radius robot can actually clean: free cells whose distance to
  // any solid is at least R - kClean (the brush cannot reach closer than that).
  unsigned free = 0, covered = 0;
  for (int j = 0; j < gh; ++j)
    for (int i = 0; i < gw; ++i) {
      if (grid[j * gw + i] == 2) continue;
      if (w.clearance((i + 0.5f) * kCell, (j + 0.5f) * kCell) < R - kClean) continue;
      ++free;
      if (grid[j * gw + i] != 0) ++covered;
    }
  res.coverage = 100.0f * static_cast<float>(covered) / static_cast<float>(free);
  res.lanes = zig.lanes(); res.fallbacks = zig.fallbacks(); res.realigns = zig.realigns();
  res.flips = zig.flips(); res.lastHandOver = zig.lastHandOver();
  res.stalls = zig.stalls();
  res.cliffs = guard.cliffs();
  res.irHeld = guard.fault();
  res.irWhy = guard.faultWhy();
  if (ppm) {
    FILE* f = std::fopen(ppm, "wb");
    if (f) {
      std::fprintf(f, "P6\n%d %d\n255\n", gw, gh);
      for (int j = gh - 1; j >= 0; --j)
        for (int i = 0; i < gw; ++i) {
          const uint8_t g = grid[j * gw + i];
          const unsigned char px3[4][3] = {{235, 235, 235}, {120, 190, 120}, {60, 60, 60}, {200, 40, 40}};
          std::fwrite(px3[g], 1, 3, f);
        }
      std::fclose(f);
    }
  }
  return res;
}

void print(const Config& c, const Result& r) {
  char doneText[24] = "";
  if (r.doneAtMs) std::snprintf(doneText, sizeof doneText, " DONE@%.0fs", static_cast<double>(r.doneAtMs) / 1000.0);
  char cliffText[64] = "";
  if (!c.world.holes.empty() || r.cliffs || r.irHeld)
    std::snprintf(cliffText, sizeof cliffText, " cliffs=%u wheelOverHole=%ums%s%s",
                  static_cast<unsigned>(r.cliffs), r.wheelOverHoleMs, r.irHeld ? " IR_HELD=" : "",
                  r.irHeld ? irFaultWhyName(r.irWhy) : "");
  std::printf("%-34s %-8s 2min=%5.1f%% 4min=%5.1f%% end=%5.1f%%  bumpF=%u bumpR=%u bumpT=%u/%u  dist=%5.1fm  still_max=%4.1fs  "
              "lanes=%u realign=%u flips=%u fallback=%u stall=%u hard=%u/%u%s%s%s%s\n",
              c.name, c.zigzag ? "ZIGZAG" : "REACTIVE", static_cast<double>(r.cov2),
              static_cast<double>(r.cov4), static_cast<double>(r.coverage),
              r.bumpsForward, r.bumpsReverse, r.bumpsTurn, r.bumpsTurnFallback, static_cast<double>(r.distance / 100.0f),
              static_cast<double>(r.longestStillMs) / 1000.0, r.lanes, r.realigns, r.flips,
              r.fallbacks, r.stalls, r.hardSwitchesZz, r.hardSwitchesReactive,
              (r.fallbacks || r.doneAtMs) ? " last=" : "",
              (r.fallbacks || r.doneAtMs) ? r.lastHandOver.c_str() : "", doneText, cliffText);
}

World emptyRoom() { return World(); }
World furnishedRoom() {
  World w;
  w.rects.push_back({120, 100, 170, 150});   // box / small cabinet in the middle
  w.rects.push_back({0, 200, 150, 250});     // sofa in the top-left corner
  w.rects.push_back({260, 0, 300, 60});      // cupboard in a corner
  w.circles.push_back({230, 150, 12});       // round bin
  return w;
}
}  // namespace

int main() {
  const bool ppm = std::getenv("ZZ_SIM_PPM") != nullptr;
  if (std::getenv("ZZ_TRACE")) {
    Config c;
    c.name = "trace";
    if (std::getenv("ZZ_FURN")) { c.world = furnishedRoom(); c.y = 30; }
    if (std::getenv("ZZ_DROP")) c.dropoutEveryMs = 20000;
    c.seconds = static_cast<uint32_t>(std::atoi(std::getenv("ZZ_TRACE")));
    run(c, nullptr, true);
    return 0;
  }
  std::vector<std::pair<Config, Result>> all;
  auto go = [&](Config c, const char* file) {
    const Result r = run(c, ppm ? file : nullptr);
    print(c, r);
    all.push_back({c, r});
    return r;
  };

  Config base;
  base.name = "empty 3.0x2.5 m, start along wall";
  base.world = emptyRoom();
  const Result zEmpty = go(base, "zz_empty.ppm");
  Config b0 = base; b0.zigzag = false;
  const Result rEmpty = go(b0, "rx_empty.ppm");

  Config skew = base;
  skew.name = "empty, start 20 deg off the walls";
  skew.heading = 70;
  const Result zSkew = go(skew, "zz_skew.ppm");

  Config furn = base;
  furn.name = "furnished room";
  furn.world = furnishedRoom();
  furn.y = 30;
  const Result zFurn = go(furn, "zz_furn.ppm");
  Config f0 = furn; f0.zigzag = false;
  const Result rFurn = go(f0, "rx_furn.ppm");

  Config side90 = furn;
  side90.name = "furnished, side sonars at +-90 deg";
  side90.sideMountDeg = 90;
  const Result zSide90 = go(side90, "zz_side90.ppm");
  Config side90r = side90; side90r.zigzag = false;
  go(side90r, "rx_side90.ppm");

  Config drift = furn;
  drift.name = "furnished, gyro 3% scale, 0.05 dps";
  drift.gyroScale = 1.03f;
  drift.gyroBiasDps = 0.05f;
  const Result zDrift = go(drift, "zz_drift.ppm");

  Config lost = base;
  lost.name = "empty, MPU lost at 60 s";
  lost.imuLostAtUs = 60000000u;
  const Result zLost = go(lost, "zz_lost.ppm");

  Config big = base;
  big.name = "empty 4.5x3.5 m";
  big.world.w = 450; big.world.h = 350;
  big.seconds = 900;
  const Result zBig = go(big, "zz_big.ppm");
  Config big0 = big; big0.zigzag = false;
  const Result rBig = go(big0, "rx_big.ppm");

  Config noImu = base;
  noImu.name = "empty, no MPU at all";
  noImu.imuLostAtUs = 1;
  const Result zNoImu = go(noImu, "zz_noimu.ppm");
  check(zNoImu.lastHandOver == "NO_IMU" && zNoImu.distance > 2000.0f,
        "no MPU: plain reactive mode from boot");
  Config cal = base;
  cal.name = "empty, MPU ready at 3rd calibration";
  cal.calReadyAtUs = 10500000u;
  const Result zCal = go(cal, "zz_cal.ppm");
  check(zCal.movedWhileCalibrating == 0, "robot stands still while the MPU recalibrates");
  check(zCal.lanes >= 3 && zCal.lastHandOver != "NO_IMU",
        "lanes start after a late calibration (no reactive-only fallback)");
  Config drop = furn;
  drop.name = "furnished, sonar dropouts every 20 s";
  drop.dropoutEveryMs = 20000;
  const Result zDrop = go(drop, "zz_drop.ppm");
  Config irc = furn;
  irc.name = "furnished, IR fault at 40 s";
  irc.irFaultAtMs = 40000;
  irc.seconds = 60;
  const Result zIr = go(irc, "zz_ir.ppm");
  // 2026-11-29: floor holes the sonars cannot see; only the front-centre IR finds them.
  // Step down along a whole wall: the lanes meet the edge head-on (the case one IR covers).
  Config step = base;
  step.name = "empty + step down along a wall";
  step.world.holes.push_back({0, 210, 300, 250});
  const Result zStep = go(step, "zz_step.ppm");
  Config step0 = step; step0.zigzag = false;
  const Result rStep = go(step0, "rx_step.ppm");
  // Informational: edges that the lanes run ALONG. One IR at the front centre cannot see an
  // edge between its own line and a wheel (10.5 cm to the side) - needs IRs near the wheels.
  Config stair = base;
  stair.name = "empty + stair opening at a wall";
  stair.world.holes.push_back({200, 0, 300, 90});
  const Result zStair = go(stair, "zz_stair.ppm");
  Config stair0 = stair; stair0.zigzag = false;
  const Result rStair = go(stair0, "rx_stair.ppm");
  Config pit = base;
  pit.name = "empty + hole in the middle";
  pit.world.holes.push_back({130, 100, 190, 160});
  const Result zPit = go(pit, "zz_pit.ppm");

  for (const auto& p : all) {
    check(p.second.movedWhileNotReady == 0, "never moves on unconfirmed sonar ranges");
    check(p.second.movedAfterIr == 0, "never moves after an IR fault");
    check(p.second.unboundedBlindMs == 0, "reverse / shift always time bounded");
    check(p.second.movedWhenDone == 0, "DONE keeps the motors stopped");
    // v1.4: the zigzag always brakes >= 50 ms before a different motion (no wheel reversal at
    // full voltage), and an escape only backs out along the heading it drove forward.
    check(p.second.hardSwitchesZz == 0, "zigzag never switches motion without braking");
    check(p.second.escapeOffTrack == 0, "escape reverses only along the last forward heading");
    if (p.first.sideMountDeg != 45) continue;  // +-90 deg: informational only (see below)
    check(p.second.bumpsForward == 0, "no forward collisions");
    // v1.0: the simulated robot always moves when told to, so NO_MOTION must never fire.
    check(p.second.stalls == 0, "no false NO_MOTION while the robot really moves");
    // v5.1: the dead-end escape backs out blind (no rear sonar): it must never hit anything.
    check(p.second.bumpsReverse == 0, "no collisions while reversing");
    check(p.second.bumpsTurn == 0, "zigzag never hits anything while pivoting");
    if (!p.first.irFaultAtMs)
      check(p.second.longestStillMs < 15000, "never stands still for 15 s (no deadlock)");
  }
  // Sonar-only stopping leaves strips at walls uncleaned in both modes and the 40 x 30 cm
  // chassis cannot turn in passages narrower than ~56 cm, so compare the modes at the same
  // time rather than chase 100%.
  check(zEmpty.coverage >= 65.0f, "zigzag covers >= 65% of an empty room in 10 min");
  check(zEmpty.cov4 >= rEmpty.cov4 + 15.0f, "zigzag clearly faster than reactive (empty, 4 min)");
  check(zBig.cov4 >= rBig.cov4 + 15.0f, "zigzag clearly faster than reactive (big room, 4 min)");
  check(zFurn.cov4 >= rFurn.cov4 && zFurn.coverage >= rFurn.coverage,
        "zigzag at least as good as reactive (furnished)");
  check(zSkew.coverage >= 55.0f, "works when started at an angle to the walls");
  (void)zDrift; (void)zDrop; (void)zSide90;
  check(zIr.distance < 1500.0f, "IR fault stops the robot");
  check(zStep.wheelOverHoleMs == 0, "zigzag lanes meet the step head-on: no wheel over the edge");
  // A pivot that swings the IR over the edge ends in a held stop (NOT_FORWARD, safe); the run
  // must still have cleaned most of the room by backing off at the lane ends first.
  check(zStep.cliffs >= 5 && zStep.cov4 >= 60.0f, "step: backed off at the lane ends, keeps cleaning");
  (void)rStep; (void)zStair; (void)rStair; (void)zPit;
  std::puts("NOTE: reactive mode near a step, stair opening and hole in the middle are informational: with ONE floor IR at the"
            " front centre a lane running along an edge (edge < 10.5 cm beside the IR) can put a"
            " wheel over it before the IR sees it (wheelOverHole > 0). Fix = IRs near both wheels.");
  check(zLost.fallbacks >= 1 && zLost.distance > 3000.0f, "MPU loss: keeps cleaning reactively");
  std::puts("NOTE: side sonars at +-90 deg leave the front corners blind (informational only);"
            " the zigzag limits assume the real diagonal (~45 deg) side sonars.");
  std::puts("NOTE: bumpT=a/b -> a = zigzag pivots (must be 0), b = pivots of the reactive mode"
            " while it has control (existing autonomy-v4 behaviour, reported only).");
  std::puts("PASS: zigzag 2D simulation (coverage, no collisions, no deadlock, fallbacks)");
}
