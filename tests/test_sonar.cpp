#include "sonar_sweep.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* description) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", description); std::exit(1); }
}
int main() {
  RangeBank bank;
  SonarSweep sweep(bank);
  const std::array<bool, 3> low{};
  const auto trigger = sweep.tick(0, low);
  check(trigger.fire && trigger.channel == 0, "first trigger starts left measurement");
  sweep.onEdge(0, trigger.token, true, 500);
  sweep.onEdge(0, trigger.token, false, 6300);
  check(bank.sample(0).kind == RangeKind::Valid, "complete echo produces valid range");
  check(bank.sample(0).cm == 100.0f, "5800us reference echo is 100cm");
  check(!sweep.tick(64999, low).fire, "M1: no overlapping or early trigger");
  const auto middle = sweep.tick(65000, low);
  check(middle.fire && middle.channel == 1, "M1: middle triggers at 65ms");
  sweep.onEdge(1, trigger.token, true, 65500);
  sweep.onEdge(1, trigger.token, false, 71000);
  sweep.tick(95000, low);
  check(bank.sample(1).kind == RangeKind::NoRise, "M3: old token cannot become next sample");
  sweep.onEdge(1, middle.token, true, 96000);
  check(bank.sample(1).kind == RangeKind::NoRise, "M3: edges after timeout ignored");
  const auto right = sweep.tick(130000, low);
  check(right.fire && right.channel == 2, "M1: right follows middle");
  sweep.onEdge(2, right.token, true, 131000);
  sweep.tick(160000, low);
  check(bank.sample(2).kind == RangeKind::NoFall, "M2: unfinished HIGH times out at 30ms");
  auto busy = low;
  busy[0] = true;
  check(!sweep.tick(195000, busy).fire, "M3: HIGH before trigger does not fire");
  check(bank.sample(0).kind == RangeKind::Busy, "M3: busy echo is invalid");
  const auto shortPulse = sweep.tick(260000, low);
  sweep.onEdge(1, shortPulse.token, true, 260500);
  sweep.onEdge(1, shortPulse.token, false, 260558);
  check(bank.sample(1).kind == RangeKind::Valid && bank.sample(1).cm == 2.0f,
        "v1.1: 1cm (object touching the sonar) is a valid 2cm range, not a sensor fault");
  const auto longPulse = sweep.tick(325000, low);
  sweep.onEdge(2, longPulse.token, true, 325500);
  sweep.onEdge(2, longPulse.token, false, 348758);
  check(bank.sample(2).kind == RangeKind::OutOfRange, "M3: 401cm not valid");
  const auto malformed = sweep.tick(390000, low);
  sweep.onEdge(0, malformed.token, false, 390500);
  check(bank.sample(0).kind == RangeKind::Malformed, "M3: fall without rise invalid");
  const auto boundary = sweep.tick(455000, low);
  sweep.onEdge(1, boundary.token, true, 456800);
  sweep.onEdge(1, boundary.token, false, 480000);
  check(bank.sample(1).kind == RangeKind::Valid && bank.sample(1).cm == 400,
        "M3: 400cm boundary valid");
  const auto exact = sweep.tick(520000, low);
  sweep.onEdge(2, exact.token, true, 549884);
  sweep.onEdge(2, exact.token, false, 550000);
  check(bank.sample(2).kind == RangeKind::Valid && bank.sample(2).cm == 2,
        "M2/M3: 2cm ending exactly at 30ms valid when edge received before expiry poll");
  RangeBank wrapBank;
  SonarSweep wrap(wrapBank);
  const auto nearWrap = wrap.tick(0xfffff000u, low);
  wrap.onEdge(0, nearWrap.token, true, 0xfffff200u);
  wrap.onEdge(0, nearWrap.token, false, 0x000008a8u);
  check(wrapBank.sample(0).kind == RangeKind::Valid,
        "micros rollover does not corrupt valid measurement");
  {  // v1.1: an echo under 1 cm (58 us) is a glitch, not an object.
    RangeBank glitchBank;
    SonarSweep glitchSweep(glitchBank);
    const auto g = glitchSweep.tick(0, low);
    glitchSweep.onEdge(0, g.token, true, 500);
    glitchSweep.onEdge(0, g.token, false, 530);
    check(glitchBank.sample(0).kind == RangeKind::OutOfRange, "v1.1: an echo under 1cm is a glitch");
  }
  std::puts("PASS: M1-M3 classification, schedule, late events and rollover");
}
