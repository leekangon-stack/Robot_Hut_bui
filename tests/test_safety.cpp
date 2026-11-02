#include "safety_interlock.hpp"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

using namespace robot;
void require(bool condition, const char* description) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", description);
    std::exit(1);
  }
}

int main() {
  SafetyInterlock safety;
  safety.observeIr(true);
  const auto blocked = safety.decide(Motion::Forward);
  require(blocked.motion == Motion::Stop, "T02: IR HIGH blocks forward");
  require(blocked.reason == StopReason::NoFloorOrIrSignalLost,
          "T02: ambiguous floor/signal reason is observable");
  safety.observeIr(false);
  require(safety.decide(Motion::Forward).motion == Motion::Stop,
          "T28: LOW after HIGH does not release held stop");
  for (Motion motion : {Motion::Stop, Motion::Forward,
                        Motion::TurnLeft, Motion::TurnRight}) {
    SafetyInterlock next;
    next.observeIr(false);
    require(next.decide(motion).motion == motion,
            "LOW passes the caller's movement request");
    next.observeIr(true);
    require(next.decide(motion).motion == Motion::Stop,
            "T15/T16/T17: HIGH overrides every movement request");
    next.observeIr(false);
    require(next.decide(motion).reason == StopReason::NoFloorOrIrSignalLost,
            "T28: held reason survives LOW and new requests");
  }
  SafetyInterlock restarted;
  restarted.observeIr(false);
  require(restarted.decide(Motion::Stop).reason == StopReason::None,
          "T27/T28 partial: new boot instance has no old fault");
  std::puts("PASS: T02, T15-T17, held-stop T28; reboot T27/T28 partial");
}
