#include "Arduino.h"
#include "boot_drive.hpp"
#include <array>
#include <vector>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <cstring>

struct Pulse { uint8_t pin; int level; uint32_t time; };
std::array<int, 49> levels{};
std::array<void (*)(void*), 49> handlers{};
std::array<void*, 49> arguments{};
std::vector<Pulse> events;
std::vector<Pulse> motorWrites;
struct MotorState { uint32_t at; int mask; };
std::vector<MotorState> states;
uint32_t nowUs = 0;
int serialRoom = 64;
unsigned frontTriggers = 0;
std::array<uint32_t, 3> echoWidths{{5800, 5800, 5800}};
std::string output;
HardwareSerial Serial;
void pinMode(uint8_t, int) {}
bool delayCommand = false;
int safetyReads = 0;
int digitalRead(uint8_t pin) {
  if (delayCommand && pin == 16 && ++safetyReads == 2) {
    nowUs += 1000000u;
    delayCommand = false;
  }
  return levels.at(pin);
}
void digitalWrite(uint8_t pin, int value) {
  levels.at(pin) = value;
  if (pin >= 4 && pin <= 7) motorWrites.push_back({pin, value, nowUs});
  if (value == HIGH && pin >= 10 && pin <= 12) {
    if (pin == 11) ++frontTriggers;
    const uint8_t echoes[] = {8, 13, 15};
    events.push_back({echoes[pin - 10], HIGH, nowUs + 500});
    events.push_back({echoes[pin - 10], LOW, nowUs + 500 + echoWidths[pin - 10]});
  }
}
uint32_t micros() { return nowUs; }
void delayMicroseconds(uint32_t us) { nowUs += us; }
void attachInterruptArg(uint8_t pin, void (*handler)(void*), void* arg, int) {
  handlers.at(pin) = handler; arguments.at(pin) = arg;
}
void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::availableForWrite() { return serialRoom; }
size_t HardwareSerial::write(const uint8_t* data, size_t size) {
  output.append(reinterpret_cast<const char*>(data), size); return size;
}
void setup();
void loop();
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
void step(uint32_t untilUs) {
  for (auto it = events.begin(); it != events.end();) {
    if (it->time <= untilUs) {
      nowUs = it->time;
      levels.at(it->pin) = it->level;
      handlers.at(it->pin)(arguments.at(it->pin));
      it = events.erase(it);
    } else { ++it; }
  }
  nowUs = untilUs;
  loop();
  const int mask = levels[4] + 2 * levels[5] + 4 * levels[6] + 8 * levels[7];
  if (states.empty() || states.back().mask != mask) states.push_back({nowUs, mask});
}
int main(int argc, char** argv) {
  setup();
  for (uint32_t t = 0; t < 5000000; t += 1000) {
    step(t);
    check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
          "T01 GPIO boundary: all outputs LOW during entire five seconds");
  }
  if (argc > 1 && std::strcmp(argv[1], "stale_command") == 0) {
    delayCommand = true;
    step(5000000);
    check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
          "main rejects command delayed between planning and motor application");
    for (const auto& write : motorWrites)
      check(write.level == LOW, "stale startup command never pulses a motor HIGH");
    for (int n = 0; n < 1000; ++n) step(nowUs + 1000u);
    check(states.back().mask == 0, "main keeps stale command fault latched");
    check(output.find("CONTROL_TIMEOUT") != std::string::npos, "main logs stale command fault");
    std::puts("PASS: stale command rejected through real main path");
    return 0;
  }
  step(5000000);
  check(levels[4] == HIGH && levels[5] == LOW && levels[6] == HIGH && levels[7] == LOW,
        "T01 GPIO boundary: confirmed clear path commands both wheels forward at5s");
  motorWrites.clear();
  for (uint32_t t = 5001000; t < 5050000; t += 1000) step(t);
  check(motorWrites.empty(), "steady main loop does not pulse motors off then on");
  // Timed GPIO echoes pass through the real sonar, controller and motor guard.
  const auto runFor = [](uint32_t duration) {
    const uint32_t start = nowUs + 1000;
    for (uint32_t t = start; t < start + duration; t += 1000) step(t);
  };
  if (argc > 1 && std::strncmp(argv[1], "backup_turn_", 12) == 0) {
    const bool right = std::strcmp(argv[1], "backup_turn_right") == 0;
    echoWidths[1] = 580;
    echoWidths[right ? 0 : 2] = 1160;
    serialRoom = 0;
    for (int n = 0; n < 1500 && states.back().mask != 10; ++n) runFor(1000);
    check(states.back().mask == 10, "mandatory turn: reverse started");
    echoWidths[1] = 2900;  // becomes clear while reversing, NOT while already turning
    const int wanted = right ? 9 : 6;
    const auto from = states.size();
    bool pivotSeen = false, forwardSeen = false;
    uint32_t pivotStart = 0;
    for (int n = 0; n < 2500; ++n) {
      runFor(1000);
      const int mask = states.back().mask;
      if (mask == wanted && !pivotSeen) { pivotSeen = true; pivotStart = nowUs; }
      if (pivotSeen && mask == 0)
        check(nowUs - pivotStart >= robot::kTurnMinUs, "clear echoes cannot stop pivot before minimum");
      if (mask == 5) {
        check(pivotSeen, "front clearing after reverse must not produce forward before pivot");
        forwardSeen = true;
        break;
      }
    }
    check(pivotSeen && forwardSeen, "reverse, minimum pivot, settled forward complete");
    for (size_t i = from; i + 1 < states.size(); ++i) {
      if (states[i].mask == wanted) {
        check(states[i + 1].mask == 0 && states[i + 1].at - states[i].at >= robot::kTurnMinUs &&
              states[i + 1].at - states[i].at <= robot::kTurnMaxUs,
              "physical pivot command has minimum and maximum duration");
      }
      check(states[i].mask != 10, "clearance cannot trigger another backup instead of pivot");
    }
    std::puts("PASS: near obstacle backs away, commits to800ms pivot, then resumes forward");
    return 0;
  }
  if (argc > 1 && std::strcmp(argv[1], "autonomy") == 0) {
    for (bool right : {false, true}) {
      echoWidths.fill(2900);
      echoWidths[1] = 1450;  //25cm: > 18cm with an open side, so pivot at once without a backup
      echoWidths[right ? 0 : 2] = 1160;
      const auto before = states.size();
      const int turn = right ? 9 : 6;
      for (int n = 0; n < 2000 && states.back().mask != turn; ++n) runFor(1000);
      check(states.back().mask == turn, "autonomy reaches selected pivot");
      for (size_t i = before; i < states.size(); ++i)
        check(states[i].mask != 10, "an obstacle above 18cm is avoided by turning, without backing up");
      echoWidths.fill(2900);
      runFor(3500000);
      check(states.back().mask == 5, "autonomy continues forward and renews budgets");
    }
    echoWidths[1] = 0;  // invalid pulse, then let both recovery windows expire
    runFor(6000000);
    check(states.back().mask == 0, "persistent sensor failure stops motor GPIO");
    echoWidths.fill(2900);
    runFor(4000000);
    check(states.back().mask == 5, "real main resumes after late sensor recovery without reset");
    echoWidths[1] = 580;
    const auto beforeTrap = states.size();
    runFor(15000000);
    unsigned backups = 0;
    for (size_t i = beforeTrap; i < states.size(); ++i) backups += states[i].mask == 10;
    // The two budgeted backups happen first; afterwards blind reversing returns at most once per
    // refill period instead of ending in a permanent hold.
    check(backups >= 3 && backups <= 4, "trap: blind backups are rate limited, never exhausted for good");
    echoWidths.fill(2900);
    runFor(4000000);
    check(states.back().mask == 5, "path wait exits automatically when space becomes clear");
    check(output.find("FW=autonomy-v4") != std::string::npos, "running firmware identifies itself");
    check(output.find("AUTO_RETRY") != std::string::npos &&
          output.find("AUTO_RECHECK") != std::string::npos, "recoverable stops are visible in log");
    std::puts("PASS: continuous backup-turn route and automatic recovery through main/IRQ/GPIO");
    return 0;
  }
  if (argc > 1 && std::strncmp(argv[1], "turn_flicker_", 13) == 0) {
    const bool right = std::strcmp(argv[1], "turn_flicker_right") == 0;
    serialRoom = 0;
    echoWidths[1] = 1160;
    echoWidths[right ? 0 : 2] = 1160;
    const int wanted = right ? 9 : 6;
    for (int n = 0; n < 2000 && states.back().mask != wanted; ++n) runFor(1000);
    check(states.back().mask == wanted, "flicker: pivot starts");
    const auto started = nowUs;
    echoWidths[1] = 2900;  // exactly one valid clear front echo (50cm)
    const auto triggered = frontTriggers;
    for (int n = 0; n < 220 && frontTriggers == triggered; ++n) runFor(1000);
    check(frontTriggers == triggered + 1, "flicker: clear echo was triggered");
    echoWidths[1] = 1160;  // following front measurement is blocked again
    runFor(5000);
    check(states.back().mask == wanted, "one clear echo must not stop motor GPIO");
    while (nowUs - started < 450000u) {
      runFor(1000);
      check(states.back().mask == wanted, "clear-then-blocked must keep pivot continuous");
    }
    echoWidths.fill(2900);  // sustained opening: confirm, stop, settle, then forward
    runFor(900000);
    check(states.back().mask == 5, "confirmed opening resumes forward after fresh settled sweep");
    std::puts("PASS: transient clear echo cannot cut pivot at main/IRQ/GPIO boundary");
    return 0;
  }
  if (argc > 1 && std::strncmp(argv[1], "turn_hold_", 10) == 0) {
    const bool right = std::strcmp(argv[1], "turn_hold_right") == 0;
    serialRoom = 0;
    echoWidths[1] = 1160;  // front20 remains blocked; no early path-clear stop
    echoWidths[right ? 0 : 2] = 1160;
    const int wanted = right ? 9 : 6;
    for (int n = 0; n < 2000 && states.back().mask != wanted; ++n) runFor(1000);
    check(states.back().mask == wanted, "continuous turn starts through real main and sonar");
    const auto started = nowUs;
    motorWrites.clear();
    while (nowUs - started < 990000u) {
      runFor(1000);
      check(states.back().mask == wanted, "blocked path holds pivot beyond old 150ms limit");
      check(motorWrites.empty(), "steady pivot never pulses motor pins off and on");
    }
    while (states.back().mask == wanted && nowUs - started <= robot::kTurnMaxUs)
      runFor(1000);
    check(states.back().mask == 0 && nowUs - started <= robot::kTurnMaxUs,
          "continuous pivot stops by its bounded deadline");
    std::printf("PASS: %s uninterrupted GPIO pivot %lu us, blocked Serial\n",
                right ? "right" : "left", static_cast<unsigned long>(nowUs - started));
    return 0;
  }
  if (argc > 1 && std::strncmp(argv[1], "side_", 5) == 0) {
    const bool reversing = std::strstr(argv[1], "reverse") != nullptr;
    const bool rightTurn = std::strcmp(argv[1], "side_turn_right") == 0;
    const bool ir = std::strcmp(argv[1], "side_ir") == 0;
    const uint8_t side = std::strcmp(argv[1], "side_reverse_left") == 0 || rightTurn ? 0 : 2;
    echoWidths[1] = reversing ? 580 : 1160;
    if (!reversing) echoWidths[rightTurn ? 0 : 2] = 1160;
    const int wanted = reversing ? 10 : (rightTurn ? 9 : 6);
    for (int n = 0; n < 2000 && states.back().mask != wanted; ++n) runFor(1000);
    check(states.back().mask == wanted, "side GPIO test starts requested movement");
    // Block Serial while the new side echoes reach the controller and GPIO.
    output.clear();
    serialRoom = 0;
    echoWidths[side] = 174;  // new valid echo at3cm on either side
    for (int n = 0; n < 220 && states.back().mask != 0; ++n) runFor(1000);
    check(states.back().mask == 0, "side danger stops all GPIO outputs despite blocked Serial");
    const auto stopped = states.size();
    runFor(150000);
    check(states.size() == stopped && states.back().mask == 0,
          "side lock brakes for the full settle interval before any escape");
    echoWidths[side] = 928;  //16cm: above stop threshold but below release threshold
    runFor(2500000);
    // Inside the lock only an escape (pivot AWAY from the blocked side, or a backup) may move.
    const int away = side == 0 ? 9 : 6;
    bool escaped = false;
    for (size_t i = stopped; i < states.size(); ++i) {
      check(states[i].mask == 0 || states[i].mask == 10 || states[i].mask == away,
            "side lock never drives forward or pivots toward the blocked side");
      escaped = escaped || states[i].mask != 0;
    }
    check(escaped, "side lock: the robot starts an escape by itself instead of standing still");
    if (ir) { levels[16] = HIGH; runFor(1000); levels[16] = LOW; }
    echoWidths.fill(5800);
    serialRoom = 64;
    runFor(5000000);
    check(output.find("SIDE_BLOCKED") != std::string::npos,
          "side stop is visible in log after Serial unblocks");
    check(states.back().mask == (ir ? 0 : 5),
          "side release reassesses fresh clear path while preserving IR fault");
    std::puts("PASS: side stop, brake and escape at main/IRQ/GPIO boundary with blocked Serial");
    return 0;
  }
  if (argc > 1 && (std::strcmp(argv[1], "reverse") == 0 ||
                   std::strcmp(argv[1], "ir_reverse") == 0)) {
    serialRoom = 0;
    echoWidths[1] = 580;  // front10: stop, settle, take new echoes, reverse.
    bool reversing = false;
    for (int n = 0; n < 1000; ++n) {
      runFor(1000);
      if (levels[5] == HIGH && levels[7] == HIGH) { reversing = true; break; }
    }
    check(reversing && levels[4] == LOW && levels[6] == LOW,
          "real sonar/main/guard drives both reverse motor pins with Serial blocked");
    check(states.size() >= 3 && states[states.size() - 2].mask == 0 &&
          states.back().at - states[states.size() - 2].at >= robot::kSettleUs,
          "physical output command stays stopped before reversing");
    const auto reverseStart = nowUs;
    if (std::strcmp(argv[1], "ir_reverse") == 0) levels[16] = HIGH;
    while (levels[5] == HIGH && levels[7] == HIGH) runFor(1000);
    check(nowUs - reverseStart <= robot::kReverseMaxUs,
          "reverse GPIO duration respects deadline despite blocked logger");
    check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
          "reverse ends with all motor pins LOW");
    levels[16] = LOW;
    echoWidths.fill(5800);
    runFor(1800000);  // includes mandatory pivot, settling and fresh sweep
    if (std::strcmp(argv[1], "ir_reverse") == 0) {
      check(states.back().mask == 0, "reverse IR fault cannot restart after clear echoes");
    } else {
      check(states.back().mask == 5, "after backing away robot resumes forward with clear echoes");
    }
    std::puts("PASS: reverse at main/IRQ/GPIO boundary, bounded duration and IR priority");
    return 0;
  }
  if (argc > 1) {
    serialRoom = 0;
    echoWidths[1] = 1160;  // front20, right20, left100 => turn left
    echoWidths[2] = 1160;
    bool turning = false;
    for (int n = 0; n < 2000; ++n) {
      runFor(1000);
      if (levels[5] == HIGH && levels[6] == HIGH) { turning = true; break; }
    }
    check(turning, "T16 GPIO: real echo stream starts opposite-wheel left turn");
    if (std::strcmp(argv[1], "ir_settle") == 0) {
      runFor(robot::kTurnMaxUs + 5000);
      check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
            "T17 GPIO: turn ends before settling IR test");
    }
    levels[16] = HIGH;
    runFor(1000);
    check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
          "T16/T17 GPIO: IR stops both motors despite full Serial buffer");
    levels[16] = LOW;
    echoWidths.fill(5800);
    runFor(700000);
    check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
          "T16/T17 GPIO: IR latch forbids restart even with all clear echoes");
    serialRoom = 64;
    runFor(100000);
    check(output.find("NO FLOOR OR SIGNAL LOST") != std::string::npos,
          "IR stop reason reaches logger after Serial unblocks");
    std::puts("PASS: CV05 turning/settling IR at real main/IRQ/motor GPIO boundary");
    return 0;
  }
  serialRoom = 0;
  echoWidths[1] = 1740;  // exactly30cm stop threshold
  runFor(250000);
  check(levels[4] == LOW && levels[5] == LOW && levels[6] == LOW && levels[7] == LOW,
        "T04: near front echo stops both wheels despite blocked Serial");
  echoWidths[1] = 1856;  // 32cm remains below restart threshold
  for (int n = 0; n < 400; ++n) {
    runFor(1000);
    check(!(levels[4] == HIGH && levels[6] == HIGH), "T29: below35 cannot command forward; may turn");
  }
  echoWidths[1] = 2030;  // exactly35cm
  runFor(robot::kTurnMinUs + robot::kSettleUs + 400000u);
  check(levels[4] == HIGH && levels[6] == HIGH, "T29: 35cm restarts after fresh sweep");
  for (uint8_t side : {0, 2}) {
    echoWidths[side] = 870;  // exactly15cm
    runFor(250000);
    check(!(levels[4] == HIGH && levels[6] == HIGH), "T05: side15 stops forward; may avoid");
    echoWidths[side] = 5800;
    runFor(700000);
    check(levels[4] == HIGH && levels[6] == HIGH, "T05: clear side permits assessed start");
  }
  // Exercise a right pivot with safe side clearances. A side15 stop must no
  // longer be used to provoke a turn while that side is still blocked.
  echoWidths[0] = 1160;
  echoWidths[1] = 1160;
  for (int n = 0; n < 2000 && states.back().mask != 9; ++n) runFor(1000);
  check(states.back().mask == 9, "clear right side produces the right pivot GPIO pattern");
  echoWidths.fill(5800);
  runFor(robot::kTurnMinUs + robot::kSettleUs + 400000u);
  check(states.back().mask == 5, "fresh clear path after right pivot resumes forward");
  echoWidths[1] = 580;  // exactly10cm
  runFor(250000);
  check(levels[4] == LOW && levels[6] == LOW, "T26: front10 stops outputs");
  echoWidths[1] = 5800;
  runFor(robot::kTurnMinUs + robot::kSettleUs + 800000u);
  check(levels[4] == HIGH && levels[6] == HIGH, "clear front resumes after close-obstacle recovery");
  // Drain obstacle events before testing the independent IR event.
  serialRoom = 64;
  runFor(100000);
  serialRoom = 0;
  // 2026-11-29: IR HIGH while driving straight forward = floor edge -> the safety layer brakes,
  // backs off until the floor is seen again + 10 cm, settles, and the planner pivots away.
  check(states.back().mask == 5, "driving forward before the edge");
  const auto edgeAt = states.size();
  const uint32_t edgeUs = nowUs;
  levels[16] = HIGH;
  runFor(1000);
  check(levels[4] == LOW && levels[6] == LOW,
        "IR stops the outputs at once even when serial cannot send");
  runFor(30000);
  levels[16] = LOW;  // the robot coasted ~5 cm past the edge; reversing brings the IR back
  runFor(50000);
  check(levels[4] == LOW && levels[6] == LOW, "brakes before reversing");
  runFor(150000);
  check(levels[5] == HIGH && levels[7] == HIGH, "backs off along the path after the brake");
  for (int n = 0; n < 2000 && !(levels[5] == LOW && levels[7] == LOW); ++n) runFor(1000);
  uint32_t reverseUs = 0;
  bool forwardInBackOff = false;
  for (size_t i = edgeAt; i < states.size(); ++i) {
    forwardInBackOff = forwardInBackOff || states[i].mask == 5;
    if (states[i].mask == 10 && i + 1 < states.size())
      reverseUs += states[i + 1].at - states[i].at;
  }
  check(!forwardInBackOff, "never drives forward during the back-off");
  check(reverseUs >= robot::kCliffMarginUs && reverseUs <= robot::kCliffMarginUs + 40000u,
        "floor already seen: backs off the 10 cm margin only");
  runFor(robot::kCliffSettleUs - 10000u);
  check(states.back().mask == 0, "settles after the back-off");
  serialRoom = 64;
  runFor(robot::kSettleUs + robot::kTurnMaxUs + 600000u);
  bool pivotFirst = false;
  for (size_t i = edgeAt; i < states.size(); ++i) {
    if (states[i].mask == 6 || states[i].mask == 9) { pivotFirst = true; break; }
    check(states[i].mask != 5, "after the back-off the robot pivots before driving forward");
  }
  check(pivotFirst, "pivots away from the edge");
  check(output.find("NAV=RUNNING MOTOR=FORWARD") != std::string::npos,
        "log shows actual running state and commanded motion");
  check(output.find("CLIFF n=1") != std::string::npos, "log shows the finished back-off");
  check(output.find("CLIFF_BACKOFF") != std::string::npos, "log shows the back-off reason");
  check(output.find("NO FLOOR OR SIGNAL LOST") == std::string::npos, "an edge is not a held stop");
  (void)edgeUs;
  // IR stays HIGH (wire off) while driving forward: back off at most 25 cm, then held stop.
  for (int n = 0; n < 5000 && states.back().mask != 5; ++n) runFor(1000);
  check(states.back().mask == 5, "drives forward again");
  runFor(500000);
  const auto lostAt = states.size();
  levels[16] = HIGH;
  runFor(robot::kCliffBrakeUs + robot::kCliffMaxReverseUs + 100000u);
  uint32_t lostReverseUs = 0;
  for (size_t i = lostAt; i < states.size(); ++i)
    if (states[i].mask == 10 && i + 1 < states.size())
      lostReverseUs += states[i + 1].at - states[i].at;
  check(lostReverseUs <= robot::kCliffMaxReverseUs + 2000u, "lost IR: backs off at most 25 cm");
  levels[16] = LOW;
  runFor(3000000);
  check(states.back().mask == 0, "T28 GPIO: IR still HIGH after the back-off = held stop");
  check(output.find("IR_HELD why=STILL_NO_FLOOR") != std::string::npos,
        "log says why the IR stop is held");
  check(output.find("NO FLOOR OR SIGNAL LOST") != std::string::npos,
        "log shows latched IR reason after LOW");
  bool leftSeen = false, rightSeen = false;
  for (size_t i = 0; i < states.size(); ++i) {
    leftSeen = leftSeen || states[i].mask == 6;
    rightSeen = rightSeen || states[i].mask == 9;
    if (states[i].mask != 6 && states[i].mask != 9) continue;
    check(i + 1 < states.size() && states[i + 1].mask == 0,
          "T12 GPIO: each pivot ends in all motor outputs LOW");
    check(states[i + 1].at - states[i].at <= robot::kTurnMaxUs,
          "T12 GPIO: each pivot stays within the maximum turn duration");
    if (i + 2 < states.size())
      check(states[i + 2].at - states[i + 1].at >= robot::kSettleUs,
            "T12 GPIO: no new motion before settling");
  }
  check(leftSeen && rightSeen, "T06/T07 GPIO: both opposite-wheel turn patterns observed");
  std::puts("PASS: main startup, T04/T05/T26/T29 motor GPIO and nonblocking IR");
}