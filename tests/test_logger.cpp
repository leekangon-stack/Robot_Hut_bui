#include "Arduino.h"
#include "status_logger.hpp"
#include <cstdio>
#include <cstdlib>
#include <string>
using namespace robot;
HardwareSerial Serial;
std::string output;
std::string mirrored;
int mirrorCalls = 0;
void mirror(const char* text, size_t length) { mirrored.append(text, length); ++mirrorCalls; }
int room = 64;
void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::availableForWrite() { return room; }
size_t HardwareSerial::write(const uint8_t* data, size_t size) {
  output.append(reinterpret_cast<const char*>(data), size);
  return size;
}
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
int main() {
  RangeBank bank;
  StatusLogger logger;
  const Decision decision{Motion::Stop, StopReason::RangeInitializing};
  for (int i = 0; i < 20; ++i) logger.poll(bank, decision, false, 1000);
  const size_t bytes = output.size();
  logger.poll(bank, decision, false, 2000);
  check(output.size() == bytes, "M5: unchanged status does not repeat event");
  for (int i = 0; i < 20; ++i) logger.poll(bank, decision, false, 500000);
  check(output.find("L=?/MISSING") != std::string::npos,
        "M5: invalid distance not printed as old numeric value");
  room = 0;
  const size_t blockedBytes = output.size();
  for (int i = 0; i < 20; ++i) logger.poll(bank, decision, true, 1000000);
  check(output.size() == blockedBytes, "M5: serial with no room never writes/waits");
  room = 64;
  output.clear();
  RangeBank transient;
  transient.requireReady(0);
  StatusLogger events;
  const Decision recovering{Motion::Stop, StopReason::RangeRecovering};
  transient.record(0, {RangeKind::NoRise, 0, 0}, 30000);
  for (int i = 0; i < 10; ++i) events.poll(transient, recovering, false, 30000);
  transient.record(0, {RangeKind::NoFall, 0, 65000}, 95000);
  events.poll(transient, recovering, false, 95000);
  transient.record(0, {RangeKind::Valid, 50, 130000}, 133000);
  for (int i = 0; i < 20; ++i) events.poll(transient, recovering, false, 133000);
  check(output.find("NO_FALL") != std::string::npos,
        "M5: transient error while health unchanged is recorded before snapshot");
  output.clear();
  RangeBank distances;
  distances.record(0, {RangeKind::Valid, 50, 1000}, 2000);
  distances.record(1, {RangeKind::Valid, 35, 3000}, 4000);
  distances.record(2, {RangeKind::Valid, 60, 5000}, 6000);
  StatusLogger captured;
  room = 0;
  captured.poll(distances, {Motion::Forward, StopReason::None}, false, 7000,
                DrivePhase::Running);
  distances.record(1, {RangeKind::Valid, 20, 8000}, 9000);
  room = 64;
  for (int i = 0; i < 50; ++i)
    captured.poll(distances, {Motion::Stop, StopReason::PathBlocked}, false,
                  10000, DrivePhase::Assess);
  check(output.find("MOTOR=FORWARD STOP=NONE L=50.0cm C=35.0cm R=60.0cm IR=0")
          != std::string::npos,
        "CV04: event keeps decision-time distances even when serial drains later");
  output.clear();
  StatusLogger turning;
  for (int i = 0; i < 40; ++i)
    turning.poll(distances, {Motion::Stop, StopReason::Settling}, false, 10000,
                 DrivePhase::Settling, Motion::TurnLeft, 2);
  check(output.find("DIR=TURN_LEFT TURNS=2") != std::string::npos,
        "CV05: state event exposes retained avoidance direction and segment count");
  output.clear();
  StatusLogger reversing;
  for (int i = 0; i < 40; ++i)
    reversing.poll(distances, {Motion::Reverse, StopReason::None}, false, 10000,
                   DrivePhase::Reversing);
  check(output.find("NAV=REVERSING MOTOR=REVERSE") != std::string::npos,
        "reverse motion and navigation have readable log labels");
  check(std::string(stopReasonName(StopReason::ReverseLimit)).find("RESET REQUIRED") !=
        std::string::npos, "reverse retry limit explains reset requirement");
  output.clear();
  StatusLogger side;
  for (int i = 0; i < 40; ++i)
    side.poll(distances, {Motion::Stop, StopReason::SideBlocked}, false, 10000,
              DrivePhase::SideBlocked);
  check(output.find("NAV=SIDE_BLOCKED MOTOR=STOP STOP=SIDE_BLOCKED") != std::string::npos,
        "side stop explains why motors are held stopped");
  output.clear();
  StatusLogger pinned;
  for (int i = 0; i < 40; ++i)
    pinned.poll(distances, {Motion::TurnLeft, StopReason::None}, false, 10000,
                DrivePhase::TurningLeft, Motion::TurnLeft, 1, 0x06);
  check(output.find("PINS=0110") != std::string::npos,
        "log exposes real motor pin levels (left pivot = GPIO5 and GPIO6 HIGH)");
  // YAW: angle when the MPU is ready, otherwise the reason it is unavailable.
  output.clear();
  StatusLogger yawReady;
  ImuReport ready;
  ready.status = ImuStatus::Ready;
  ready.yawDeg = -12.34f;
  for (int i = 0; i < 40; ++i)
    yawReady.poll(distances, {Motion::Stop, StopReason::Settling}, false, 10000,
                  DrivePhase::Settling, Motion::Stop, 0, 0, ready);
  check(output.find("YAW=-12.3\n") != std::string::npos, "log shows the yaw angle when the MPU is ready");
  output.clear();
  StatusLogger yawMissing;
  for (int i = 0; i < 40; ++i)
    yawMissing.poll(distances, {Motion::Stop, StopReason::Settling}, false, 10000,
                    DrivePhase::Settling);
  check(output.find("YAW=?MISSING\n") != std::string::npos, "log says why yaw is unavailable");
  output.clear();
  StatusLogger yawCal;
  ImuReport calibrating;
  calibrating.status = ImuStatus::Calibrating;
  for (int i = 0; i < 40; ++i)
    yawCal.poll(distances, {Motion::Stop, StopReason::Settling}, false, 10000,
                DrivePhase::Settling, Motion::Stop, 0, 0, calibrating);
  check(output.find("YAW=?CAL\n") != std::string::npos, "log shows calibration in progress");
  // Longest realistic state line must still end with a newline (no truncation).
  output.clear();
  RangeBank broken;
  for (uint8_t ch = 0; ch < 3; ++ch) broken.record(ch, {RangeKind::OutOfRange, 0, 1000}, 2000);
  StatusLogger longest;
  ImuReport failed;
  failed.status = ImuStatus::CalibrationFailed;
  for (int i = 0; i < 120; ++i)
    longest.poll(broken, {Motion::TurnRight, StopReason::NoFloorOrIrSignalLost}, true, 4000000000u,
                 DrivePhase::SideBlocked, Motion::TurnRight, 255, 0x0f, failed);
  check(output.find("PINS=1111 YAW=?CAL_FAIL\n") != std::string::npos,
        "the longest log line is not truncated");
    {  // ZZ notes: sent whole, between status lines, never interleaved; queue of 4
    output.clear();
    room = 64;
    RangeBank nb;
    StatusLogger nl;
    const Decision nd{Motion::Stop, StopReason::RangeInitializing};
    check(nl.note("ZZ t=1 phase=LANE\n") && nl.note("ZZ t=2 phase=TURN\n"), "notes accepted");
    check(nl.note("ZZ 3\n") && nl.note("ZZ 4\n") && !nl.note("ZZ 5\n"), "note queue holds 4");
    for (uint32_t t = 0; t < 2000000u; t += 1000u) nl.poll(nb, nd, false, t);
    check(output.find("ZZ t=1 phase=LANE\nZZ t=2 phase=TURN\nZZ 3\nZZ 4\n") != std::string::npos,
          "notes printed whole and in order");
    room = 0;
    check(nl.note("ZZ blocked\n"), "note accepted while port is full");
    for (uint32_t t = 2000000u; t < 2100000u; t += 1000u) nl.poll(nb, nd, false, t);
    room = 64;
    for (uint32_t t = 2100000u; t < 3000000u; t += 1000u) nl.poll(nb, nd, false, t);
    check(output.find("ZZ blocked\n") != std::string::npos, "note sent once the port drains");
  }
  {
    // WiFi mirror: every line copied once and whole, also while Serial is full.
    RangeBank mb;
    StatusLogger ml;
    ml.setMirror(mirror);
    const Decision md{Motion::Stop, StopReason::RangeInitializing};
    output.clear();
    room = 64;
    ml.note("ZZ wifi\n");
    for (uint32_t t = 3000000u; t < 4100000u; t += 1000u) ml.poll(mb, md, false, t);
    check(mirrored.find("ZZ wifi\n") != std::string::npos, "note mirrored");
    check(mirrored.find("FW=") != std::string::npos, "FW line mirrored");
    check(mirrored == output, "mirror gets exactly what Serial got, each line once");
    const int calls = mirrorCalls;
    room = 0;
    ml.note("ZZ full\n");
    for (uint32_t t = 4100000u; t < 4200000u; t += 1000u) ml.poll(mb, md, false, t);
    check(mirrorCalls == calls + 1 && mirrored.find("ZZ full\n") != std::string::npos,
          "line mirrored once while Serial is full, not repeated every poll");
  }
  std::puts("PASS: M5 bounded nonblocking events and snapshots");
}
