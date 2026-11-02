#include "boot_drive.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
void confirm(RangeBank& bank, uint32_t start, float left = 50, float center = 50,
             float right = 50) {
  const float cm[] = {left, center, right};
  for (uint8_t n = 0; n < 3; ++n) {
    for (uint8_t i = 0; i < 3; ++i) {
      const uint32_t t = start + n * 195000 + i * 65000;
      bank.record(i, {RangeKind::Valid, cm[i], t}, t + 3000);
    }
  }
}
int main() {
  RangeBank ranges;
  BootDrive drive(ranges);
  drive.begin(0);
  confirm(ranges, 4300000);
  check(drive.tick(false, 4999999).motion == Motion::Stop,
        "T01: wheels must remain stopped just before five seconds");
  check(drive.tick(false, 5000000).motion == Motion::Forward,
        "T01: fresh confirmed clear path starts at five seconds");
  check(drive.tick(true, 5001000).reason == StopReason::NoFloorOrIrSignalLost,
        "T02: IR overrides running request immediately");
  check(drive.tick(false, 5002000).motion == Motion::Stop,
        "T28: LOW after IR fault must not start again");
  RangeBank early(true);
  BootDrive earlyDrive(early);
  earlyDrive.begin(0);
  confirm(early, 0);
  early.record(0, {RangeKind::NoRise, 0, 1000000}, 1030000);
  early.poll(3500000);
  confirm(early, 4300000);
  check(earlyDrive.tick(false, 5000000).motion == Motion::Forward,
        "T31: fault during startup must not expire recovery before five seconds");
  RangeBank hyst;
  BootDrive hysteresis(hyst);
  hysteresis.begin(0);
  confirm(hyst, 4300000, 50, 35, 50);
  check(hysteresis.tick(false, 5000000).motion == Motion::Forward,
        "front exactly35 and sides above15 permit start");
  hyst.record(1, {RangeKind::Valid, 32, 5001000}, 5004000);
  check(hysteresis.tick(false, 5004000).motion == Motion::Forward,
        "running continues at32cm rather than using start threshold");
  hyst.record(1, {RangeKind::Valid, 30, 5005000}, 5008000);
  check(hysteresis.tick(false, 5008000).motion == Motion::Stop,
        "minimum guard: front exactly30 stops running");
  hyst.record(1, {RangeKind::Valid, 35, 5010000}, 5013000);
  check(hysteresis.tick(false, 5013000).motion == Motion::Stop,
        "post-stop assessment waits for new samples on all channels");
  confirm(hyst, 5020000, 50, 35, 50);
  check(hysteresis.tick(false, 5543000).motion == Motion::Forward,
        "fresh clear samples after stop permit assessed start");
  for (float side : {15.0f, 15.1f}) {
    RangeBank sideBank(true);
    BootDrive sideDrive(sideBank);
    sideDrive.begin(0);
    confirm(sideBank, 4300000, side, 35, side);
    check(sideDrive.tick(false, 5000000).motion ==
          (side == 15.0f ? Motion::Stop : Motion::Forward),
          "T01: side exactly15 blocks, above15 permits start");
  }
  RangeBank blocked(true);
  BootDrive blockedDrive(blocked);
  blockedDrive.begin(0);
  confirm(blocked, 4300000, 50, 34.9f, 50);
  check(blockedDrive.tick(false, 5000000).reason == StopReason::PathBlocked,
        "T03 partial: front below35 never starts or turns in CV03");
  RangeBank missing(true);
  BootDrive waiting(missing);
  waiting.begin(0);
  check(waiting.tick(false, 4999999).reason == StopReason::BootWait,
        "T31: unavailable sensors keep boot hold before deadline");
  check(waiting.tick(false, 5000000).reason == StopReason::RangeRecovering,
        "T31: unavailable sensors enter recovery at5s");
  check(waiting.tick(false, 6999999).reason == StopReason::RangeRecovering,
        "T31: recovery has full two seconds after boot hold");
  check(waiting.tick(false, 7000000).reason == StopReason::SensorWait,
        "no recovery by7s waits for automatic sensor retry");
  confirm(missing, 7100000);
  check(waiting.tick(false, 7623000).motion == Motion::Stop,
        "sensor retry requires new confirmation window before auto-start");
  RangeBank recovered(true);
  BootDrive recovery(recovered);
  recovery.begin(0);
  recovery.tick(false, 5000000);
  confirm(recovered, 5100000);
  check(recovery.tick(false, 5623000).motion == Motion::Stop,
        "successful recovery starts stopped settling interval");
  confirm(recovered, 5830000);
  check(recovery.tick(false, 6353000).motion == Motion::Forward,
        "fresh settled recovery resumes without reset");
  RangeBank irBank(true);
  BootDrive held(irBank);
  held.begin(0);
  check(held.tick(true, 100000).reason == StopReason::NoFloorOrIrSignalLost,
        "T02: IR is monitored during initial5s");
  confirm(irBank, 4300000);
  held.begin(4990000);
  check(held.tick(false, 5000000).motion == Motion::Stop,
        "T28: rebegin does not reset IR latch");
  RangeBank restartedBank(true);
  BootDrive restarted(restartedBank);
  restarted.begin(9000000);
  confirm(restartedBank, 13300000);
  check(restarted.tick(false, 13999999).motion == Motion::Stop,
        "T27/T28: new boot gets full new5s hold");
  check(restarted.tick(false, 14000000).motion == Motion::Forward,
        "T27/T28: new boot starts only after its own hold");
  RangeBank wrapBank(true);
  BootDrive wrapDrive(wrapBank);
  const uint32_t start = 0xffff0000u;
  wrapDrive.begin(start);
  confirm(wrapBank, start + 4300000u);
  check(wrapDrive.tick(false, start + 4999999u).motion == Motion::Stop &&
        wrapDrive.tick(false, start + 5000000u).motion == Motion::Forward,
        "five-second hold survives micros rollover");
  RangeBank missedRecovery(true);
  BootDrive recheck(missedRecovery);
  recheck.begin(0);
  confirm(missedRecovery, 4300000);
  recheck.tick(false, 5000000);
  missedRecovery.record(1, {RangeKind::NoRise, 0, 5010000}, 5040000);
  confirm(missedRecovery, 5100000, 50, 30, 50);
  check(recheck.tick(false, 5623000).motion == Motion::Stop,
        "recovery between controller calls must reapply35cm start threshold");
  std::puts("PASS: T01/T02/T27/T28/T31 boot, IR, recovery and minimum motion guards");
}
