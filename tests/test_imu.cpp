#include "Wire.h"
#include "imu_runtime.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
uint32_t lcg = 12345;
int noise(int amplitude) {
  lcg = lcg * 1664525u + 1013904223u;
  return static_cast<int>((lcg >> 16) % (2u * amplitude + 1u)) - amplitude;
}
struct Sim {
  ImuRuntime imu;
  uint32_t now;
  int bias = 300, amplitude = 3;
  explicit Sim(uint32_t origin = 0) : now(origin) {
    wiremock::state = wiremock::State();
    imu.begin(now);
  }
  // `rate` in dps is added to the offset; time advances in 1 ms steps like the real loop.
  void run(uint32_t us, float rate = 0) {
    for (uint32_t t = 0; t < us; t += 1000) {
      wiremock::state.gyroZ = static_cast<int16_t>(bias + rate * kGyroLsbPerDps + noise(amplitude));
      imu.poll(now);
      now += 1000;
    }
  }
};
int main() {
  {  // Nothing at 0x68: the robot must carry on without yaw.
    wiremock::state = wiremock::State();
    wiremock::state.present = false;
    ImuRuntime imu;
    imu.begin(0);
    for (uint32_t t = 0; t < 2000000; t += 1000) imu.poll(t);
    check(imu.status() == ImuStatus::Missing && !imu.ready(), "missing sensor reports Missing");
    check(imu.report().status == ImuStatus::Missing && imu.report().yawDeg == 0, "report without sensor");
  }
  {  // Configuration written to the sensor, pins, clock and a short timeout.
    Sim s;
    const auto& st = wiremock::state;
    check(st.sda == 17 && st.scl == 18, "I2C uses SDA=GPIO17 and SCL=GPIO18");
    check(st.clock == 400000u && st.timeoutMs <= 10, "400 kHz and a short bus timeout");
    check(st.regs[0x6B] == 0x01 && st.regs[0x1B] == 0x08 && st.regs[0x1A] == 0x04 &&
          st.regs[0x19] == 0x00, "wake-up, +-500 dps, 21 Hz filter, 1 kHz sampling");
    check(s.imu.status() == ImuStatus::Calibrating && s.imu.whoAmI() == 0x68, "starts calibrating");
  }
  {  // A clone with another WHO_AM_I still works.
    wiremock::state = wiremock::State();
    wiremock::state.whoAmI = 0x70;
    ImuRuntime imu;
    imu.begin(0);
    check(imu.status() == ImuStatus::Calibrating && imu.whoAmI() == 0x70, "other WHO_AM_I accepted");
  }
  {  // Calibration inside the 5 s hold, then no drift while standing still.
    Sim s;
    s.run(3400000);
    check(s.imu.status() == ImuStatus::Calibrating, "still calibrating before 3.5 s");
    s.run(400000);
    check(s.imu.ready(), "ready before the 5 s boot hold ends");
    check(near(s.imu.tracker().biasDps(), 300 / kGyroLsbPerDps, 0.05f), "offset measured");
    s.run(60000000);
    check(std::fabs(s.imu.yawDeg()) < 0.5f, "no drift over one minute standing still");
  }
  {  // Turning: +90 dps for 1 s is +90 degrees; -90 dps brings it back.
    Sim s;
    s.run(4000000);
    check(s.imu.ready(), "ready");
    s.run(1000000, 90.0f);
    check(near(s.imu.yawDeg(), 90.0f, 1.0f), "left turn measured as about +90 degrees");
    s.run(1000000, 0);
    check(near(s.imu.yawDeg(), 90.0f, 1.0f), "yaw holds while standing still");
    s.run(1000000, -90.0f);
    check(near(s.imu.yawDeg(), 0.0f, 1.5f), "right turn brings it back");
  }
  {  // Gap in polling (loop stall) is clamped.
    Sim s;
    s.run(4000000);
    const auto before = s.imu.yawDeg();
    s.now += 200000;
    wiremock::state.gyroZ = static_cast<int16_t>(s.bias + 10 * kGyroLsbPerDps);
    s.imu.poll(s.now);
    check(s.imu.tracker().gaps() == 1 && near(s.imu.yawDeg() - before, 0.5f, 0.1f),
          "a 200 ms stall is clamped to 50 ms");
  }
  {  // micros() rollover during calibration.
    Sim s(0xffffffffu - 2000000u);
    s.run(4500000);
    check(s.imu.ready(), "calibration survives micros rollover");
    s.run(1000000, 90.0f);
    check(near(s.imu.yawDeg(), 90.0f, 1.0f), "turn measured across rollover");
  }
  {  // Moving during every calibration: retried, then refuse to trust the yaw after 3 attempts.
    Sim s;
    s.amplitude = 3000;
    check(s.imu.calibrationAttempt() == 1, "first calibration attempt");
    s.run(4500000);
    check(s.imu.status() == ImuStatus::Calibrating && s.imu.calibrationAttempt() == 2,
          "noisy first calibration rejected and retried");
    s.run(4500000);  // 9 s
    check(s.imu.status() == ImuStatus::Calibrating && s.imu.calibrationAttempt() == 3,
          "second failure: third attempt still calibrating at 9 s");
    check(!s.imu.ready() && s.imu.report().yawDeg == 0, "no yaw while recalibrating");
    s.run(2000000);  // 11 s
    check(s.imu.status() == ImuStatus::CalibrationFailed && !s.imu.ready() &&
          s.imu.calibrationAttempt() == kImuMaxCalAttempts, "noisy calibration rejected after 3 attempts");
    check(s.imu.report().yawDeg == 0, "no yaw reported after a failed calibration");
    s.amplitude = 3;
    s.run(5000000);
    check(s.imu.status() == ImuStatus::CalibrationFailed, "CalibrationFailed stays until reset");
  }
  {  // Bumped during the first calibration only: the retry succeeds.
    Sim s;
    s.amplitude = 3000;
    s.run(3600000);  // first attempt ends noisy at 3.5 s
    check(s.imu.status() == ImuStatus::Calibrating && s.imu.calibrationAttempt() == 2, "retrying");
    s.amplitude = 3;
    s.run(3000000);  // 6.6 s: second attempt still running (ends ~7.0 s)
    check(s.imu.status() == ImuStatus::Calibrating, "second attempt takes the full settle + calibrate time");
    s.run(600000);
    check(s.imu.ready() && s.imu.calibrationAttempt() == 2, "ready after the second attempt");
    check(near(s.imu.tracker().biasDps(), 300 / kGyroLsbPerDps, 0.05f), "offset from the quiet attempt");
    s.run(1000000, 90.0f);
    check(near(s.imu.yawDeg(), 90.0f, 1.0f), "turn measured after a recalibration");
  }
  {  // Sensor disappears.
    Sim s;
    s.run(4000000);
    wiremock::state.failReads = 3;
    s.run(100000);
    check(s.imu.ready(), "isolated read failures are tolerated");
    wiremock::state.failAllReads = true;
    s.run(300000);
    check(s.imu.ready() && s.imu.reinits() >= 1, "v1.4: the I2C bus is restarted before giving up");
    s.run(400000);
    check(s.imu.status() == ImuStatus::Lost && !s.imu.ready(), "sensor reported lost after repeated failures");
    check(s.imu.reinits() == kImuMaxReinits, "v1.4: lost only after kImuMaxReinits restarts");
    wiremock::state.failAllReads = false;
  }
  {  // v1.4: the bus hangs for ~125 ms (25 reads), one restart brings the sensor back.
    Sim s;
    s.run(4000000);
    const unsigned ends = wiremock::state.ends;
    wiremock::state.failReads = 25;
    s.run(300000);
    check(s.imu.ready() && s.imu.reinits() == 1 && wiremock::state.ends == ends + 1,
          "v1.4: one bus restart, the MPU stays usable");
    s.run(1000000, 90.0f);
    check(s.imu.ready(), "v1.4: yaw keeps being measured after the restart");
  }
  std::puts("PASS: MPU6050 setup, boot calibration, turn measurement, stalls, rollover and failures, v1.4 bus restart");
}
