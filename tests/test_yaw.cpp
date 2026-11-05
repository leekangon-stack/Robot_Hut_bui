#include "yaw_tracker.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace robot;
void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
void calibrate(YawTracker& t, int16_t raw, int n = 300) {
  t.beginCalibration();
  for (int i = 0; i < n; ++i) t.addCalibrationSample(raw);
}
int main() {
  // Angle differences wrap into (-180, 180].
  check(near(angleDiffDeg(10, 350), 20, 1e-3f), "10 is 20 degrees left of 350");
  check(near(angleDiffDeg(350, 10), -20, 1e-3f), "350 is 20 degrees right of 10");
  check(near(angleDiffDeg(180, 0), 180, 1e-3f), "half turn is +180");
  check(near(angleDiffDeg(-180, 0), 180, 1e-3f), "-180 wraps to +180");
  check(near(angleDiffDeg(190, 0), -170, 1e-3f), "190 is 170 degrees right");
  check(near(angleDiffDeg(720, 0), 0, 1e-3f), "full turns wrap away");
  check(near(angleDiffDeg(0, 0), 0, 1e-6f), "zero difference");

  // Calibration acceptance.
  YawTracker t;
  t.beginCalibration();
  for (uint32_t i = 0; i + 1 < kImuMinCalSamples; ++i) t.addCalibrationSample(10);
  check(!t.finishCalibration(), "too few calibration samples are rejected");
  calibrate(t, 500);
  check(t.finishCalibration() && near(t.biasDps(), 500 / kGyroLsbPerDps, 1e-3f),
        "quiet gyro with a plausible offset is accepted and the offset measured");
  calibrate(t, 3000);  // 45.8 dps offset
  check(!t.finishCalibration(), "implausible offset is rejected");
  t.beginCalibration();
  for (int i = 0; i < 300; ++i) t.addCalibrationSample(i % 2 ? 1000 : -1000);
  check(!t.finishCalibration(), "a noisy gyro (robot moving) is rejected");

  // Updates are ignored until a calibration succeeded.
  YawTracker raw;
  raw.update(5000, 0);
  raw.update(5000, 1000000);
  check(raw.yawDeg() == 0 && !raw.calibrated(), "no integration without calibration");

  // Sign and scale: +10 dps for one second is +10 degrees (left turn is positive).
  calibrate(t, 0);
  check(t.finishCalibration(), "zero offset accepted");
  uint32_t now = 1000;
  t.update(0, now);
  for (int i = 0; i < 200; ++i) { now += 5000; t.update(655, now); }
  check(near(t.yawDeg(), 10.0f, 0.05f), "10 dps for 1 s gives +10 degrees");
  for (int i = 0; i < 200; ++i) { now += 5000; t.update(-655, now); }
  check(near(t.yawDeg(), 0.0f, 0.05f), "turning back returns to zero");

  // Dead band: a tiny constant rate never builds up drift.
  calibrate(t, 0);
  t.finishCalibration();
  now = 0;
  t.update(0, now);
  for (int i = 0; i < 20000; ++i) { now += 5000; t.update(5, now); }  // 0.076 dps for 100 s
  check(t.yawDeg() == 0, "rates inside the dead band add no drift");

  // A long gap is clamped and counted, not integrated as a huge step.
  calibrate(t, 0);
  t.finishCalibration();
  t.update(0, 0);
  t.update(655, 5000);
  const auto before = t.yawDeg();
  t.update(655, 5000 + 400000);  // 400 ms stall
  check(t.gaps() == 1, "stall is counted");
  check(near(t.yawDeg() - before, 10.0f * 0.05f, 1e-3f), "stall is integrated with the clamped step only");

  // micros() rollover.
  calibrate(t, 0);
  t.finishCalibration();
  now = 0xffffffffu - 500000u;
  t.update(0, now);
  for (int i = 0; i < 200; ++i) { now += 5000; t.update(655, now); }
  check(near(t.yawDeg(), 10.0f, 0.05f), "integration survives micros rollover");
  std::puts("PASS: yaw integration, calibration acceptance, dead band, gaps, rollover, angle wrap");
}
