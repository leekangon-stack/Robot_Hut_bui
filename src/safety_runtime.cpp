#include "safety_runtime.hpp"
#include <Arduino.h>
#include "robot_mode.hpp"
#ifdef ARDUINO_ARCH_ESP32
#include <esp_timer.h>
#endif

namespace robot {
namespace {
constexpr uint8_t kIrPin = 16;

// Floor IR level as the safety layer sees it. ROBOT_IR_ENABLED 0 (robot_mode.hpp, temporary
// while the LM393 is broken): always "floor seen".
bool irHigh() {
#if ROBOT_IR_ENABLED
  return digitalRead(kIrPin) == HIGH;
#else
  return false;
#endif
}
constexpr uint8_t kMotorPins[] = {4, 5, 6, 7};

void writeMotion(Motion motion) {
  int in1 = LOW, in2 = LOW, in3 = LOW, in4 = LOW;
  switch (motion) {
    case Motion::Forward: in1 = HIGH; in3 = HIGH; break;
    case Motion::Reverse: in2 = HIGH; in4 = HIGH; break;
    case Motion::TurnLeft: in2 = HIGH; in3 = HIGH; break;
    case Motion::TurnRight: in1 = HIGH; in4 = HIGH; break;
    case Motion::Stop: break;
  }
#if ROBOT_LEFT_MOTOR_REVERSED
  // Left motor (IN1/IN2) wired reversed since the new motors of 18/12: swap its two inputs.
  const int leftA = in1;
  in1 = in2;
  in2 = leftA;
#endif
  // Remove the previous direction before enabling a new direction.
  for (uint8_t pin : kMotorPins) digitalWrite(pin, LOW);
  digitalWrite(4, in1);
  digitalWrite(5, in2);
  digitalWrite(6, in3);
  digitalWrite(7, in4);
}

// Forward only: one wheel off (its forward input LOW, the other one is LOW already) or both on.
void writeForwardCut(WheelCut cut) {
#if ROBOT_LEFT_MOTOR_REVERSED
  constexpr uint8_t leftForward = 5;
#else
  constexpr uint8_t leftForward = 4;
#endif
  constexpr uint8_t rightForward = 6;
  digitalWrite(leftForward, cut == WheelCut::Left ? LOW : HIGH);
  digitalWrite(rightForward, cut == WheelCut::Right ? LOW : HIGH);
}
}  // namespace

void SafetyRuntime::begin() {
  if (initialized_) return;
  for (uint8_t pin : kMotorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  pinMode(kIrPin, INPUT_PULLUP);
  interlock_.observeIr(irHigh(), Motion::Stop, micros());
  initialized_ = true;
#ifdef ARDUINO_ARCH_ESP32
  esp_timer_create_args_t args{};
  args.callback = [](void* owner) { static_cast<SafetyRuntime*>(owner)->serviceWatchdog(); };
  args.arg = this;
  args.name = "motor_guard";
  esp_timer_handle_t timer = nullptr;
  if (esp_timer_create(&args, &timer) != ESP_OK) {
    timedOut_ = true;
  } else if (esp_timer_start_periodic(timer, 5000) != ESP_OK) {
    esp_timer_delete(timer);
    timedOut_ = true;
  }
#endif
}
void SafetyRuntime::apply(Decision result) {
  if (result.motion != applied_) {
    writeMotion(result.motion);  // both wheels as the motion says: ends a cut too
    applied_ = result.motion;
    if (cut_ != WheelCut::None) cutUs_ = micros();
    cut_ = WheelCut::None;
  }
}
// Called with mux_ held, only while applied_ is Forward.
void SafetyRuntime::setCut(WheelCut cut) {
  if (cut == cut_) return;
  writeForwardCut(cut);
  cut_ = cut;
  cutUs_ = micros();
}
void SafetyRuntime::trim(WheelCut wanted) {
  portENTER_CRITICAL(&mux_);
  if (applied_ == Motion::Forward) {
    const uint32_t since = micros() - cutUs_;
    if (cut_ == WheelCut::None) {
      if (wanted != WheelCut::None && since >= kTrimMinDriveUs) setCut(wanted);
    } else if (wanted != cut_ || since >= kTrimMaxCutUs) {
      setCut(WheelCut::None);  // never straight from one wheel to the other
    }
  }
  portEXIT_CRITICAL(&mux_);
}
// Called with mux_ held by either the control loop or the timer task.
Decision SafetyRuntime::guardLocked() {
  // A cliff back-off is driven and time-limited by the interlock itself (also from this 5 ms
  // timer), so the 50 ms command renewal and planner deadlines do not apply to it.
  const bool backingOff = interlock_.recovering();
  if (!backingOff && applied_ != Motion::Stop && micros() - renewedUs_ >= 50000u) timedOut_ = true;
  if (!backingOff && bounded_ && applied_ != Motion::Stop &&
      static_cast<int32_t>(micros() - deadlineUs_) >= 0) deadlineExpired_ = true;
  interlock_.observeIr(irHigh(), applied_, micros());
  if (interlock_.recovering()) {  // planner motion / deadline end with the back-off
    bounded_ = false;
    deadlineExpired_ = false;
  }
  Decision result = interlock_.decide(applied_);
  if (timedOut_ && (result.reason == StopReason::None || result.reason == StopReason::CliffRecovery ||
                    result.reason == StopReason::FloorWait))
    result = {Motion::Stop, StopReason::ControlTimeout};
  if (deadlineExpired_ && result.reason == StopReason::None)
    result = {Motion::Stop, StopReason::Settling};
  apply(result);
  if (cut_ != WheelCut::None && micros() - cutUs_ >= kTrimMaxCutUs) setCut(WheelCut::None);
  return result;
}
void SafetyRuntime::serviceWatchdog() {
  portENTER_CRITICAL(&mux_);
  guardLocked();
  portEXIT_CRITICAL(&mux_);
}
Decision SafetyRuntime::observeIr() {
  if (!initialized_) begin();
  portENTER_CRITICAL(&mux_);
  const auto result = guardLocked();
  portEXIT_CRITICAL(&mux_);
  return result;
}
Decision SafetyRuntime::tick(Motion requested, StopReason inhibit) {
  return tick(requested, inhibit, micros(), false, 0);
}
Decision SafetyRuntime::tick(Motion requested, StopReason inhibit, uint32_t issuedUs,
                             bool bounded, uint32_t deadlineUs) {
  if (!initialized_) begin();
  portENTER_CRITICAL(&mux_);
  auto result = guardLocked();
  const uint32_t now = micros();
  const bool stopping = requested == Motion::Stop || inhibit != StopReason::None;
  if (result.reason == StopReason::None || result.reason == StopReason::Settling) {
    if (stopping) {
      deadlineExpired_ = false;
      bounded_ = false;
      result = {Motion::Stop, inhibit};
    } else if (now - issuedUs >= 50000u) {
      timedOut_ = true;
      result = {Motion::Stop, StopReason::ControlTimeout};
    } else if (deadlineExpired_ || (bounded && static_cast<int32_t>(now - deadlineUs) >= 0)) {
      deadlineExpired_ = true;
      result = {Motion::Stop, StopReason::Settling};
    } else {
      // Repeated updates for one segment must not extend its absolute deadline.
      if (bounded_ && bounded && applied_ == requested &&
          static_cast<int32_t>(deadlineUs - deadlineUs_) > 0) deadlineUs = deadlineUs_;
      bounded_ = bounded;
      deadlineUs_ = deadlineUs;
      renewedUs_ = issuedUs;
      result = {requested, StopReason::None};
    }
    apply(result);
  } else if (result.reason == StopReason::CliffRecovery && now - issuedUs < 50000u) {
    renewedUs_ = issuedUs;  // the loop is alive; its own request is ignored while backing off
  }
  portEXIT_CRITICAL(&mux_);
  return result;
}
bool SafetyRuntime::cliffRecovering() {
  portENTER_CRITICAL(&mux_);
  const bool r = interlock_.recovering();
  portEXIT_CRITICAL(&mux_);
  return r;
}
bool SafetyRuntime::takeCliff() {
  portENTER_CRITICAL(&mux_);
  const bool r = interlock_.takeCliff();
  portEXIT_CRITICAL(&mux_);
  return r;
}
IrFaultWhy SafetyRuntime::irFaultWhy() {
  portENTER_CRITICAL(&mux_);
  const IrFaultWhy r = interlock_.faultWhy();
  portEXIT_CRITICAL(&mux_);
  return r;
}
void SafetyRuntime::setParked(bool parked) {
  portENTER_CRITICAL(&mux_);
  interlock_.setParked(parked);
  portEXIT_CRITICAL(&mux_);
}
bool SafetyRuntime::irReleasable() {
  portENTER_CRITICAL(&mux_);
  const bool r = interlock_.releasable();
  portEXIT_CRITICAL(&mux_);
  return r;
}
bool SafetyRuntime::releaseIr() {
  portENTER_CRITICAL(&mux_);
  const bool r = interlock_.release();
  portEXIT_CRITICAL(&mux_);
  return r;
}
uint16_t SafetyRuntime::cliffs() {
  portENTER_CRITICAL(&mux_);
  const uint16_t r = interlock_.cliffs();
  portEXIT_CRITICAL(&mux_);
  return r;
}
uint32_t SafetyRuntime::lastCliffBackOffUs() {
  portENTER_CRITICAL(&mux_);
  const uint32_t r = interlock_.lastBackOffUs();
  portEXIT_CRITICAL(&mux_);
  return r;
}
}  // namespace robot
