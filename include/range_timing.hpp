#pragma once
#include <cstdint>
namespace robot {
constexpr uint32_t kTriggerGapUs = 65000UL;
constexpr uint32_t kEchoDeadlineUs = 30000UL;
constexpr uint32_t kFreshAgeUs = 500000UL;
constexpr uint32_t kRecoveryWindowUs = 2000000UL;
}  // namespace robot
