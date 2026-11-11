#pragma once
#include <cstddef>
#include "robot_mode.hpp"

namespace robot {
#if ROBOT_WIFI_LOG
// Starts the WiFi access point + log web page in a task on core 0 (the robot loop runs on
// core 1). Returns at once: WiFi start-up never delays setup() or the loop.
void wifiLogBegin();
// Copies one complete log line into the 32 KB history. Never blocks (a few microseconds
// under a spinlock); old lines are forgotten when it is full.
void wifiLogWrite(const char* text, std::size_t length);
#endif
}  // namespace robot
