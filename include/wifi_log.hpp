#pragma once
#include <cstddef>
#include "robot_mode.hpp"
#if ROBOT_WIFI_LOG
#include "remote_control.hpp"
#endif

namespace robot {
#if ROBOT_WIFI_LOG
// Starts the WiFi access point + log web page in a task on core 0 (the robot loop runs on
// core 1). Returns at once: WiFi start-up never delays setup() or the loop.
void wifiLogBegin();
// Copies one complete log line into the 32 KB history. Never blocks (a few microseconds
// under a spinlock); old lines are forgotten when it is full.
void wifiLogWrite(const char* text, std::size_t length);
// Phone control (2026-11-29, remote_control.hpp). The web task fills the inbox from the page's
// buttons; the loop copies it each pass (a few microseconds under a spinlock, never waits).
void wifiRemoteRead(RemoteInbox& out);
// The loop publishes what the page shows (status line, lane, time left...).
void wifiRemotePublish(const RemoteStatus& status);
// Run time limit chosen on the page, kept in the ESP32 flash (NVS). Read once in setup();
// `fallback` when nothing was saved yet. The page's choice is saved by the web task.
uint8_t wifiRemoteLoadMinutes(uint8_t fallback);
#endif
}  // namespace robot
