#include "wifi_log.hpp"
#if ROBOT_WIFI_LOG
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>
#include <cstdio>
#include <cstdlib>
#include "log_ring.hpp"
#include "wifi_log_page.hpp"

namespace robot {
namespace {
// Written by the robot loop (core 1), read by the web server task (core 0).
LogRing ring;
portMUX_TYPE ringLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t bootId = 0;          // changes every power-on, so the page sees a restart
WebServer* server = nullptr;
char chunk[4096];             // one /log reply (only used by the server task)

void handlePage() {
  server->sendHeader("Cache-Control", "no-store");
  server->send_P(200, "text/html; charset=utf-8", kWifiLogPage);
}

// GET /log?from=<seq>  ->  new log text since <seq>.
// Headers: X-Next (seq for the next request), X-Boot (power-on id), X-Gap (1 = some lines
// were forgotten before this reader got them, or the robot restarted).
void handleLog() {
  const uint64_t from = server->hasArg("from")
                            ? std::strtoull(server->arg("from").c_str(), nullptr, 10) : 0;
  uint64_t next = from;
  bool gap = false;
  std::size_t total = 0;
  // Copy in 1 KB pieces so the lock (which the robot loop may wait on) is held only ~µs.
  while (total < sizeof chunk) {
    bool pieceGap = false;
    std::size_t want = sizeof chunk - total;
    if (want > 1024) want = 1024;
    portENTER_CRITICAL(&ringLock);
    const std::size_t n = ring.read(next, chunk + total, want, next, pieceGap);
    portEXIT_CRITICAL(&ringLock);
    gap = gap || pieceGap;
    total += n;
    if (n < want) break;
  }
  char text[24];
  std::snprintf(text, sizeof text, "%llu", static_cast<unsigned long long>(next));
  server->sendHeader("X-Next", text);
  std::snprintf(text, sizeof text, "%08lx", static_cast<unsigned long>(bootId));
  server->sendHeader("X-Boot", text);
  server->sendHeader("X-Gap", gap ? "1" : "0");
  server->sendHeader("Cache-Control", "no-store");
  server->send_P(200, "text/plain; charset=utf-8", chunk, total);
}

// POST /clear -> forget the history kept on the robot (the "Xoá log" button).
void handleClear() {
  portENTER_CRITICAL(&ringLock);
  ring.clear();
  const uint64_t head = ring.head();
  portEXIT_CRITICAL(&ringLock);
  char text[24];
  std::snprintf(text, sizeof text, "%llu", static_cast<unsigned long long>(head));
  server->sendHeader("X-Next", text);
  server->send(200, "text/plain", "ok");
}

void wifiTask(void*) {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ROBOT_WIFI_AP_SSID, ROBOT_WIFI_AP_PASS, 6, 0, 3);
  WiFi.setTxPower(static_cast<wifi_power_t>(ROBOT_WIFI_TX_QDBM));
  static WebServer web(80);
  server = &web;
  web.on("/", HTTP_GET, handlePage);
  web.on("/log", HTTP_GET, handleLog);
  web.on("/clear", HTTP_POST, handleClear);
  web.onNotFound([] { server->send(404, "text/plain", "not found"); });
  web.begin();
  for (;;) {
    web.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}  // namespace

void wifiLogBegin() {
  bootId = esp_random() ^ micros();
  xTaskCreatePinnedToCore(wifiTask, "wifilog", 8192, nullptr, 1, nullptr, 0);
}

void wifiLogWrite(const char* text, std::size_t length) {
  portENTER_CRITICAL(&ringLock);
  ring.append(text, length);
  portEXIT_CRITICAL(&ringLock);
}
}  // namespace robot
#endif
