#include "wifi_log.hpp"
#if ROBOT_WIFI_LOG
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Preferences.h>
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
// Phone control: inbox written here, status written by the loop; both under remoteLock.
RemoteInbox inbox;
RemoteStatus status;
portMUX_TYPE remoteLock = portMUX_INITIALIZER_UNLOCKED;
ControlLock control;          // only used by the server task
uint32_t lastReverseN = 0;    // press number of the last reverse pulse (repeats are ignored)

uint32_t pageId() {
  return server->hasArg("id") ? static_cast<uint32_t>(std::strtoul(server->arg("id").c_str(), nullptr, 10)) : 0;
}

// Status as JSON for the page; ctl = this page controls the robot.
void sendStatus(bool ctl, bool ok) {
  RemoteStatus s;
  portENTER_CRITICAL(&remoteLock);
  s = status;
  const uint8_t minutes = inbox.minutes;
  const bool avoid = inbox.avoid;
  portEXIT_CRITICAL(&remoteLock);
  char json[448];
  std::snprintf(json, sizeof json,
                "{\"ok\":%d,\"ctl\":%d,\"mode\":\"%s\",\"phase\":\"%s\",\"why\":\"%s\","
                "\"lanes\":%u,\"run\":%lu,\"limit\":%lu,\"min\":%u,\"held\":%u,"
                "\"irWhy\":\"%s\",\"brownout\":%u,\"cliffs\":%u,\"driving\":%u,"
                "\"zigzag\":%u,\"avoid\":%u,\"newmode\":%u,\"cal\":%u,\"irWait\":%u,"
                "\"irOk\":%u,\"boot\":\"%08lx\"}",
                ok ? 1 : 0, ctl ? 1 : 0, remoteModeName(static_cast<RemoteMode>(s.mode)), s.phase,
                s.why, static_cast<unsigned>(s.lanes), static_cast<unsigned long>(s.runS),
                static_cast<unsigned long>(s.limitS), static_cast<unsigned>(minutes),
                static_cast<unsigned>(s.held), s.irWhy, static_cast<unsigned>(s.brownout),
                static_cast<unsigned>(s.cliffs), static_cast<unsigned>(s.driving),
                static_cast<unsigned>(s.zigzag), avoid ? 1u : 0u,
                static_cast<unsigned>(s.newMode), static_cast<unsigned>(s.cal),
                static_cast<unsigned>(s.irWait), static_cast<unsigned>(s.irOk),
                static_cast<unsigned long>(bootId));
  server->sendHeader("Cache-Control", "no-store");
  server->send(200, "application/json", json);
}

// GET /s?id=<page>  ->  status (also keeps / takes the control lock).
void handleStatus() { sendStatus(control.touch(pageId(), micros()), true); }

// GET /c?id=<page>&c=estop|run|pause|resume|time|mode[&v=minutes | 0 zigzag, 1 avoidance]
// E-stop works from any page; the other buttons only from the page that controls.
void handleCommand() {
  const String c = server->arg("c");
  const bool ctl = control.touch(pageId(), micros());
  bool ok = false;
  if (c == "estop" || ctl) {
    uint8_t save = 0;
    const long v = server->arg("v").toInt();
    portENTER_CRITICAL(&remoteLock);
    if (c == "estop") { ++inbox.estop; inbox.drive = Motion::Stop; ok = true; }
    else if (c == "run") { ++inbox.run; ok = true; }
    else if (c == "pause") { ++inbox.pause; inbox.drive = Motion::Stop; ok = true; }
    else if (c == "resume") { ++inbox.resume; ok = true; }
    else if (c == "mode") {  // never saved: power-on is always zigzag
      if (v == 0 || v == 1) { inbox.avoid = v == 1; ++inbox.modeSel; ok = true; }
    } else if (c == "time") {
      for (uint8_t m : kRemoteMinutes)
        if (v == m) { inbox.minutes = m; ++inbox.time; save = m; ok = true; }
    }
    portEXIT_CRITICAL(&remoteLock);
    if (save) {  // flash write here on core 0: the robot loop never waits for it
      Preferences prefs;
      if (prefs.begin("robot", false)) {
        prefs.putUChar("min", save);
        prefs.end();
      }
    }
  }
  sendStatus(ctl, ok);
}

// GET /d?id=<page>&m=f|l|r|s|b&n=<press>  - manual drive. A held button is repeated every
// ~80 ms; the loop stops when no message came for kRemoteHoldUs. b = one reverse pulse per
// press number n.
void handleDrive() {
  const bool ctl = control.touch(pageId(), micros());
  if (ctl) {
    const String m = server->arg("m");
    const uint32_t n = static_cast<uint32_t>(std::strtoul(server->arg("n").c_str(), nullptr, 10));
    portENTER_CRITICAL(&remoteLock);
    inbox.driveUs = micros();
    if (m == "f") inbox.drive = Motion::Forward;
    else if (m == "l") inbox.drive = Motion::TurnLeft;
    else if (m == "r") inbox.drive = Motion::TurnRight;
    else inbox.drive = Motion::Stop;
    if (m == "b" && n != lastReverseN) { lastReverseN = n; ++inbox.reverse; }
    portEXIT_CRITICAL(&remoteLock);
  }
  server->sendHeader("Cache-Control", "no-store");
  server->send(200, "text/plain", ctl ? "1" : "0");
}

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
  web.on("/s", HTTP_GET, handleStatus);
  web.on("/c", HTTP_GET, handleCommand);
  web.on("/d", HTTP_GET, handleDrive);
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

void wifiRemoteRead(RemoteInbox& out) {
  portENTER_CRITICAL(&remoteLock);
  out = inbox;
  portEXIT_CRITICAL(&remoteLock);
}

void wifiRemotePublish(const RemoteStatus& s) {
  portENTER_CRITICAL(&remoteLock);
  status = s;
  portEXIT_CRITICAL(&remoteLock);
}

uint8_t wifiRemoteLoadMinutes(uint8_t fallback) {
  uint8_t m = fallback;
  Preferences prefs;
  if (prefs.begin("robot", true)) {
    m = prefs.getUChar("min", fallback);
    prefs.end();
  }
  bool known = false;
  for (uint8_t k : kRemoteMinutes) known = known || m == k;
  if (!known) m = fallback;
  portENTER_CRITICAL(&remoteLock);
  inbox.minutes = m;
  portEXIT_CRITICAL(&remoteLock);
  return m;
}

void wifiLogWrite(const char* text, std::size_t length) {
  portENTER_CRITICAL(&ringLock);
  ring.append(text, length);
  portEXIT_CRITICAL(&ringLock);
}
}  // namespace robot
#endif
