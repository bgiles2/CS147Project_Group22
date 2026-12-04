#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include "iot_credentials.h"

// -----------------------------------------------------------------------------
// Wi-Fi station setup and non-blocking connection maintenance.
// -----------------------------------------------------------------------------

constexpr uint32_t WIFI_RETRY_MS = 20000;

inline void initWiFi() {
  WiFi.mode(WIFI_STA);
}

inline bool isWiFiConnected() {
  return WiFi.status() == WL_CONNECTED;
}

inline int wifiRssi() {
  return (int)WiFi.RSSI();
}

// Number of times the Wi-Fi link dropped since boot (reported in telemetry).
inline uint32_t& wifiDrops() {
  static uint32_t drops = 0;
  return drops;
}

inline void maintainWiFi() {
  static uint32_t lastBegin = 0;
  static bool started = false;
  static bool wasUp = false;

  const auto& creds = iotCreds();
  const bool up = isWiFiConnected();

  if (up && !wasUp) {
    Serial.print("Wi-Fi: connected, IP ");
    Serial.println(WiFi.localIP());
  }
  if (!up && wasUp) {
    Serial.println("Wi-Fi: connection lost");
    wifiDrops()++;
  }
  wasUp = up;

  if (!up && (!started || millis() - lastBegin >= WIFI_RETRY_MS)) {
    started = true;
    lastBegin = millis();
    Serial.print("Wi-Fi: connecting to ");
    Serial.println(creds.wifiSsid);
    WiFi.begin(creds.wifiSsid.c_str(), creds.wifiPass.c_str());
  }
}