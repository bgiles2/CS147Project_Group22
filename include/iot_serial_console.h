#pragma once
#include <Arduino.h>
#include <esp_task_wdt.h>
#include "iot_credentials.h"
#include "iot_wifi.h"
#include "iot_mqtt_wifi.h"
#include "iot_secure_element.h"
#include "iot_telemetry.h"

// -----------------------------------------------------------------------------
// Interactive Serial console commands while running:
// -----------------------------------------------------------------------------

inline void printHelp() {
  Serial.println("Commands: HELP | STATUS | PUB | PUBKEY | PROVISION | FORGET");
}

inline void printStatus() {
  auto& mq = iotMqtt();
  const auto& ecc = iotEcc();
  const auto& tel = iotTelemetry();

  Serial.print("Team "); Serial.print(mq.teamId);
  Serial.print("  client id "); Serial.println(mq.clientId);
  printCredentials();
  Serial.print("  Wi-Fi: "); Serial.println(isWiFiConnected() ? "connected" : "down");
  Serial.print("  MQTT : "); Serial.println(mqttStateText(mq.mqtt.state()));
  Serial.print("  signing: "); Serial.println(ecc.signing ? "ATECC608A slot 0" : "off");
  Serial.print("  published ok/failed: "); Serial.print(tel.pubOk); Serial.print("/"); Serial.print(tel.pubFail);
  Serial.print("  signed ok/failed: "); Serial.print(ecc.sigOk); Serial.print("/"); Serial.println(ecc.sigFail);
  Serial.print("  washer state: "); Serial.print(vibrationStateName(tel.state));
  Serial.print(tel.escalated ? " (escalated)" : "");
  Serial.print("  boot #"); Serial.print(tel.bootCount);
  Serial.print("  reset "); Serial.print(tel.resetReason);
  Serial.print("  wifi drops "); Serial.println(wifiDrops());
}

inline void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;

  if (line == "HELP")   { printHelp(); return; }
  if (line == "STATUS") { printStatus(); return; }

  if (line == "PUB") {
    if (!mqttConnected()) {
      Serial.println("ERR not connected to the broker");
      return;
    }
    publishTelemetry();
    return;
  }

  if (line == "PUBKEY") {
    const auto& ecc = iotEcc();
    if (!ecc.signing) {
      Serial.println("ERR no device key (chip missing or not provisioned)");
      return;
    }
    char hex[129];
    toHex(ecc.devicePubKey, 64, hex);
    Serial.println(hex);
    return;
  }

  if (line == "FORGET") {
    goOfflineCleanly();
    forgetCredentials();
    Serial.println("Rebooting...");
    ESP.restart();
    return;
  }

  if (line == "PROVISION") {
    goOfflineCleanly();
    esp_task_wdt_delete(NULL);   // provisioning waits on a human; don't let the watchdog reboot mid-typing
    runProvisioning();
    Serial.println("Rebooting...");
    ESP.restart();
    return;
  }

  Serial.println("ERR unknown command. Type HELP");
}

inline void pollConsole() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      handleCommand(buf);
      buf = "";
      continue;
    }
    if (buf.length() < 60) buf += c;
  }
}