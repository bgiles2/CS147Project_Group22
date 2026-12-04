#include <Arduino.h>
#include "iot_common.h"
#include "iot_display.h"
#include "iot_provision.h"
#include "iot_credentials.h"
#include "iot_wifi.h"
#include "iot_secure_element.h"
#include "iot_mqtt_wifi.h"
#include "iot_telemetry.h"
#include "iot_serial_console.h"

#define TEAM_ID "T22"

void setup() {
  iotStartSerial();
  iotInitI2C();   // default 100 kHz: the ATECC608A wake-up pulse relies on it
  iotInitSPI();
  iotInitDisplay();

  initTelemetry();
  initSecureElement();
  initMqtt(TEAM_ID);

  Serial.println("Type PROVISION (new credentials) or FORGET (erase) within 3 s...");
  iotDisplayLines("Washing Machine Sensor", "PROVISION/FORGET?", "(3 s, Serial)");
  String cmd = iotReadLine(3000);
  cmd.toUpperCase();
  if (cmd == "FORGET") forgetCredentials();

  bool haveCreds = loadCredentials();
  if (cmd == "PROVISION" || !haveCreds) {
    if (!haveCreds) Serial.println("No credentials in NVS yet.");
    iotDisplayLines("Washing Machine Sensor", "Provisioning:", "use Serial Monitor");
    runProvisioning();
  } else {
    Serial.println("Credentials loaded from NVS:");
    printCredentials();
  }

  initWiFi();
  configureMqtt();
  printHelp();
}

void loop() {
  pollConsole();
  maintainWiFi();
  maintainMqtt();
  mqttLoop();
  updateTelemetry();

  static uint32_t lastPub = 0;
  if (iotEvery(PERIOD_MS, lastPub)) {
    if (mqttConnected()) {
      publishTelemetry();
    }
  }

  static uint32_t lastDraw = 0;
  if (iotEvery(1000, lastDraw)) {
    const bool w = isWiFiConnected();
    //display
    iotDisplayLines(String("Washing Machine Sensor  ") + TEAM_ID,
                    w ? String("WiFi ok") : String("WiFi: down"),
                    mqttConnected() ? String("TLS verified") : String("MQTT: retrying"),
                    iotEcc().signing ? "signed " + String((unsigned long)iotEcc().sigOk)
                                     : String("not signing"));
  }
}