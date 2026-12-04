#include <Arduino.h>
#include <esp_task_wdt.h>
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

// If loop() stops returning for this long (hung I2C read, stuck TLS call...),
// the task watchdog reboots the board. The reboot shows up in telemetry as
// reset:"TASK_WDT" with a new boot number, so the gap can be explained.
constexpr uint32_t WDT_TIMEOUT_S = 30;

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

  // Started last: provisioning above waits on a human for as long as it takes.
  esp_task_wdt_init(WDT_TIMEOUT_S, true);   // true = panic + reboot on timeout
  esp_task_wdt_add(NULL);                   // watch the loop() task
}

void loop() {
  esp_task_wdt_reset();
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
    //display: title, washer state, vibration level, connection status
    const auto& tel = iotTelemetry();
    String stateLine;
    if (!tel.mpuOk) {
      stateLine = "SENSOR MISSING";
    } else if (tel.state == VibrationState::DONE) {
      stateLine = tel.escalated ? "DONE! UNLOAD NOW" : "DONE - unload";
    } else {
      stateLine = vibrationStateName(tel.state);
    }
    iotDisplayLines(String("Washer ") + TEAM_ID,
                    stateLine,
                    String("vib ") + String(tel.vibrationG, 4) + " g",
                    String(isWiFiConnected() ? "WiFi ok" : "WiFi --") +
                        (mqttConnected() ? " MQTT ok" : " MQTT --") +
                        (iotEcc().signing ? " sig" : ""));
  }
}