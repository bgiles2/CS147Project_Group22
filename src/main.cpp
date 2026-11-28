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

// Lab 6: Harden It.
//   Part A: TLS with the broker certificate verified against ISRG Root X1 (setCACert).
//   Part B: credentials stay in NVS, typed once over Serial, never in the repository.
//   Part C: every reading is signed with the device key inside the ATECC608A (slot 0).
//
// Topics (replace T00 with your team ID):
//   iot/T00/telemetry      JSON, every PERIOD_MS (the exact bytes that get signed)
//   iot/T00/telemetry/sig  {"seq":42,"alg":"ES256","sig":"<128 hex chars = r||s>"}
//   iot/T00/pubkey         <128 hex chars = X||Y>, retained: the P-256 public key of slot 0
//   iot/T00/status         "online" / "offline", retained, "offline" is the Last Will
//
// Serial commands at startup:   PROVISION (re-enter credentials), FORGET (erase them)
// Serial commands while running: HELP, STATUS, PUB, PUBKEY, CA GOOD, CA WRONG, PROVISION, FORGET

// ---------------- Team settings (not secret) ----------------
#define TEAM_ID "T22"   // your team number from Canvas, e.g. "T07"

void setup() {
  iotStartSerial();
  iotInitI2C();   // default 100 kHz: the ATECC608A wake-up pulse relies on it
  iotInitSPI();
  iotInitDisplay();

  initTelemetry();
  initSecureElement();
  initMqtt(TEAM_ID);

  Serial.println("Type PROVISION (new credentials) or FORGET (erase) within 3 s...");
  iotDisplayLines("Lab 6 harden", "PROVISION/FORGET?", "(3 s, Serial)");
  String cmd = iotReadLine(3000);
  cmd.toUpperCase();
  if (cmd == "FORGET") forgetCredentials();

  bool haveCreds = loadCredentials();
  if (cmd == "PROVISION" || !haveCreds) {
    if (!haveCreds) Serial.println("No credentials in NVS yet.");
    iotDisplayLines("Lab 6 harden", "Provisioning:", "use Serial Monitor");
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

  static uint32_t lastPub = 0;
  if (iotEvery(PERIOD_MS, lastPub)) {
    if (mqttConnected()) {
      publishTelemetry();
    }
  }

  static uint32_t lastDraw = 0;
  if (iotEvery(1000, lastDraw)) {
    const bool w = isWiFiConnected();
    iotDisplayLines(String("Lab 6  ") + TEAM_ID,
                    w ? String("WiFi ok") : String("WiFi: down"),
                    mqttConnected() ? String("TLS verified") : String("MQTT: retrying"),
                    iotEcc().signing ? "signed " + String((unsigned long)iotEcc().sigOk)
                                     : String("not signing"));
  }
}