#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "iot_provision.h"

// -----------------------------------------------------------------------------
// Part B: Wi-Fi and MQTT credentials stored in ESP32 NVS flash.
// -----------------------------------------------------------------------------

// Same namespace as Lab 5, so a board provisioned in Lab 5 keeps its credentials.
constexpr const char* NVS_NAMESPACE = "iot-lab5";

struct Credentials {
  String wifiSsid, wifiPass;
  String mqttHost;
  String mqttUser, mqttPass;
};

struct IoTCredentialsState {
  Credentials creds;
  Preferences prefs;
};

inline IoTCredentialsState& iotCredentialsState() {
  static IoTCredentialsState state;
  return state;
}

inline Credentials& iotCreds() {
  return iotCredentialsState().creds;
}

inline bool loadCredentials() {
  auto& st = iotCredentialsState();
  st.prefs.begin(NVS_NAMESPACE, true);   // read-only
  st.creds.wifiSsid = st.prefs.getString("wifi_ssid", "");
  st.creds.wifiPass = st.prefs.getString("wifi_pass", "");
  st.creds.mqttHost = st.prefs.getString("mqtt_host", "");
  st.creds.mqttUser = st.prefs.getString("mqtt_user", "");
  st.creds.mqttPass = st.prefs.getString("mqtt_pass", "");
  st.prefs.end();
  return st.creds.wifiSsid.length() > 0 &&
         st.creds.mqttHost.length() > 0 &&
         st.creds.mqttUser.length() > 0;
}

inline void saveCredentials() {
  auto& st = iotCredentialsState();
  st.prefs.begin(NVS_NAMESPACE, false);
  st.prefs.putString("wifi_ssid", st.creds.wifiSsid);
  st.prefs.putString("wifi_pass", st.creds.wifiPass);
  st.prefs.putString("mqtt_host", st.creds.mqttHost);
  st.prefs.putString("mqtt_user", st.creds.mqttUser);
  st.prefs.putString("mqtt_pass", st.creds.mqttPass);
  st.prefs.end();
}

inline void forgetCredentials() {
  auto& st = iotCredentialsState();
  st.prefs.begin(NVS_NAMESPACE, false);
  st.prefs.clear();
  st.prefs.end();
  st.creds = Credentials();
  Serial.println("Credentials erased from NVS.");
}

inline void printCredentials() {
  const auto& creds = iotCreds();
  Serial.print("  Wi-Fi SSID    : "); Serial.println(creds.wifiSsid);
  Serial.print("  Wi-Fi password: "); Serial.println(iotMasked(creds.wifiPass));
  Serial.print("  MQTT host     : "); Serial.println(creds.mqttHost);
  Serial.print("  MQTT username : "); Serial.println(creds.mqttUser);
  Serial.print("  MQTT password : "); Serial.println(iotMasked(creds.mqttPass));
}

inline void runProvisioning() {
  auto& creds = iotCreds();
  Serial.println();
  Serial.println("=== Provisioning ===");
  Serial.println("Values are stored in this board's NVS flash, never in your source code.");
  do {
    creds.wifiSsid = iotAsk("Wi-Fi SSID:");
  } while (creds.wifiSsid.length() == 0);
  creds.wifiPass = iotAsk("Wi-Fi password (leave empty for an open network):");
  do {
    creds.mqttHost = iotCleanHost(
        iotAsk("MQTT host (HiveMQ Cluster URL, e.g. abc123.s1.eu.hivemq.cloud):"));
  } while (creds.mqttHost.length() == 0);
  do {
    creds.mqttUser = iotAsk("MQTT username:");
  } while (creds.mqttUser.length() == 0);
  creds.mqttPass = iotAsk("MQTT password:");
  saveCredentials();
  Serial.println("Saved to NVS:");
  printCredentials();
}