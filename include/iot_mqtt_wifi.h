#pragma once
#include <Arduino.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <algorithm>
#include "iot_ca_certs.h"
#include "iot_credentials.h"
#include "iot_wifi.h"
#include "iot_secure_element.h"

// -----------------------------------------------------------------------------
// Part A: MQTT over TLS with broker certificate verification and backoff retry.
// -----------------------------------------------------------------------------

constexpr uint16_t MQTT_PORT        = 8883;   // MQTT over TLS
constexpr uint16_t MQTT_KEEPALIVE_S = 15;
constexpr uint32_t BACKOFF_START_MS = 1000;
constexpr uint32_t BACKOFF_MAX_MS   = 30000;

struct IoTMqttState {
  WiFiClientSecure net;           // TLS socket
  PubSubClient mqtt;              // MQTT on top of the TLS socket
  String teamId;
  String topicTelemetry;
  String topicSig;
  String topicPubkey;
  String topicStatus;
  String clientId;
  bool useWrongCa = false;        // "CA WRONG" demo: verification must make handshake fail
  uint32_t backoffMs = BACKOFF_START_MS;
  uint32_t lastMqttTry = 0;
  uint32_t reconnects = 0;

  IoTMqttState() : mqtt(net) {}
};

inline IoTMqttState& iotMqtt() {
  static IoTMqttState state;
  return state;
}

inline void initMqtt(const char* teamId) {
  auto& st = iotMqtt();
  st.teamId         = teamId;
  st.topicTelemetry = String("iot/") + teamId + "/telemetry";
  st.topicSig       = String("iot/") + teamId + "/telemetry/sig";
  st.topicPubkey    = String("iot/") + teamId + "/pubkey";
  st.topicStatus    = String("iot/") + teamId + "/status";

  uint64_t chip = ESP.getEfuseMac();
  char idbuf[32];
  snprintf(idbuf, sizeof idbuf, "iot-%s-%08lX",
           teamId, (unsigned long)(chip & 0xFFFFFFFF));
  st.clientId = idbuf;
}

inline bool mqttConnected() {
  return iotMqtt().mqtt.connected();
}

inline void mqttLoop() {
  iotMqtt().mqtt.loop();
}

inline void configureMqtt() {
  auto& st = iotMqtt();
  const auto& creds = iotCreds();

  if (st.useWrongCa) {
    st.net.setCACert(WRONG_CA_PEM);
    Serial.println("Wrong CA");
  } else {
    Serial.println("ISRG Root X1 CA");
    st.net.setCACert(ISRG_ROOT_X1_PEM);
  }

  st.mqtt.setServer(creds.mqttHost.c_str(), MQTT_PORT);   // pointer kept: creds must stay put
  st.mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  st.mqtt.setSocketTimeout(5);
  st.mqtt.setBufferSize(512);   // telemetry + a 128-char signature
}

inline const char* mqttStateText(int s) {
  switch (s) {
    case MQTT_CONNECTION_TIMEOUT:      return "-4 CONNECTION_TIMEOUT (no answer: host/port/firewall?)";
    case MQTT_CONNECTION_LOST:         return "-3 CONNECTION_LOST (network dropped)";
    case MQTT_CONNECT_FAILED:          return "-2 CONNECT_FAILED (TCP/TLS failed: see the TLS error line)";
    case MQTT_DISCONNECTED:            return "-1 DISCONNECTED";
    case MQTT_CONNECTED:               return "0 CONNECTED";
    case MQTT_CONNECT_BAD_PROTOCOL:    return "1 BAD_PROTOCOL";
    case MQTT_CONNECT_BAD_CLIENT_ID:   return "2 BAD_CLIENT_ID";
    case MQTT_CONNECT_UNAVAILABLE:     return "3 UNAVAILABLE (broker busy)";
    case MQTT_CONNECT_BAD_CREDENTIALS: return "4 BAD_CREDENTIALS (username/password)";
    case MQTT_CONNECT_UNAUTHORIZED:    return "5 UNAUTHORIZED (credential lacks permission)";
    default:                           return "unknown";
  }
}

inline bool mqttConnect() {
  auto& st = iotMqtt();
  const auto& creds = iotCreds();
  const auto& ecc = iotEcc();

  Serial.print("MQTT: connecting to ");
  Serial.print(creds.mqttHost);
  Serial.print(":");
  Serial.print(MQTT_PORT);
  Serial.print(" as ");
  Serial.println(st.clientId);

  bool ok = st.mqtt.connect(st.clientId.c_str(),
                            creds.mqttUser.c_str(), creds.mqttPass.c_str(),
                            st.topicStatus.c_str(), 1, true, "offline");
  if (!ok) {
    // Why did TLS fail? With the wrong CA this prints an X509 verification error.
    char err[128];
    int code = st.net.lastError(err, sizeof err);
    if (code != 0) {
      Serial.print("TLS error ");
      Serial.print(code);
      Serial.print(": ");
      Serial.println(err);
    }
    return false;
  }

  st.mqtt.publish(st.topicStatus.c_str(), "online", true);
  if (ecc.signing) {
    char hex[129];
    toHex(ecc.devicePubKey, 64, hex);
    st.mqtt.publish(st.topicPubkey.c_str(), hex, true);   // retained, so a verifier can find it
  }
  return true;
}

inline void maintainMqtt() {
  auto& st = iotMqtt();
  if (!isWiFiConnected() || st.mqtt.connected()) return;

  const uint32_t now = millis();
  if (now - st.lastMqttTry < st.backoffMs) return;
  st.lastMqttTry = now;

  if (mqttConnect()) {
    Serial.println("MQTT: connected over TLS, broker certificate verified");
    st.backoffMs = BACKOFF_START_MS;
    st.reconnects++;
  } else {
    Serial.print("MQTT: failed, state ");
    Serial.println(mqttStateText(st.mqtt.state()));
    st.backoffMs = std::min<uint32_t>(st.backoffMs * 2, BACKOFF_MAX_MS) + (millis() % 500);
    Serial.print("MQTT: next try in ");
    Serial.print(st.backoffMs / 1000.0f, 1);
    Serial.println(" s");
  }
}

inline void goOfflineCleanly() {
  auto& st = iotMqtt();
  if (st.mqtt.connected()) {
    st.mqtt.publish(st.topicStatus.c_str(), "offline", true);
    st.mqtt.disconnect();
  }
}

inline void switchMqttCa(bool wrongCa) {
  auto& st = iotMqtt();
  st.useWrongCa = wrongCa;
  goOfflineCleanly();
  st.net.stop();
  configureMqtt();
  st.backoffMs = BACKOFF_START_MS;
  st.lastMqttTry = millis() - st.backoffMs;   // try again right away
}