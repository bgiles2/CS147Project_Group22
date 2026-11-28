#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include "iot_pins.h"
#include "iot_wifi.h"
#include "iot_mqtt_wifi.h"
#include "iot_secure_element.h"

// -----------------------------------------------------------------------------
// Sensor reading (BMP280 + potentiometer) and signed telemetry publishing.
// -----------------------------------------------------------------------------

constexpr uint32_t PERIOD_MS = 10000;   // same rate as Lab 5

struct IoTTelemetryState {
  Adafruit_BMP280 bmp;
  bool bmpOk = false;
  uint32_t seqNo = 0;
  uint32_t pubOk = 0;
  uint32_t pubFail = 0;

  IoTTelemetryState() : bmp(&Wire) {}
};

inline IoTTelemetryState& iotTelemetry() {
  static IoTTelemetryState state;
  return state;
}

inline void initTelemetry() {
  auto& st = iotTelemetry();
  pinMode(IoTPins::POT_ADC, INPUT);
  st.bmpOk = st.bmp.begin(IoTPins::BMP280_ADDR);
  Serial.println(st.bmpOk
                     ? "BMP280 OK at 0x76"
                     : "BMP280 not found (temp/pressure will be null)");
}

inline int readPotPercent() {
  return constrain((int)map(analogRead(IoTPins::POT_ADC), 0, 4095, 0, 100), 0, 100);
}

inline bool publishTelemetry() {
  auto& st = iotTelemetry();
  auto& mq = iotMqtt();
  auto& ecc = iotEcc();

  if (!mq.mqtt.connected()) return false;

  char temp[16] = "null", press[16] = "null";
  if (st.bmpOk) {
    snprintf(temp,  sizeof temp,  "%.2f", st.bmp.readTemperature());
    snprintf(press, sizeof press, "%.2f", st.bmp.readPressure() / 100.0f);
  }

  char buf[192];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"temp_c\":%s,\"press_hpa\":%s,\"pot_pct\":%d,\"rssi\":%d,\"uptime_s\":%lu}",
           (unsigned long)(++st.seqNo), temp, press, readPotPercent(), wifiRssi(),
           (unsigned long)(millis() / 1000));

  bool ok = mq.mqtt.publish(mq.topicTelemetry.c_str(), buf, false);
  if (ok) st.pubOk++; else st.pubFail++;

  Serial.print(ok ? "PUB " : "PUB FAILED ");
  Serial.print(mq.topicTelemetry);
  Serial.print("  ");
  Serial.println(buf);

  if (ok && ecc.signing) {
    char sigHex[129];
    if (signPayload(buf, sigHex)) {
      char sigMsg[200];
      snprintf(sigMsg, sizeof sigMsg,
               "{\"seq\":%lu,\"alg\":\"ES256\",\"sig\":\"%s\"}",
               (unsigned long)st.seqNo, sigHex);
      mq.mqtt.publish(mq.topicSig.c_str(), sigMsg, false);
      Serial.print("SIG ");
      Serial.println(sigHex);
      ecc.sigOk++;
    } else {
      Serial.println("SIG FAILED (ATECC608A did not sign)");
      ecc.sigFail++;
    }
  }
  return ok;
}