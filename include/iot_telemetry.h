#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include "iot_pins.h"
#include "iot_wifi.h"
#include "iot_mqtt_wifi.h"
#include "iot_secure_element.h"

// -----------------------------------------------------------------------------
// Vibration sensor (MPU-6050 via ElectronicCats/mpu6050) and signed telemetry
// -----------------------------------------------------------------------------

constexpr uint32_t PERIOD_MS = 10000; // periodic MQTT publish interval
constexpr float ACCEL_LSB_PER_G = 8192.0f; // +/-4 g (MPU6050_ACCEL_FS_4)

//motion/vibration detection parameters
constexpr uint32_t SAMPLE_MS = 20; //reads sensor every 20ms
constexpr float VIB_ALPHA = 0.05f;// smoothing for vibration level
constexpr float MOVE_HIGH_G = 0.020f;// above this = moving
constexpr float MOVE_LOW_G = 0.010f;// below this = still

//values for when
// DEMO_MODE 1 = short timings for shaking the board by hand.
// DEMO_MODE 0 = real washer (longer quiet windows for fill/soak/drain).
#ifndef DEMO_MODE
#define DEMO_MODE 1 //must change value 0 for real washing machine use
#endif

#if DEMO_MODE
constexpr uint32_t START_MS = 5000;// 5 seconds of motion = cycle started
constexpr uint32_t DONE_QUIET_MS = 5000;// 5 seconds of no motion = cycle finished
#else
constexpr uint32_t START_MS = 30000; //30 s of motion = cycle started
constexpr uint32_t DONE_QUIET_MS = 180000; // 3 min of quiet = cycle finished
#endif

constexpr uint32_t ALERT_MS = 10000;// how long DONE stays active
constexpr uint32_t MPU_RETRY_MS = 5000;// retry MPU init if missing at boot

struct AccelG {
  float x, y, z;
};

enum class VibrationState : uint8_t { IDLE, RUNNING, DONE };

inline const char* vibrationStateName(VibrationState s) {
  switch (s) {
    case VibrationState::IDLE:    return "IDLE";
    case VibrationState::RUNNING: return "RUNNING";
    case VibrationState::DONE:    return "DONE";
  }
  return "UNKNOWN";
}

//this is the dashboard where information is stored and remembered
//constantly updating and relies directly on its own previous values
struct IoTTelemetryState {
  MPU6050 mpu;
  bool mpuOk = false;

  //vibration/cyclecycle tracking
  VibrationState state = VibrationState::IDLE;
  float restMag = 1.0f;   // |a| at rest, about 1 g
  float vibrationG = 0.0f;   // smoothed vibration level, in g
  bool moving = false;
  uint32_t motionStartMs = 0;
  uint32_t lastMotionMs = 0;
  uint32_t doneMs = 0;

  // Sampling / retry timers
  uint32_t lastSampleMs = 0;
  uint32_t lastMpuRetryMs = 0;

  // MQTT publish counters
  uint32_t seqNo = 0;
  uint32_t pubOk = 0;
  uint32_t pubFail = 0;

  IoTTelemetryState() : mpu(IoTPins::MPU6050_ADDR) {}
};

inline IoTTelemetryState& iotTelemetry() {
  static IoTTelemetryState state;
  return state;
}

//Translates hardware numbers into
inline bool readAccelG(AccelG& a) {
  auto& st = iotTelemetry(); //
  int16_t ax = 0, ay = 0, az = 0;
  st.mpu.getAcceleration(&ax, &ay, &az);

  //sanity check to see if its returning real values
  if (ax == 0 && ay == 0 && az == 0)
    return false;
  //convert raw integers into gravity values and
  a.x = ax / ACCEL_LSB_PER_G;
  a.y = ay / ACCEL_LSB_PER_G;
  a.z = az / ACCEL_LSB_PER_G;
  return true; //returns true if converted values are properly stored for
}

inline bool mpuBegin() {
  auto& st = iotTelemetry();

  // Verify the sensor actually ACKs on I2C before configuring
  Wire.beginTransmission(IoTPins::MPU6050_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU-6050 did not answer at 0x68 (check AD0->GND, SDA 21 / SCL 22)");
    return false;
  }

  st.mpu.initialize();
  st.mpu.setDLPFMode(MPU6050_DLPF_BW_42);            // ~44 Hz low-pass filter
  st.mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_4); // +/-4 g (8192 LSB/g)

  uint8_t devId = st.mpu.getDeviceID();
  bool ok = st.mpu.testConnection();
  Serial.printf("MPU-6050 DeviceID = 0x%02X (WHO_AM_I ~ 0x%02X)\n", devId, devId << 1);

  if (!ok) {
    // Allow common clones (WHO_AM_I 0x70/0x72/0x98) if the chip responded on I2C
    ok = (devId != 0x00 && devId != 0x3F);
    Serial.println(ok ? "MPU-6050 clone detected — continuing"
                      : "MPU-6050 connection test failed");
  }
  return ok;
}

//determines the "resting state" before the it starts watching for vibations
inline void calibrateVibration() {
  auto& st = iotTelemetry();
  Serial.println("Calibrating MPU-6050...");

  float sum = 0.0f;
  int n = 0;
  int attempts = 0;
  while (n < 100 && attempts < 300) {
    AccelG a;
    if (readAccelG(a)) {
      sum += sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
      n++;
    }
    attempts++;
    delay(20);
  }

  if (n < 50) {
    st.restMag = 1.0f;
    Serial.println("Calibration had too few good reads, using 1.000 g");
    return;
  }

  st.restMag = sum / n;
  Serial.printf("Rest magnitude = %.3f g\n", st.restMag);
}

inline void initTelemetry() {
  auto& st = iotTelemetry();
  pinMode(IoTPins::LED_1, OUTPUT);
  digitalWrite(IoTPins::LED_1, LOW);

  st.mpuOk = mpuBegin();
  if (st.mpuOk) {
    calibrateVibration();
    Serial.println("MPU-6050 OK at 0x68");
  } else {
    Serial.println("MPU-6050 not found (vibration fields will be null until connected)");
  }
}

// Signs (with ATECC) and publishes the payload (via MQTT)
inline bool publishTelemetry() {
  auto& st  = iotTelemetry();
  auto& mq  = iotMqtt();
  auto& ecc = iotEcc();

  if (!mq.mqtt.connected()) return false;

  char vib[16] = "null";
  const char* movStr = "null";
  char stateStr[16] = "null";

  if (st.mpuOk) {
    snprintf(vib, sizeof vib, "%.4f", st.vibrationG);
    movStr = st.moving ? "true" : "false";
    snprintf(stateStr, sizeof stateStr, "\"%s\"", vibrationStateName(st.state));
  }

  char buf[192];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"vib_g\":%s,\"moving\":%s,\"state\":%s,\"rssi\":%d,\"uptime_s\":%lu}",
           (unsigned long)(++st.seqNo), vib, movStr, stateStr, wifiRssi(),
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

inline bool publishDoneAlert() {
  auto& mq = iotMqtt();
  if (!mq.mqtt.connected()) return false;

  char buf[128];
  snprintf(buf, sizeof buf,
           "Washing Machine Cycle is Complete!",
           (unsigned long)(millis() / 1000));

  bool ok = mq.mqtt.publish(mq.topicDone.c_str(), buf, false);

  Serial.print(ok ? "PUB DONE " : "PUB DONE FAILED ");
  Serial.print(mq.topicDone);
  Serial.print("  ");
  Serial.println(buf);
  return ok;
}

//called every loop() iteration
//The function that decides if the washing machine is running or not
inline void updateTelemetry() {
  auto& st = iotTelemetry(); //grabs shared memory
  uint32_t now = millis(); //current time

  //IF SENSOR DISCONNECTS, AUTO-RECONNECT
  if (!st.mpuOk) {
    if (now - st.lastMpuRetryMs >= MPU_RETRY_MS) {
      st.lastMpuRetryMs = now;
      st.mpuOk = mpuBegin();
      if (st.mpuOk) calibrateVibration();
    }
    return;
  }

  //if the last sample time is less than 20 milliseconds,
  //skip sensor reading until 20ms or longer
  if (now - st.lastSampleMs < SAMPLE_MS)
    return;
  st.lastSampleMs = now; //update time since last sample

  //sensor reading
  AccelG a; //gets
  //read latest x, y, and z values
  if (!readAccelG(a))
    return; //return if unable to read

  //use newly updated values and combine the value into a 3D total force number
  float mag = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  //subtract resting gravity baseline so only extra shaking remains
  float dev = fabsf(mag - st.restMag);
  // returns the smooth vibration level by using raw shake and previous shake
  //so if 
  //it slowly approaches the 0 or 1g, to determine that true status of the vibration
  st.vibrationG = VIB_ALPHA * dev + (1.0f - VIB_ALPHA) * st.vibrationG;


  //snapshot of whether the machine was moving 20ms ago
  bool wasMoving = st.moving;
  //if machine is OFF, it has to shake harder than .020g to be ON
  //update the dashboard based on this
  if (!st.moving && (st.vibrationG > MOVE_HIGH_G)) st.moving = true;
  //if machine is ON, it has to shake below 0.010g to be OFF
  //update the dashboard based on this
  if (st.moving && (st.vibrationG < MOVE_LOW_G))  st.moving = false;

  //if machine is MOVING,
  //update now and the last motion check time for the next call
  if (st.moving) {
    if (!wasMoving)
      st.motionStartMs = now;
    st.lastMotionMs = now;
  }

  //states information to update the telemetry payload
  VibrationState prevState = st.state;
  switch (st.state) {
    //change state to RUNNING (from IDLE) if machine is currently shaking
    //and it has been continuously for longer than the required startup time
    case VibrationState::IDLE:
      if (st.moving && ((now - st.motionStartMs) > START_MS)) {
        st.state = VibrationState::RUNNING;
        Serial.println("Cycle STARTED");
      }
      break;
    //change state to DONE (from RUNNING) if machine is NOT shaking anymore
    //and it has been silent (now - st.lastMotionMs()) for longer than specified DONE time (3min or 5sec)
    case VibrationState::RUNNING:
      if (!st.moving && ((now - st.lastMotionMs) > DONE_QUIET_MS)) {
        st.state = VibrationState::DONE;
        st.doneMs = now;
        Serial.println("Cycle DONE");
      }
      break;
    //change state to IDLE (from DONE) if machine is moving
    //or the time since its been done is longer than the ALERT time (10sec)
    case VibrationState::DONE:
      if (st.moving || ((now - st.doneMs) > ALERT_MS)) {
        st.state = VibrationState::IDLE;
        Serial.println("Cycle alert DONE -> back to IDLE");
      }
      break;
  }

  //Local alert
  //turns on LED (HIGH) if VibrationState is DONE
  digitalWrite(IoTPins::LED_1, st.state == VibrationState::DONE ? HIGH : LOW);

  // Immediately publish signed telemetry on state transitions so short
  // RUNNING/DONE events aren't missed between 10 s periodic publishes.
  if (st.state != prevState) {
    publishTelemetry();
  }
  if (st.state != prevState) {
    publishTelemetry();
    if (st.state == VibrationState::DONE) {
      publishDoneAlert();
    }
  }
}