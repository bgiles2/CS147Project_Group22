#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <Preferences.h>
#include <esp_system.h>
#include "iot_pins.h"
#include "iot_alert.h"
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
constexpr uint32_t ESCALATE_MS = 15000;// 15 s unacknowledged DONE = second alert
#else
constexpr uint32_t START_MS = 30000; //30 s of motion = cycle started
constexpr uint32_t DONE_QUIET_MS = 180000; // 3 min of quiet = cycle finished
constexpr uint32_t ESCALATE_MS = 600000; // 10 min unacknowledged DONE = second alert
#endif

constexpr uint32_t MPU_RETRY_MS = 5000;// retry MPU init if missing at boot
constexpr const char* DIAG_NVS_NAMESPACE = "iot-diag"; // boot counter lives here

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
  bool escalated = false;   // second alert already sent for this DONE

  // Alert delivery: the latest event is retried until the broker accepts it
  uint32_t alertSeq = 0;
  const char* pendingEvent = nullptr;   // "DONE" / "ESCALATE" / "UNLOADED"
  const char* pendingBy = "";           // UNLOADED only: "button" or "motion"

  // Diagnostics so every gap in the 72 h log can be explained
  uint32_t bootCount = 0;
  const char* resetReason = "UNKNOWN";

  // Sampling / retry timers
  uint32_t lastSampleMs = 0;
  uint32_t lastMpuRetryMs = 0;
  uint32_t readFails = 0;   // consecutive failed accelerometer reads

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
  st.mpu.setDLPFMode(MPU6050_DLPF_BW_42); // ~44 Hz low-pass filter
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

inline const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";        // ESP.restart() (PROVISION/FORGET)
    case ESP_RST_PANIC:     return "PANIC";     // crash
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";  // loop() hung > WDT timeout
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";  // supply sagged
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

// Count boots in NVS and record why we (re)started.
inline void initDiagnostics() {
  auto& st = iotTelemetry();
  st.resetReason = resetReasonName(esp_reset_reason());
  Preferences p;
  p.begin(DIAG_NVS_NAMESPACE, false);
  st.bootCount = p.getUInt("boots", 0) + 1;
  p.putUInt("boots", st.bootCount);
  p.end();
  Serial.printf("Boot #%lu, reset reason %s\n", (unsigned long)st.bootCount, st.resetReason);
}

inline void initTelemetry() {
  auto& st = iotTelemetry();
  initAlertHw();
  initDiagnostics();

  st.mpuOk = mpuBegin();
  if (st.mpuOk) {
    calibrateVibration();
    Serial.println("MPU-6050 OK at 0x68");
  } else {
    Serial.println("MPU-6050 not found (vibration fields will be null until connected)");
  }
}

// If signing is available, sign the exact payload bytes and publish
// {"seq","alg","sig"} to sigTopic so a subscriber can verify `payload`.
inline void publishSignature(const String& sigTopic, uint32_t seq,
                             const char* payload, bool retained) {
  auto& mq  = iotMqtt();
  auto& ecc = iotEcc();
  if (!ecc.signing) return;

  char sigHex[129];
  if (signPayload(payload, sigHex)) {
    char sigMsg[200];
    snprintf(sigMsg, sizeof sigMsg,
             "{\"seq\":%lu,\"alg\":\"ES256\",\"sig\":\"%s\"}",
             (unsigned long)seq, sigHex);
    mq.mqtt.publish(sigTopic.c_str(), sigMsg, retained);
    Serial.print("SIG ");
    Serial.println(sigHex);
    ecc.sigOk++;
  } else {
    Serial.println("SIG FAILED (ATECC608A did not sign)");
    ecc.sigFail++;
  }
}

// Signs (with ATECC) and publishes the payload (via MQTT)
inline bool publishTelemetry() {
  auto& st  = iotTelemetry();
  auto& mq  = iotMqtt();

  if (!mq.mqtt.connected()) return false;

  char vib[16] = "null";
  const char* movStr = "null";
  char stateStr[16] = "null";

  if (st.mpuOk) {
    snprintf(vib, sizeof vib, "%.4f", st.vibrationG);
    movStr = st.moving ? "true" : "false";
    snprintf(stateStr, sizeof stateStr, "\"%s\"", vibrationStateName(st.state));
  }

  // boot / reset / wifi_drops / mqtt_conn let the reliability report explain
  // every gap: a new boot or reset reason = reboot, a drop counter bump = network.
  //on mobile device, a rule can also notify when this topic's state == "DONE"
  //(DONE now stays set until acknowledged); iot/<team>/alert is the dedicated alert topic
  char buf[320];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"vib_g\":%s,\"moving\":%s,\"state\":%s,\"escalated\":%s,"
           "\"rssi\":%d,\"uptime_s\":%lu,\"boot\":%lu,\"reset\":\"%s\","
           "\"wifi_drops\":%lu,\"mqtt_conn\":%lu}",
           (unsigned long)(++st.seqNo), vib, movStr, stateStr,
           st.escalated ? "true" : "false", wifiRssi(),
           (unsigned long)(millis() / 1000), (unsigned long)st.bootCount,
           st.resetReason, (unsigned long)wifiDrops(), (unsigned long)mq.reconnects);

  //bool variable "ok" to confirm if mqtt payload successfully published
  bool ok = mq.mqtt.publish(mq.topicTelemetry.c_str(), buf, false);
  if (ok) st.pubOk++; else st.pubFail++;

  Serial.print(ok ? "PUB " : "PUB FAILED ");
  Serial.print(mq.topicTelemetry);
  Serial.print("  ");
  Serial.println(buf);

  if (ok) publishSignature(mq.topicSig, st.seqNo, buf, false);
  return ok;
}

// Queue an alert event. It is sent now if the broker is reachable, otherwise
// retried from updateTelemetry() once MQTT reconnects. Only the latest event is
// kept: the topic is retained, so subscribers only need the current state.
inline void queueAlert(const char* event, const char* by = "") {
  auto& st = iotTelemetry();
  st.pendingEvent = event;
  st.pendingBy = by;
}

// Publish the pending alert as retained, signed JSON on iot/<team>/alert.
inline bool flushAlert() {
  auto& st = iotTelemetry();
  auto& mq = iotMqtt();
  if (!st.pendingEvent || !mq.mqtt.connected()) return false;

  char buf[160];
  snprintf(buf, sizeof buf,
           "{\"seq\":%lu,\"event\":\"%s\",\"by\":\"%s\",\"boot\":%lu,\"uptime_s\":%lu}",
           (unsigned long)(st.alertSeq + 1), st.pendingEvent, st.pendingBy,
           (unsigned long)st.bootCount, (unsigned long)(millis() / 1000));

  bool ok = mq.mqtt.publish(mq.topicAlert.c_str(), buf, true);   // retained
  Serial.print(ok ? "PUB ALERT " : "PUB ALERT FAILED ");
  Serial.print(mq.topicAlert);
  Serial.print("  ");
  Serial.println(buf);
  if (!ok) return false;

  st.alertSeq++;
  st.pendingEvent = nullptr;
  publishSignature(mq.topicAlertSig, st.alertSeq, buf, true);
  return true;
}

// Every state change goes through here so local alerts, the retained MQTT
// alert and the out-of-band telemetry message all stay in step.
inline void enterState(VibrationState next, uint32_t now, const char* unloadedBy = "") {
  auto& st = iotTelemetry();
  const VibrationState prev = st.state;
  st.state = next;
  Serial.printf("State %s -> %s\n", vibrationStateName(prev), vibrationStateName(next));

  if (next == VibrationState::DONE) {
    st.doneMs = now;
    st.escalated = false;
    alertBeep(2);                 // first local alert
    alertLeds(true, false);       // steady LED_1
    queueAlert("DONE");           // first remote alert
  } else {
    if (prev == VibrationState::DONE) queueAlert("UNLOADED", unloadedBy);
    st.escalated = false;
    alertLeds(false, false);
  }

  // Immediately publish signed telemetry on state transitions so short
  // RUNNING/DONE events aren't missed between 10 s periodic publishes.
  publishTelemetry();
}

//called every loop() iteration
//The function that decides if the washing machine is running or not
inline void updateTelemetry() {
  auto& st = iotTelemetry(); //grabs shared memory
  uint32_t now = millis(); //current time

  // Local alert hardware and alert delivery run every loop, even while the
  // sensor is missing, so a DONE that happened offline still gets delivered.
  updateAlertHw();
  flushAlert();

  // "Unloaded" button acknowledges the DONE alert
  if (unloadButtonPressed() && st.state == VibrationState::DONE) {
    enterState(VibrationState::IDLE, now, "button");
  }

  // Second alert if nobody pressed the button in time
  if (st.state == VibrationState::DONE && !st.escalated &&
      (now - st.doneMs) > ESCALATE_MS) {
    st.escalated = true;
    Serial.println("DONE not acknowledged -> ESCALATE");
    alertBeep(4);
    alertLeds(true, true);        // flash all LEDs
    queueAlert("ESCALATE");
    publishTelemetry();
  }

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
  AccelG a;
  //read latest x, y, and z values
  if (!readAccelG(a)) {
    // ~1 s of failed reads = sensor unplugged/hung: fall back to the retry path
    if (++st.readFails >= 50) {
      Serial.println("MPU-6050 stopped answering, will re-initialise");
      st.mpuOk = false;
      st.readFails = 0;
    }
    return; //return if unable to read
  }
  st.readFails = 0;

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

  switch (st.state) {
    //change state to RUNNING (from IDLE) if machine is currently shaking
    //and it has been continuously for longer than the required startup time
    case VibrationState::IDLE:
      if (st.moving && ((now - st.motionStartMs) > START_MS)) {
        enterState(VibrationState::RUNNING, now);
      }
      break;
    //change state to DONE (from RUNNING) if machine is NOT shaking anymore
    //and it has been silent (now - st.lastMotionMs()) for longer than specified DONE time (3min or 5sec)
    case VibrationState::RUNNING:
      if (!st.moving && ((now - st.lastMotionMs) > DONE_QUIET_MS)) {
        enterState(VibrationState::DONE, now);
      }
      break;
    //DONE is latched until the "unloaded" button is pressed (handled above).
    //Motion also clears it: opening the lid / pulling clothes out, or a new
    //cycle starting, both mean someone is at the machine.
    case VibrationState::DONE:
      if (st.moving) {
        enterState(VibrationState::IDLE, now, "motion");
      }
      break;
  }
  //Local alert LEDs/buzzer are driven by enterState() and updateAlertHw()
}