#pragma once
#include <Arduino.h>
#include "iot_pins.h"
#include "iot_common.h"

// -----------------------------------------------------------------------------
// Local alert hardware: buzzer, "unloaded" button and the three LEDs.
// Everything here is non-blocking so loop() keeps servicing Wi-Fi/MQTT.
// -----------------------------------------------------------------------------

constexpr uint32_t BEEP_FREQ_HZ  = 2000;
constexpr uint32_t BEEP_ON_MS    = 150;
constexpr uint32_t BEEP_GAP_MS   = 150;
constexpr uint32_t DEBOUNCE_MS   = 30;
constexpr uint32_t LED_FLASH_MS  = 250;

struct IoTAlertState {
  // buzzer: plays `beepsLeft` short beeps, one every BEEP_ON_MS + BEEP_GAP_MS
  uint8_t beepsLeft = 0;
  uint32_t lastBeepMs = 0;

  // button debounce
  bool rawLast = HIGH;      // INPUT_PULLUP: HIGH = released
  bool stable = HIGH;
  uint32_t rawChangedMs = 0;

  // LEDs
  bool flashing = false;
  bool flashOn = false;
  uint32_t lastFlashMs = 0;
};

inline IoTAlertState& iotAlert() {
  static IoTAlertState state;
  return state;
}

inline void setAllLeds(bool on) {
  digitalWrite(IoTPins::LED_1, on ? HIGH : LOW);
  digitalWrite(IoTPins::LED_2, on ? HIGH : LOW);
  digitalWrite(IoTPins::LED_3, on ? HIGH : LOW);
}

inline void initAlertHw() {
  pinMode(IoTPins::LED_1, OUTPUT);
  pinMode(IoTPins::LED_2, OUTPUT);
  pinMode(IoTPins::LED_3, OUTPUT);
  pinMode(IoTPins::BUZZER, OUTPUT);
  pinMode(IoTPins::BUTTON_1, INPUT_PULLUP);
  setAllLeds(false);
  noTone(IoTPins::BUZZER);
}

// Queue `count` short beeps (replaces any beeps still pending).
inline void alertBeep(uint8_t count) {
  auto& st = iotAlert();
  st.beepsLeft = count;
  st.lastBeepMs = millis() - (BEEP_ON_MS + BEEP_GAP_MS);   // first beep right away
}

// Steady LED_1 (DONE) or all LEDs flashing (escalated) or all off.
inline void alertLeds(bool doneOn, bool flash) {
  auto& st = iotAlert();
  st.flashing = flash;
  if (!flash) {
    digitalWrite(IoTPins::LED_1, doneOn ? HIGH : LOW);
    digitalWrite(IoTPins::LED_2, LOW);
    digitalWrite(IoTPins::LED_3, LOW);
  }
}

// Returns true once per press (falling edge after debounce).
inline bool unloadButtonPressed() {
  auto& st = iotAlert();
  const bool raw = digitalRead(IoTPins::BUTTON_1);
  const uint32_t now = millis();
  if (raw != st.rawLast) {
    st.rawLast = raw;
    st.rawChangedMs = now;
  }
  if (now - st.rawChangedMs >= DEBOUNCE_MS && raw != st.stable) {
    st.stable = raw;
    return st.stable == LOW;
  }
  return false;
}

// Call every loop(): advances the beep pattern and LED flashing.
inline void updateAlertHw() {
  auto& st = iotAlert();
  if (st.beepsLeft > 0 && iotEvery(BEEP_ON_MS + BEEP_GAP_MS, st.lastBeepMs)) {
    tone(IoTPins::BUZZER, BEEP_FREQ_HZ, BEEP_ON_MS);
    st.beepsLeft--;
  }
  if (st.flashing && iotEvery(LED_FLASH_MS, st.lastFlashMs)) {
    st.flashOn = !st.flashOn;
    setAllLeds(st.flashOn);
  }
}
