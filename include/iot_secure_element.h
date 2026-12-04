#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_ATECCX08a_Arduino_Library.h>
#include <mbedtls/md.h>
#include "iot_pins.h"

// -----------------------------------------------------------------------------
// ATECC608A hardware signing (read-only config inspection, never locks)
// -----------------------------------------------------------------------------

// Bytes -> lowercase hex. out needs 2*len + 1 chars.
inline void toHex(const uint8_t* data, size_t len, char* out) {
  static const char* digits = "0123456789abcdef";
  for (size_t i = 0; i < len; i++) {
    out[2 * i]     = digits[data[i] >> 4];
    out[2 * i + 1] = digits[data[i] & 0x0F];
  }
  out[2 * len] = '\0';
}

struct IoTSecureElementState {
  ATECCX08A atecc; //initialize the co-processor
  bool signing = false; // true only if the chip is locked (provisioned) and key read
  uint8_t devicePubKey[64] = {0}; //caches the public key (from the private key)
  uint32_t sigOk = 0; //counts the valid signatures
  uint32_t sigFail = 0;
};

inline IoTSecureElementState& iotEcc() {
  static IoTSecureElementState state;
  return state;
}

inline void initSecureElement() {
  auto& st = iotEcc();
  if (!st.atecc.begin(IoTPins::ATECC608A_ADDR, Wire, Serial)) {
    Serial.println("ATECC608A not found at 0x60 (check the Qwiic cable). Continuing without signing.");
    return;
  }

  //read-only inspection of the configuration zone (never write or lock).
  st.atecc.readConfigZone(false);
  char serialHex[2 * SERIAL_NUMBER_SIZE + 1];
  toHex(st.atecc.serialNumber, SERIAL_NUMBER_SIZE, serialHex);

  Serial.print("ATECC Serial: ");
  Serial.println(serialHex);
  Serial.print("Config zone locked?: ");
  Serial.println(st.atecc.configLockStatus ? "yes" : "no");
  Serial.print("Data OTP locked?: ");
  Serial.println(st.atecc.dataOTPLockStatus ? "yes" : "no");
  Serial.print("Slot 0 locked?: ");
  Serial.println(st.atecc.slot0LockStatus ? "yes" : "no");

  if (!st.atecc.configLockStatus || !st.atecc.dataOTPLockStatus) {
    Serial.println("ATECC608A NOT PROVISIONED - ask a TA (do not lock it yourself)");
    return;
  }

  st.atecc.generatePublicKey(0, false); // populates atecc.publicKey64Bytes
  for (int i = 0; i < 64; i++) {
    st.devicePubKey[i] = st.atecc.publicKey64Bytes[i];
  }

  char pubKeyHex[129];
  toHex(st.devicePubKey, 64, pubKeyHex);
  Serial.print("Device Public key: ");
  Serial.println(pubKeyHex);

  st.signing = true;
}

// Sign the exact payload bytes. sigHex needs 129 chars. Returns false on any error.
inline bool signPayload(const char* payload, char* sigHex) {
  auto& st = iotEcc();
  uint8_t digest[32] = {0};

  int rc = mbedtls_md(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                      (const unsigned char*)payload,
                      strlen(payload),
                      digest);
  if (rc != 0) {
    return false;
  }

  if (!st.atecc.createSignature(digest, 0)) {
    return false;
  }

  toHex(st.atecc.signature, 64, sigHex);
  return true;
}