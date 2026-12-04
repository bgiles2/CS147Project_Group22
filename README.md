# Washing Machine Done-Detector (CS147 Fall 2026, Group 22)

An ESP32 that sits on the side of a top-loading washer with a mechanical dial. It watches the machine's
vibration with an MPU-6050 and tells you when the cycle is done: a buzzer, LEDs, the OLED, and a
**retained, signed MQTT alert** that a phone MQTT app or a dashboard picks up. If nobody presses
the "unloaded" button, it escalates with a second alert.

Team: Brandon Giles, Alex Gonzalez, Amanda Simental.

## How it works

```
MPU-6050 --I2C--> ESP32 --Wi-Fi / MQTT over TLS (8883)--> HiveMQ Cloud --> phone MQTT app / dashboard
                    |  \--I2C--> ATECC608A (ES256 signs every payload)
                    \--GPIO--> buzzer, 3 LEDs, OLED, "unloaded" button
```

Vibration = |accel| minus the resting magnitude measured at boot, smoothed with an EMA
(`VIB_ALPHA = 0.05`), with hysteresis: above 0.020 g counts as moving, below 0.010 g as still.

| State | Enter when | What happens |
|---|---|---|
| `IDLE` | boot, or DONE is acknowledged | LEDs off |
| `RUNNING` | moving continuously for `START_MS` (30 s; 5 s in demo) | - |
| `DONE` | still for `DONE_QUIET_MS` (3 min; 5 s in demo) | 2 beeps, LED 1 on, OLED "DONE - unload", `alert` = `DONE` |
| DONE, escalated | still unacknowledged after `ESCALATE_MS` (10 min; 15 s in demo) | 4 beeps, all LEDs flash, `alert` = `ESCALATE` |
| back to `IDLE` | the **unloaded button** is pressed, or the machine moves (lid opened / new cycle) | `alert` = `UNLOADED` (`by` = `button` or `motion`) |

The quiet window covers the pauses between fill, wash, rinse and spin. Tune the constants at the
top of `include/iot_telemetry.h` from recorded cycles.

## Hardware

ESP32 DevKit V1, MPU-6050, ATECC608A (Qwiic), 128x64 SSD1306 SPI OLED, passive buzzer, 3 LEDs with
resistors, 1 push button. All parts are in the course kit.

| Part | ESP32 pin |
|---|---|
| I2C SDA / SCL (MPU-6050 @0x68, ATECC608A @0x60) | GPIO 21 / 22 |
| OLED SCK / MOSI / CS / DC / RST | GPIO 18 / 23 / 5 / 16 / 17 |
| LED 1 (red) / LED 2 (yellow) / LED 3 (green) | GPIO 2 / 4 / 15 |
| Passive buzzer | GPIO 27 |
| "Unloaded" button (other leg to GND, internal pull-up) | GPIO 32 |

The MPU-6050's AD0 pin goes to GND (address 0x68). Power everything from 3V3 except the servo,
which this project doesn't use. The full pin map is in `include/iot_pins.h`.

## Build and flash

Requires [PlatformIO](https://platformio.org/).

```sh
pio run -e esp32dev -t upload   # real washer timings (DEMO_MODE=0)
pio run -e demo -t upload       # bench demo: shake the board by hand (DEMO_MODE=1)
pio device monitor
```

## Provisioning (no credentials in this repo)

Wi-Fi and MQTT credentials live only in the board's NVS flash. On first boot, or if you type
`PROVISION` within 3 s of reset, the serial monitor asks for:
the Wi-Fi SSID and password, the HiveMQ cluster host, and the MQTT username and password.
`FORGET` erases them. Passwords are never echoed back.

Other serial commands: `HELP`, `STATUS` (connection, publish/sign counters, boot count, reset
reason), `PUB` (publish now), `PUBKEY` (print the device's public key).

## MQTT topics and schema (team id `T22`)

| Topic | Retained | Payload |
|---|---|---|
| `iot/T22/telemetry` | no | `{"seq","vib_g","moving","state","escalated","rssi","uptime_s","boot","reset","wifi_drops","mqtt_conn"}`, every 10 s and on every state change |
| `iot/T22/telemetry/sig` | no | `{"seq","alg":"ES256","sig"}`: signature over the exact telemetry bytes |
| `iot/T22/alert` | **yes** | `{"seq","event":"DONE"\|"ESCALATE"\|"UNLOADED","by","boot","uptime_s"}` |
| `iot/T22/alert/sig` | **yes** | signature over the exact alert bytes |
| `iot/T22/pubkey` | yes | device public key (64-byte X‖Y, hex) from ATECC608A slot 0 |
| `iot/T22/status` | yes | `online` / `offline` (MQTT last-will) |

Alerts are retained, so a phone that was offline sees the current state the moment it reconnects.
If the broker is unreachable when an alert fires, the device keeps it and publishes it after
reconnecting. PubSubClient publishes at QoS 0, so `seq` gaps are how lost messages are detected.

**Verifying a signature:** SHA-256 the payload string exactly as received, then verify the 64-byte
`r‖s` signature with the P-256 public key from `iot/T22/pubkey`.

## Phone notifications

1. In the HiveMQ Cloud console, create a second credential for the phone with **subscribe-only**
   permission on `iot/T22/#`. Don't reuse the device's publish credential.
2. Install an MQTT client app (e.g. *IoT MQTT Panel* or *MQTT Dash*). Connect to the cluster host
   on port 8883 with TLS enabled and that credential.
3. Subscribe to `iot/T22/alert` with notifications turned on. Add a text or graph widget on
   `iot/T22/telemetry` (`vib_g`, `state`) for a live view.

## Dashboard

<!-- TODO(team): describe the dashboard you actually used (tool, how it subscribes, where history
is stored) and commit its config/export here so someone else can reproduce it. -->

## Reliability features

- Wi-Fi reconnects every 20 s. MQTT reconnects with exponential backoff and jitter (1 s up to 30 s).
- Task watchdog (30 s): a hung `loop()` reboots the board.
- If the MPU-6050 stops answering, the sensor is re-initialised automatically.
- Every telemetry message carries `boot` (NVS boot counter), `reset` (`esp_reset_reason`),
  `wifi_drops` and `mqtt_conn`, so each gap in the log can be explained as a reboot or a network
  outage.

## Security notes

- TLS with broker certificate verification (ISRG Root X1); no credentials in source.
- Every telemetry and alert payload is signed by the ATECC608A. The private key never leaves the chip.
- The device subscribes to nothing, so there are no remote command paths. There's no OTA, so
  there are no unsigned updates.
- Known weak point: anyone with physical USB access can run `PROVISION`/`FORGET` on the serial
  console.
