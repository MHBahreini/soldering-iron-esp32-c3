# Soldering Iron Controller (ESP32-C3)

Status: **Verified Bench Prototype (Standard + OTA/UDP Ready)**

A compact soldering station controller built around the **ESP32-C3**, supporting closed-loop PID heater control, APDS-9930 stand detection, MAX6675 thermocouple protection, TM1637 display feedback, and optional Wi-Fi STA OTA updates with UDP logging.

## Firmware Variants
- **Standard (`firmware/soldering_iron_c3/`):** PID + time-proportional AC heater control (`MOC3063` + `BT137`), `MAX6675` fault/`Err` protection, `APDS-9930` (`0x39`) stand detection with `550/300` hysteresis, and `TM1637` display without Wi-Fi/OTA overhead.
- **OTA & Telemetry (`firmware/soldering_iron_c3_ota/`):** Includes the full standard control loop plus a 10-second boot-window 3× APDS gesture to enter Wi-Fi STA hotspot mode (`oTA`), heater lock-off during `ArduinoOTA` uploads, Serial + UDP logging on port `4210`, and `esp_reset_reason()` / `RTC_DATA_ATTR` diagnostics (`SW_REBOOT_OTA`, `POWERON`).

## Hardware & Power Notes
- **MCU:** ESP32-C3 (3.3V logic)
- **Sensor & Display:** MAX6675, APDS-9930 (`0x39`), TM1637
- **Power Stage:** MOC3063 + BT137 AC control
- **Supply Verification:** Verified on a 550mA supply after adding decoupling capacitance 1000uf 16V on the power rail and using `WIFI_POWER_8_5dBm` during OTA.

## Repository Layout
- `firmware/soldering_iron_c3/` — Standard sketch
- `firmware/soldering_iron_c3_ota/` — OTA + UDP sketch (use `secrets.example.h` / placeholders; never commit real hotspot credentials)
- `tools/` — `udp_log.py` and `udp_log.bat`
- `hardware/` — Wiring notes
- `docs/` — Safety and bench notes

## Evolution & Changelog
1. **Proximity Sensor Upgrade:** Replaced the previous stand sensor with **APDS-9930** (`0x39`).
2. **Wireless Updates (OTA):** Added STA hotspot `ArduinoOTA` support with heater safety lock.
3. **Serial & UDP Logging:** Added timestamped UDP telemetry on port `4210`.
4. **Power & Reset Verification:** Added supply decoupling capacitance and confirmed clean `SW_REBOOT_OTA` recovery back to normal PID operation.
# ESP32-C3 Soldering Station Controller

Controller firmware for an ESP32-C3 soldering station featuring PID temperature control, MAX6675 thermocouple sensing, TM1637 display output, APDS-9930 stand detection, and MOC3063/BT137 AC switching.

## Repository Structure

```text
.
├── README.md
└── firmware/
    ├── .gitignore
    ├── soldering_iron_c3/
    │   └── soldering_iron_c3.ino
    └── soldering_iron_c3_ota/
        └── soldering_iron_c3_ota.ino

