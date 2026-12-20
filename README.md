# Soldering Iron Controller (ESP32-C3 Super Mini)

Status: **Prototype / Draft — Pending Final Bench Verification**

Compact soldering iron controller built around an ESP32-C3 Super Mini featuring closed-loop temperature control,
IR-based iron detection for standby/sleep handling, and modular hardware/firmware documentation.

## Key Features
- **Controller:** ESP32-C3 Super Mini
- **Iron Presence Detection:** IR sensor to detect whether the handpiece is docked/holstered or lifted `[TBD: active polarity & mounting alignment]`
- **Temperature Control:** Closed-loop PID control `[TBD: tune Kp/Ki/Kd on bench]`
- **Safety:** Over-temperature cutoff, sensor-fault detection, and IR-assisted standby/sleep/auto-off mode
- **Display & UI:** `[TBD: OLED / encoder / buttons]`
- **Power Stage:** `[TBD: DC supply & MOSFET driver]`

## Repository Structure
- `hardware/BOM.md` — Bill of materials (draft)
- `hardware/wiring.md` — Wiring, power domains, and pin mapping
- `docs/safety-notes.md` — Thermal and electrical safety checklist
- `firmware/soldering_iron_c3/soldering_iron_c3.ino` — Modular Arduino IDE firmware skeleton
