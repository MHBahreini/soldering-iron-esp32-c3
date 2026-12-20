# Safety & Bench Verification Notes — Gordak 936 Soldering Station (ESP32-C3)

- **Transformer & Isolation:** Keep the galvanically isolated AC heater transformer (~28V AC open / ~23.5V AC under load) properly fused on primary and secondary sides.
- **Optocoupler & TRIAC Drive:** Verify the series resistor, pull-down on `MOC3063` pin 1, snubber network, and heatsink on `BT137` before extended heating.
- **Earthing & Thermocouple:** Confirm protective earth on handle pin 3 and verify K-type thermocouple polarity before PID tuning.
- **Stand & Sleep Logic:** Verify `GPIO1` (`INPUT_PULLUP`, active `LOW`) transitions cleanly between active heating, 30s standby (150 C), and 5-minute sleep (`GPIO3` forced `LOW`).
- **Firmware Limit Check:** Confirm over-temperature behavior near `MAX_SAFE_TEMP` (480 C) during bench testing.
