# Bill of Materials (BOM) — Soldering Iron Controller (ESP32-C3 Super Mini)

Status: **Draft — Verify Final Part Values & Modules on Bench**

| Category | Item | Qty | Notes / Status |
|---|---|---|---|
| MCU | ESP32-C3 Super Mini | 1 | Main controller |
| Presence Sensor | IR transmitter & receiver pair | 1 set | Detects iron docked in stand (`[TBD: alignment, resistor & active logic]`) |
| Heater Stage | Soldering iron heating element + BT137 TRIAC | 1 set | Driven from 24V AC transformer (`[TBD: gate driver/optocoupler, snubber & heatsink]`) |
| Step-Down AC | 24V AC, 3A transformer | 1 | Heater AC supply rail (`[TBD: primary fuse & thermal protection]`) |
| Temp Sensor | Internal handpiece thermocouple + MAX6675 module | 1 set | SPI temperature readout (`[TBD: verify K-type compatibility & polarity]`) |
| Display | 4-digit 7-segment display (TM1307 / verify driver IC) | 1 | Temperature & status readout (`[TBD: confirm exact part/protocol in Arduino libs]`) |
| Power Supply (DC) | 5V switching PSU + 5V-to-3.3V converter | 1 set | Logic & sensor rail (`[TBD: confirm ground/reference isolation]`) |
| Misc | Stand/holder, wiring, fuses, enclosure | 1 set | Ensure thermal & electrical clearances |
