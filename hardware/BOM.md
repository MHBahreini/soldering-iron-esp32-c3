# Bill of Materials (BOM) — Gordak 936 DIY Soldering Station (ESP32-C3)

Status: **Draft / Code-Aligned — Verify Final Component Ratings on Bench**

| Category | Item | Qty | Notes / Pinout |
|---|---|---|---|
| MCU | ESP32-C3 Super Mini | 1 | 3.3V logic main controller |
| Heater Control | MOC3063 optocoupler + BT137 TRIAC | 1 set | Driven from `GPIO3` (with series resistor & pull-down; verify snubber/heatsink) |
| Transformer | Galvanically isolated AC transformer | 1 | ~28V AC open / ~23.5V AC under load (verify primary/secondary fusing) |
| Handpiece | Gordak 936 handle + K-type thermocouple | 1 set | Tip ground on pin 3; verify thermocouple polarity |
| Temp Sensor | MAX6675 module | 1 | `SO=GPIO4`, `CS=GPIO5`, `SCK=GPIO6` |
| Display | TM1637 7-segment display module | 1 | `DIO=GPIO7`, `CLK=GPIO10` (3-digit readout in firmware) |
| Stand Sensor | IR / cradle sensor (Active-LOW) | 1 | `GPIO1` (`INPUT_PULLUP`; LOW = on stand) |
| Setpoint Input | Potentiometer | 1 | `GPIO0` (ADC, 150..450 C range) |
| Logic PSU | 5V switching PSU + 5V-to-3.3V converter | 1 set | Verify isolation and decoupling |

