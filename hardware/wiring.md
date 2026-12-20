# Wiring & Pin Map — Gordak 936 DIY Soldering Station (ESP32-C3)

Status: **Code-Aligned Draft — Verify Isolation & Bench Behavior**

## Pin Mapping
- `GPIO0` (ADC): Temperature set potentiometer (150..450 C)
- `GPIO1` (`INPUT_PULLUP`): Stand / cradle sensor (`LOW` = on stand, `HIGH` = lifted)
- `GPIO3` (OUTPUT): Heater drive -> series resistor + pull-down -> `MOC3063` pin 1 -> `BT137`
- `GPIO4` (`INPUT_PULLUP`): `MAX6675` `SO`
- `GPIO5` (OUTPUT): `MAX6675` `CS` (active LOW)
- `GPIO6` (OUTPUT): `MAX6675` `SCK`
- `GPIO7` (OUTPUT): `TM1637` `DIO`
- `GPIO10` (OUTPUT): `TM1637` `CLK`

## Power & Safety Notes
- **AC Heater Rail:** Galvanically isolated transformer (~28V AC open / ~23.5V AC under load) switched via time-proportional PID (1000ms window).
- **Earthing & Polarity:** Connect tip/handle earth reference (pin 3) to protective earth and double-check K-type thermocouple polarity before heating.
- **Fault / Sleep Cutoff:** `ERR-01` (MAX6675 fault), `ERR-02` (480 C safety limit), and 5-minute sleep force `GPIO3` LOW.
