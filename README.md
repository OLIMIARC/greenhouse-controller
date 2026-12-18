# Smart Greenhouse Controller

**▶ Live simulation:** https://wokwi.com/projects/483764754069393409. Open it and press Play; no hardware needed.

Arduino Uno firmware that keeps a greenhouse watered and ventilated. It reads air temperature, humidity and soil moisture, then switches a water pump and a ventilation fan through relays.

![Wokwi simulation](wokwi-screenshot.jpg)

## Features

- **Non-blocking design.** The whole loop runs on a `millis()` scheduler with no `delay()`, so the serial interface stays responsive.
- **Hysteresis control.** The pump starts below one moisture level and stops above a higher one. The fan has a 1.5 °C band. Relays never chatter.
- **Pump dry-run protection.** The pump runs at most 60 s per cycle, then rests for 5 minutes, which protects it if the tank runs empty.
- **Fail-safe on sensor fault.** If the DHT22 stops responding, the fan drops to OFF and the fault is reported on the LCD and serial.
- **Persistent settings.** Thresholds and soil calibration are stored in EEPROM with a checksum. Defaults load if the data is corrupt.
- **Field calibration.** `CAL DRY` / `CAL WET` capture the probe's real readings, so the moisture % is accurate for any probe.
- **16×2 I²C LCD** showing live readings and output states.
- **Serial command interface** at 115200 baud for tuning without reflashing.

## Hardware

| Part | Pin |
|---|---|
| DHT22 temperature/humidity | D2 |
| Soil moisture probe (analog) | A0 |
| Pump relay | D7 |
| Fan relay | D8 |
| 16×2 LCD, I²C (0x27) | A4 (SDA), A5 (SCL) |
| Status LED (mirrors pump) | D13 (onboard) |

For relay boards that switch on LOW (most cheap ones), set `RELAY_ACTIVE_LOW = true`.

## Serial commands

```
STATUS                    show readings and outputs
SET MOIST_LOW <0-100>     pump ON below this %
SET MOIST_HIGH <0-100>    pump OFF above this %
SET TEMP_HIGH <C>         fan ON above this temperature
CAL DRY | CAL WET         store current soil reading as dry/wet point
PUMP ON|OFF|AUTO          override pump
FAN ON|OFF|AUTO           override fan
SAVE | DEFAULTS           write settings / restore defaults
```

## Build

Libraries: **DHT sensor library** and **Adafruit Unified Sensor** (Adafruit), plus **LiquidCrystal I2C**.

Open `greenhouse-controller.ino` in Arduino IDE, select *Arduino Uno*, and upload. To reproduce the simulation, `diagram.json` and `libraries.txt` contain the full Wokwi circuit.

## Author

**Olimi Archangel**, embedded systems engineer and founder of [IRUGA](https://github.com/OLIMIARC/iruga).
