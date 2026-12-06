# Arduino UNO – distance sensor front-end

> **Status:** the UNO sketch has not been added to the repository yet (see TODO in the main [README](../README.md)).

## What the sketch does

- Reads the **Sharp GP2Y0A21YK0F** IR distance sensor (analog output) on pin **A0**.
- Filters the readings: **median filter + EMA** (exponential moving average).
- Sends one line per sample over a software UART to the Raspberry Pi, formatted as:

  ```
  xx.x\n
  ```

  i.e. the distance in **sensor centimetres** with one decimal (e.g. `47.3`).

## Serial link to the Raspberry Pi

| Parameter     | Value                                                            |
|---------------|------------------------------------------------------------------|
| Baud rate     | 9600, 8N1                                                        |
| UNO side      | `SoftwareSerial` on pin **2 (RX)** / pin **3 (TX)**              |
| Level shift   | UNO TX → **1 kΩ / 2 kΩ voltage divider** (5 V → 3.3 V) → RPi **GPIO15 (RXD)** |
| Ground        | Common GND between UNO and RPi                                   |
| RPi device    | `/dev/serial0` → `ttyAMA0` (PL011)                               |

Only the UNO → RPi direction is used; the RPi never transmits to the UNO.

On the RPi, `hidraulica.py` discards the first (possibly truncated) line, ignores lines that do not parse as a number,
and accepts only values in **[4, 90] cm**. If no valid value arrives for **0.5 s**, the sensor is considered *stale*
and the actuators are forced off.
