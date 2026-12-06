# Arduino UNO – distance sensor front-end

Sketch: [`senzor_uart/senzor_uart.ino`](senzor_uart/senzor_uart.ino)
(the folder has the same name as the sketch file, as required by the Arduino IDE).

## Wiring

| From                          | To                                   | Notes |
|-------------------------------|--------------------------------------|-------|
| Sharp GP2Y0A21YK0F **Vcc**    | UNO **5V**                           | |
| Sharp **GND**                 | UNO **GND**                          | |
| Sharp **Vo**                  | UNO **A0**                           | analog output |
| UNO **pin 3 (TX)**            | RPi **GPIO15 (RXD)**                 | through a **1 kΩ / 2 kΩ voltage divider** (5 V → 3.3 V) |
| UNO **pin 2 (RX)**            | RPi **GPIO14 (TXD)**                 | direct (3.3 V is read as HIGH by the UNO) |
| UNO **GND**                   | RPi **GND**                          | common ground |

The RPi side is `/dev/serial0` → `ttyAMA0` (PL011). In practice only UNO → RPi is used:
the sketch never reads from `piSerial` and `hidraulica.py` never transmits.

## Signal processing

Each loop iteration:

1. **Median filter:** 9 consecutive `analogRead(A0)` samples are sorted and the median is kept.
2. **Conversion to distance:** `V = raw · 5.0 / 1023` (assumes a 5.0 V ADC reference), clamped to
   **V ≥ 0.4 V**, then

   ```
   d [cm] = 29.988 · V^(−1.173)
   ```

   The clamp limits the output to **max ≈ 87.8 cm** (at V = 0.4 V); at V = 5 V the output is ≈ 4.5 cm.
3. **EMA:** `ema = α · d + (1 − α) · ema`, with **α = 0.40** (the first sample initialises the filter).
4. **Output** (see below), then `delay(20)`.

Resulting rate: **~37 lines/s**.

## Output

| Port                         | Baud   | Format |
|------------------------------|--------|--------|
| `SoftwareSerial` → RPi       | 9600   | `xx.x\n` – filtered distance in **sensor cm**, one decimal (e.g. `47.3`) |
| USB (`Serial`, debug)        | 115200 | `Realtime Dist: xx.x cm` |

On the RPi, `hidraulica.py` discards the first (possibly truncated) line, ignores lines that do not parse as a number,
and accepts only values in **[4, 90] cm**. If no valid value arrives for **0.5 s**, the sensor is considered *stale*
and the actuators are forced off.

## Note: no target ≠ stale

With nothing in front of the sensor, the voltage is clamped to 0.4 V and the
sketch keeps sending **87.8 cm**. This value is inside the accepted range [4, 90] cm, so the RPi treats it as a
**valid reading, not stale**. The stale protection only covers a missing UART stream (UNO off, wire broken), not a
faulty sensor reading.

## Upload

Open `senzor_uart/senzor_uart.ino` in the Arduino IDE, select **Arduino Uno**, upload.
`SoftwareSerial` is part of the standard AVR core; no extra libraries are needed.
Check the output in the Serial Monitor at **115200 baud**.
