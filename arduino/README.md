# Arduino UNO – distance sensor front-end

Sketch: [`senzor_uart/senzor_uart.ino`](senzor_uart/senzor_uart.ino)
(the folder has the same name as the sketch file, as required by the Arduino IDE).
Board: Arduino UNO clone (Plusivo, USB-serial **CH340**). Sensor: **Sharp GP2Y0A21YK0F**.

## Wiring

| From                          | To                                   | Notes |
|-------------------------------|--------------------------------------|-------|
| Sharp GP2Y0A21YK0F **Vcc**    | UNO **5V**                           | |
| Sharp **GND**                 | UNO **GND**                          | |
| Sharp **Vo**                  | UNO **A0**                           | analog output |
| UNO **pin 3 (TX)**            | RPi **GPIO15 (RXD)**                 | through a **1 kΩ / 2 kΩ voltage divider** (5 V → 3.3 V) |
| UNO **pin 2 (RX)**            | RPi **GPIO14 (TXD)**                 | direct (3.3 V is read as HIGH by the UNO) |
| UNO **GND**                   | RPi **GND**                          | common ground |
| UNO **AREF**                  | –                                    | **leave unconnected** (internal 1.1 V reference is used) |

The RPi side is `/dev/serial0` → `ttyAMA0` (PL011). In practice only UNO → RPi is used:
the sketch never reads from `piSerial` and `hidraulica.py` never transmits.

## Signal processing

### ADC reference: internal 1.1 V

The sketch uses `analogReference(INTERNAL)` (nominal **1.1 V**) instead of the 5 V supply:

- Over the piston stroke (**35…56 sensor cm**) the sensor output is only **0.59…0.88 V**, so most of the 5 V
  range was unused.
- 1 LSB drops from **4.88 mV** (5 V / 1024) to **1.07 mV** (1.1 V / 1024). With a sensitivity of **~110 cm/V
  at 55 cm**, the resolution at the top of the stroke goes from **0.54 cm** to **0.12 cm** per LSB.
- Drawback: the ADC saturates at 1.1 V, i.e. for distances **below ~27 cm** – still below the 35 cm end of the
  stroke.
- `VREF = 1.100` in the sketch is the **nominal** value. The real internal reference differs from chip to chip
  (see [TODO](../README.md#known-issues--todo)).

### Windowed trimmed mean + EMA

Each loop iteration:

1. **Window:** **N = 32** `analogRead(A0)` samples spread evenly over **38 ms** (about one measurement period of
   the Sharp sensor), so the ripple of the sensor's internal cycle is averaged instead of sampled at one phase.
2. **Trimmed mean:** the samples are sorted, the **8 lowest and 8 highest** are discarded and the **16 middle**
   ones are averaged (fractional ADC value).
3. **Saturation check:** if the median is **≥ 1015** (near full scale) the reading is invalid (object too close).
4. **Conversion to distance:** `V = adc · VREF / 1024`, then

   ```
   d [cm] = 29.988 · V^(−1.173)
   ```

5. **Range check:** if the reading is saturated or `d` is outside **[10, 80] cm**, **nothing is sent** to the RPi
   and the EMA is reset. There is no clamp any more: the RPi gets no new data, marks the sensor **stale** after
   0.5 s and forces the command to 0.
6. **EMA:** `ema = α · d + (1 − α) · ema`, with **α = 0.5** (the first valid sample initialises the filter;
   ~45 ms per cycle → τ ≈ 65 ms).

Resulting rate: **~22 lines/s** (measured on 12 December 2026).

## Output

| Port                         | Baud   | Format |
|------------------------------|--------|--------|
| `SoftwareSerial` → RPi       | 9600   | `xx.xx\n` – filtered distance in **sensor cm**, two decimals (e.g. `47.31`); nothing when invalid |
| USB (`Serial`, debug)        | 115200 | `d=xx.xx adc=xxx.x` (filtered distance and trimmed-mean ADC value); `invalid adc=xxx.x` when out of range (`adc=-1.0` = saturated) |

On the RPi, `hidraulica.py` discards the first (possibly truncated) line, ignores lines that do not parse as a number,
and accepts only values in **[4, 90] cm**. If no valid value arrives for **0.5 s**, the sensor is considered *stale*
and the actuators are forced off.

The `adc` column of the debug output is the raw input for a future multi-point calibration.

## Noise measurement

`scripts/masoara_senzor.ps1` reads the USB debug port, takes the first decimal number of each line (works for both
the old and the new format, `invalid` lines are skipped) and prints mean, standard deviation, peak-to-peak and the
number of valid lines:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\masoara_senzor.ps1 -Port COM3 -Label sus -OutCsv sus.csv
```

Opening the port resets the UNO; the script waits 3 s, discards the first line, then reads 300 lines.

### Before (old firmware, 12 December 2026)

Old firmware: 5 V reference, median of 9 consecutive samples, EMA α = 0.4, one decimal, ~37 lines/s.
300 lines per position, piston stopped at the end of the stroke:

| Position | Mean [sensor cm] | Std. dev. [cm] | Peak-to-peak [cm] | Valid lines |
|----------|------------------|----------------|-------------------|-------------|
| UP       | 55.71            | 0.217          | 1.7 (54.4 … 56.1) | 300 / 300   |
| DOWN     | 35.43            | 0.095          | 0.7 (34.9 … 35.6) | 300 / 300   |

At the top most values are within 55.6…55.9; the peak-to-peak comes from a few low outliers (8 of 300 below 55.1).

### After (new firmware, 12 December 2026)

Same script, same end positions (ruler **19.5 cm** UP, **4.0 cm** DOWN):

| Position | Mean [sensor cm] | Std. dev. [cm] | Peak-to-peak [cm] | Valid lines |
|----------|------------------|----------------|-------------------|-------------|
| UP       | 52.06            | 0.130          | 0.71 (51.58 … 52.29) | 300 / 300 |
| DOWN     | 33.25            | 0.109          | 0.59 (32.81 … 33.40) | 300 / 300 |

The "sensor cm" unit changed (nominal `VREF`), so compare in **ruler cm**, each firmware with its own
two-point calibration (old: A = 0.76445, new: A = 0.82399):

| Position | Std. dev. before → after [ruler cm] | Peak-to-peak before → after [ruler cm] |
|----------|-------------------------------------|----------------------------------------|
| UP       | 0.166 → **0.107** (−35 %)           | 1.30 → **0.59**                        |
| DOWN     | 0.073 → 0.090                       | 0.54 → 0.49                            |

The new firmware clearly helps at the top of the stroke (where the sensor is least sensitive); at the bottom the
noise was already low and did not improve. The calibration points are in the main
[README](../README.md#calibration-of-12-december-2026-new-uno-firmware-vref--1100-nominal).

## Upload

With `arduino-cli` (installed with winget in `C:\Program Files\Arduino CLI\`, core `arduino:avr`):

```powershell
arduino-cli compile --fqbn arduino:avr:uno arduino\senzor_uart
arduino-cli upload  -p COM3 --fqbn arduino:avr:uno arduino\senzor_uart
```

`arduino-cli board list` shows the clone as *Unknown* (CH340) – that is expected. The Arduino IDE works too
(board **Arduino Uno**). `SoftwareSerial` is part of the standard AVR core; no extra libraries are needed.
During the upload the RPi receives no data → stale → command 0.
