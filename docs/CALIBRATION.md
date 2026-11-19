# Calibration guide

How the rocket logger's sensors are calibrated: what gets calibrated, how each procedure
works, why it's needed, and step-by-step instructions. The procedures run on the
calibration firmware in [`calibration/`](../calibration), not the flight firmware.

> **Current board:** the IMU is an **LSM6DS3 at 0x6B**, not the LSM6DSO32 the design doc
> specifies. Both the calibration tool and the flight firmware detect it and run it at
> **±16 g / ±2000 dps** (it has no ±32 g range). Where this guide says "LSM6DSO32", read "the
> IMU": the procedures are identical. Above 16 g only the ADXL375 measures acceleration.

## Contents

1. [Overview](#1-overview)
2. [Before you start](#2-before-you-start)
3. [Step-by-step: full calibration session](#3-step-by-step-full-calibration-session)
4. [What each procedure does, and why](#4-what-each-procedure-does-and-why)
5. [How the flight firmware uses the results](#5-how-the-flight-firmware-uses-the-results)
6. [Troubleshooting](#6-troubleshooting)
7. [Reference: commands, limits and stored data](#7-reference)

---

## 1. Overview

| What | Sensor | Corrected for | Procedure | Stored? |
|---|---|---|---|---|
| Main accelerometer | IMU: LSM6DS3 at ±16 g (or LSM6DSO32 at ±32 g) | Offset, scale and axis skew per axis | `accel6`: 6-position static fit | Yes (NVS) |
| High-g accelerometer offset | ADXL375 (±200 g) | Offset (plus a rough scale and skew) | `accel6`: same 6-position fit, captured at the same time | Yes |
| High-g accelerometer scale | ADXL375 | Scale per axis, matched to the LSM6DSO32 | `adxlscale`: shake test | Yes, folded into the ADXL375 fit |
| Gyro bias | LSM6DSO32 | Zero-rate offset per axis | `gyro`: 30 s motionless average | Yes |
| Calibration check | Both accels and the gyro | Nothing (it only checks) | `verify` | No |
| Barometer health | BMP280 | Nothing (noise, drift and spikes are measured) | `baro` | No. Ground pressure is measured on the pad at every boot |
| I2C bus budget | All three sensors | Nothing (checks the bus keeps up at flight rates) | `bus` | No |

Everything is stored in the ESP32's NVS (non-volatile storage). That means you can flash the
calibration firmware, calibrate, then flash the flight firmware and it keeps the numbers. A full
chip erase (`pio run -t erase`) deletes them.

**Why this matters.** The flight firmware estimates height and velocity by integrating
acceleration. An accelerometer offset of just 0.01 g (0.1 m/s²) integrates to 1 m/s of velocity
error after 10 s and 5 m of height error. The design doc (RocketLoggerV2.md section 3.4) traces
earlier drift problems in this project's flight data to exactly this kind of IMU error.

## 2. Before you start

**You need:**
- The logger board with the IMU (LSM6DS3 at 0x6B on the current build), ADXL375 and BMP280 wired to I2C on SDA 46 / SCL 45.
- A flat, level, solid surface (a desk is fine; a spirit level helps).
- Ideally a square-sided block or 3D-printed cube the board can be screwed or taped to, so each
  face can sit flat. Calibrating the board inside its final mount/sled is even better, because the
  numbers then also absorb any tilt in how the sensors are soldered.
- A USB cable and a serial monitor at 115200 baud (PlatformIO's monitor is set up in
  `calibration/platformio.ini`).

**Rules that apply to everything:**
- Calibrate with the sensors **rigidly** attached. If a sensor breakout can wobble on its wires or
  headers, the calibration is meaningless.
- Let the board warm up for about 5 minutes after power-on first. MEMS offsets shift with
  temperature, mostly during the first few minutes.
- Any time you re-mount or re-solder a sensor, calibrate again.
- Press **Enter** to abort a running procedure.

## 3. Step-by-step: full calibration session

Do these in order. Total time is about 10 minutes.

### Step 1: flash and check the sensors

1. Open the `calibration/` folder in PlatformIO and upload it to the logger board.
2. Open the serial monitor. On boot it scans the bus and prints something like:
   ```
   LSM6DS3 OK @0x6B (+-16 g, +-2000 dps)
             note: this is not an LSM6DSO32. It has no +-32 g range, so it runs at +-16 g
   ADXL375   OK @0x53
   BMP280    OK @0x76
   ```
   The note is expected on the current board.
3. If anything says `MISSING`, fix the wiring before going further (see
   [Troubleshooting](#6-troubleshooting)). Type `scan` to re-check.

### Step 2: confirm the IMU ranges

The IMU's calibration is only valid at the range it was taken at. The flight firmware runs the
IMU at its largest range: **±16 g / ±2000 dps** on the LSM6DS3 (±32 g on an LSM6DSO32). The
calibration tool picks the same default, so **leave `fs` alone**. The stored record notes the
range, and the flight firmware ignores an IMU calibration taken at a different one (it says so
at boot). The ADXL375 has one fixed ±200 g range, so there's nothing to set for it.

### Step 3: 6-position accelerometer calibration (`accel6`)

1. Type `accel6`.
2. Place the board on the flat surface with one face pointing straight up, and let go.
3. After 1 s of stillness it starts capturing (the screen says `CAPTURING / KEEP STILL`). Don't
   touch it for the 6 s capture.
4. The serial monitor prints the IMU and ADXL375 averages for that face, and the screen shows
   `DONE n/6` and which faces are left.
5. Turn the board to another face and repeat until all six are done: +X, -X, +Y, -Y, +Z, -Z
   up, in any order. Faces are named by the IMU's axes.
6. The ADXL375 is captured alongside every face. At the end its faces are matched to the IMU's
   from each pair of opposite faces (the difference cancels its offset and leaves about 2 g on
   one axis), and the matching is printed.
7. It then fits and checks the calibration and prints a table like:
   ```
   +Z up: raw [+0.0132 -0.0087 +1.0091]  cal [+0.0001 -0.0002 +1.0000]  |a|=1.0000  max err 0.0003 g
   ...
   LSM6DSO32: worst error 0.0011 g -> PASS
   ADXL375: worst error 0.0310 g -> PASS
   Saved to NVS.
   ```
8. If it says `FAIL`, nothing is saved. Run `accel6` again on a steadier surface.

Faces are detected from the IMU, and the ADXL375's faces are matched afterwards, so it doesn't
matter if the ADXL375 is mounted rotated relative to the IMU, or how large its offset is. If the board moves during a capture, that face is rejected
and you just put it back down.

### Step 4: ADXL375 scale match (`adxlscale`)

This must be done **after** `accel6`, and re-done whenever `accel6` is re-run (re-running
`accel6` clears it).

1. Type `adxlscale x`. For 20 s, **shake the board back and forth in straight lines along its X
   axis** (`adxlscale x 30` for longer). Then do `adxlscale y` and `adxlscale z`. Or type plain
   `adxlscale` to do all three axes in one 40 s run.
2. Grip the board firmly (or tape it to something rigid) and use short, fast strokes of about
   10 cm with a hard stop at each end: the stop is what makes the g. Aim for 5 to 14 g peaks
   (the screen shows `PEAK`). Gentle shaking under 2 g is thrown away and very light shaking
   fails the 3% match even when it is counted.
3. Lock your wrist and move from the elbow. Samples taken while it's rotating faster than 90 °/s
   are thrown away.
4. The screen shows a running count per ADXL375 axis (`X41 Y12 Z3`). Each axis needs at least
   40. **Counts add up across runs**, so a run that only gets one or two axes is kept: the fit
   happens once all three reach 40, and the run that gets there prints the result. The collected
   data is dropped when `accel6` is re-run, after a pass, or with `adxlscale reset`.
5. At the end it prints the scale factors and how well the two sensors now agree:
   ```
   scale factors x1.0213  y0.9874  z1.0342
   RMS |a| mismatch vs LSM6DSO32: 3.80% before, 0.90% after
   PASS: folded into the ADXL375 calibration.
   ```
6. If it says `KEPT` / `NEED: z`, run `adxlscale z`. If it says `FAIL` (mismatch over 3%),
   nothing is saved but the data is kept: another harder run on any axis adds better data, or
   `adxlscale reset` starts clean.

### Step 5: gyro bias (`gyro`)

1. Put the board down on the bench where it won't be bumped (any orientation).
2. Type `gyro`. Don't touch the bench for 30 s.
3. It prints the bias per axis, the noise, and the drift between the first and second half, then
   saves. If the board moved, it fails and saves nothing.

### Step 6: verify (`verify`)

1. Leave the board still in any orientation and type `verify`.
2. You should see `|a|` within 0.01 g of 1.000 on the LSM6DSO32, within 0.05 g on the ADXL375,
   and the gyro within 0.3 °/s of zero, then `Verify PASS`.
3. Repeat in two or three different orientations. A calibration that only passes one way up
   wasn't fitted properly.

### Step 7 (optional): barometer and I2C bus checks

- `baro 120`: leave the board still, out of drafts and sun, for 2 minutes. It prints ground
  pressure, noise in metres, drift over the test, and any spikes. You want `PASS: flat and
  stable`.
- `bus 10 833 800 100`: runs the three sensors at flight-like rates for 10 s and prints the rates
  actually achieved, read times, late reads and I2C errors. You want `PASS` with zero errors.

### Step 8: back to flight firmware

1. Type `show` and keep a copy of the printout (it ends in a `JSON {...}` line) with your flight
   notes.
2. Flash the flight firmware from `logger/`. On boot it prints whether it loaded the calibration.

## 4. What each procedure does, and why

### 4.1 6-position accelerometer calibration (`accel6`)

**What it corrects.** Every MEMS accelerometer has three kinds of error per axis:
- **Offset (bias):** it reads non-zero with no acceleration. The LSM6DSO32 datasheet allows tens
  of mg; the ADXL375 allows a few hundred mg.
- **Scale error:** 1 g reads as 0.98 g or 1.02 g.
- **Cross-axis skew:** the three sensing axes aren't perfectly perpendicular, and the chip
  isn't perfectly square on the PCB, so some of X leaks into Y and Z.

**The model.** Calibrated acceleration is an affine function of the raw reading:

```
a_cal = M · a_raw + b        M: 3×3 scale/skew matrix, b: 3×1 offset   (12 unknowns)
```

**How it's solved.** Resting still, the sensor feels exactly 1 g opposite to gravity, so with a
face up the true reading is known: +Z up means [0, 0, +1 g], -X up means [-1 g, 0, 0], and so on.
That gives six measured vectors (averaged over 6 s each) with six known answers. Each output axis
`a_cal[i] = M[i]·a_raw + b[i]` has 4 unknowns and 6 equations, which is solved by least squares
(normal equations, done on the board). This is the standard method in ST's application notes
and is what RocketLoggerV2.md section 3.4 specifies. A plain "subtract the mean" calibration only
removes offset; this also removes scale error and skew.

**Stationarity gate.** A capture only counts if the board was still: gyro spread under 1 °/s and
accelerometer spread under 0.02 g per axis (0.25 g for the coarser ADXL375). It waits for 1 s of
stillness before each capture so the settling wobble after you put the board down is thrown away.
This stops a bump or an unsteady hand from poisoning the fit.

**Validation.** After the fit, the calibration is applied back to all six captures. Every axis
must be within 0.01 g (1%) of its ±1 g target for the LSM6DSO32, or 0.05 g for the ADXL375.
Otherwise nothing is saved.

**Why the ADXL375 gets the same treatment.** On a ±200 g sensor, 1 g is small, but its zero-g
offset can be several hundred mg. That offset matters most in coast and at apogee, when the real
acceleration is near zero and an offset can dominate the reading. The 6-position fit measures
the offset well because it averages hundreds of samples per face.

**Its limit for the ADXL375.** Each ADXL375 count is about 49 mg, so 1 g is only about 20 counts.
That's plenty to find the offset, but scale can only be pinned down to a few percent, which is why
the tolerance is 5% and why the next step exists.

### 4.2 ADXL375 scale match (`adxlscale`)

**What it corrects.** The ADXL375's per-axis scale. The datasheet allows roughly ±10% sensitivity
error, and as explained above the 6-position fit can only narrow that to a few percent.

**Why it matters.** The ADXL375 is there to measure what the LSM6DSO32 can't: motor kick,
ejection shock and landing impact above the IMU's range (16 g on the LSM6DS3). A 5% scale error on a 60 g ejection spike is a
3 g error in exactly the events you added it to measure.

**How it works.** The fix is to calibrate the ADXL375 against the already calibrated LSM6DSO32
at accelerations large enough to give the ADXL375 a usable signal: from 2 g up to 87.5% of the
IMU's range, so 14 g on the LSM6DS3 (28 g on an LSM6DSO32), safely below where it clips. Shaking
by hand easily reaches 5 to 15 g; shake firmly but you don't need to exceed 14 g.

1. Both sensors are read together at about 800 Hz. The ADXL375's existing 6-position fit and the
   LSM6DSO32's calibration are applied, so offsets are already removed.
2. Samples are averaged in blocks of 8 (about 100 per second). This cuts the ADXL375's
   quantisation noise and evens out small timing and filter differences between the chips.
3. Blocks are discarded if the board was rotating faster than 90 °/s. If it rotates, the two
   chips, sitting a few centimetres apart, feel different accelerations (centripetal and
   tangential), and the comparison is no longer fair. Blocks below 2 g or above the IMU limit (14 g on the LSM6DS3) are also
   discarded.
4. Both chips feel the same acceleration, so the size of the vector, |a|, must match even
   though their axes might point different ways on the board. With per-axis scale factors
   s = (sx, sy, sz) on the ADXL375 reading h:
   ```
   |a_LSM|² = sx²·hx² + sy²·hy² + sz²·hz²
   ```
   This is linear in sx², sy², sz², so it's solved directly by least squares over all usable
   blocks. Each block is weighted by 1/|a|² so that every block counts as a relative error.
   Matching magnitudes means the procedure doesn't need to know how the two chips are rotated
   relative to each other.
5. The factors are folded into the stored ADXL375 calibration (`M' = diag(s)·M`, `b' = diag(s)·b`),
   so the flight firmware uses them automatically with no code change.

**Checks before saving:** at least 40 usable blocks dominated by each ADXL375 axis, otherwise
that axis's scale isn't determined. Every factor must be between 0.85 and 1.15, since anything
further out points to a wiring or mounting problem. The RMS magnitude mismatch after the fit must
be under 3%.

**Early boost as a reference.** The motor burn itself, which sits between 2 g and the IMU's range for most
motors, is another chance to compare the two sensors. This isn't used yet: the flight log
currently stores the LSM6DSO32 as a raw average and the ADXL375 as a calibrated peak per log row,
and those can't be compared like-for-like. If the flight log later records a calibrated ADXL375
average over the same window as the LSM6DSO32 average, the same fit can be run after a flight.

### 4.3 Gyro bias (`gyro`)

**What it corrects.** The gyro's zero-rate offset: it reports a small rotation rate (typically
under 1 °/s) when it's not rotating at all.

**Why it matters.** The flight firmware integrates the gyro to track attitude (tilt), which is
used to turn body-frame acceleration into vertical acceleration. A 0.5 °/s bias becomes 5° of
false tilt after 10 s. Gyro bias is the dominant error over a short rocket flight.

**How it works.** With the board motionless, the average gyro output over 30 s is the bias. It is
stored per axis along with the noise level and the chip temperature at the time. The capture is
rejected if the accelerometer or gyro spread shows the board moved. It also reports drift between
the first and second half of the capture, so you can see whether the board was still warming up.

**What it doesn't do.** Gyro scale-factor calibration needs a turntable or another known rotation
rate. RocketLoggerV2.md section 3.4 notes bias removal is usually enough for short flights, so
it isn't done.

**In flight.** Bias drifts with temperature, so the flight firmware also re-estimates the
remaining gyro bias while it sits still on the pad. The stored value gives it a good starting
point.

### 4.4 Verify (`verify`)

This applies the stored calibration to 3 s of still data and checks the result: |a| within 1% of
1 g (LSM6DSO32) or 5% (ADXL375), and gyro within 0.3 °/s of zero. It's quick, and it's the
static test in pre-flight checklist item 1 (RocketLoggerV2.md section 8). Run it after any
reflash, re-mount or long storage. It also warns if the current IMU ranges differ from the ones
the calibration was taken at.

### 4.5 Barometer bench test (`baro`)

**What it checks.** The BMP280 is read for 60 s or more at its flight settings (×16 pressure
oversampling, IIR filter coefficient 16) and the tool reports:
- **Ground pressure (p0):** the average.
- **Noise:** standard deviation, converted to metres of altitude.
- **Drift:** a linear fit of pressure against time, in Pa/min and metres over the test.
- **Steps and spikes:** the largest jump between readings and the number of readings beyond 3σ.

It passes if drift is under 1 m, noise under 0.5 m, and the largest step under 1 m.

**Why it isn't stored.** Ground pressure changes with the weather by several hPa a day, which
is tens of metres of altitude. The flight firmware averages p0 on the pad in its Calibration state
at every boot instead (RocketLoggerV2.md section 3.4, "Barometer calibration").

**Air temperature is handled on the pad too.** Converting pressure to height assumes 15 °C air;
height per pascal grows with air temperature, about 0.35% per °C (roughly 100 m too high on a
3 km flight on a 5 °C day). The flight firmware takes one BMP280 temperature reading in the first
second after power-on and scales baro height to match, falling back to 15 °C if the reading is
outside -20 to 45 °C. That's why the pre-flight checklist asks you to let the logger acclimatise,
unpowered, in open shaded air before powering it on at the pad. The WiFi portal can override the
value (*Pad air temperature*) if the logger had to be powered on warm. Nothing here needs the
calibration firmware. This test is
pre-flight checklist item 2: it proves the sensor is quiet and steady, so a bad sensor or a
draft-prone mounting gets caught on the bench.

### 4.6 I2C bus budget (`bus`)

**What it checks.** All three sensors share one 400 kHz I2C bus. RocketLoggerV2.md section 3.3
estimates that 833 / 800 / 100 Hz reads use about 48% of the bus, and recommends staying under
60 to 70%. This test does those reads for real and reports, per sensor: the rate achieved, read
time (average and maximum), the longest gap, late reads (gap over 1.5× the period), and I2C
errors. It also gives the bus load, both theoretical and measured.

**Why.** The bit-count estimate ignores driver overhead, clock stretching and bus capacitance.
Rising read times, late reads or any I2C errors on the bench mean flight data would have gaps.

## 5. How the flight firmware uses the results

The calibration firmware and the flight firmware share
[`calibration/include/cal_store.h`](../calibration/include/cal_store.h), which defines the stored
record and the helper functions. The flight firmware (`logger/`) already includes it:

- `calLoad(cal)` reads NVS namespace `rlcal`, key `data`. If nothing valid is stored, it returns
  false and fills identity values (no correction).
- `calApplyAccel(cal.lsm_acc, raw, out)` and `calApplyAccel(cal.adxl, raw, out)` apply
  `M·raw + b`. The ADXL375 scale match is already inside `cal.adxl`.
- `calApplyGyro(cal, raw, out)` subtracts the gyro bias.
- Inputs are in g and °/s using each chip's nominal datasheet sensitivity (LSM6DS3 at ±16 g is
  0.488 mg/LSB, LSM6DSO32 at ±32 g is 0.976 mg/LSB, ±2000 dps is 70 mdps/LSB, ADXL375 is 49 mg/LSB). Any driver works as long as
  it uses those.
- The flight firmware ignores the IMU calibration if it was taken at different ranges from
  the ones the firmware runs.
- Not from this tool, but measured by the flight firmware itself at every power-up: ground
  pressure p0 and the remaining gyro bias (10 s still on the pad, redone by *Recalibrate on pad*
  in the WiFi portal or `recal` on USB), and the pad air temperature for the baro height scale
  (see 4.5).

**Warm-up: calibrating vs flying.** For the calibration procedures, let the board warm up for
5 minutes first so the IMU offsets settle. For flying it's the other way round: power it on
cold, after it has acclimatised in outside air, so the first temperature reading is the air
temperature. The flight firmware's own pad calibration takes care of any IMU warm-up drift.

Changing the layout of `CalData` requires bumping `CAL_VERSION`. Older stored records are then
ignored, and the board needs recalibrating. Version 2 added the ADXL375 scale-match fields.

## 6. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| Scan says the IMU is an LSM6DS3 / LSM6DS3TR-C, not an LSM6DSO32 | Expected on the current board. `scan` prints the IMU's WHO_AM_I: 0x6C is an LSM6DSO32, 0x69 or 0x6A is an LSM6DS3-family chip. Those have no ±32 g range, so both the tool and the flight firmware run them at ±16 g, and a ±16 g calibration is applied in flight |
| Flight firmware says the IMU calibration was ignored (range mismatch) | The calibration was taken at a different `fs` from the one the flight firmware runs. Flash `calibration/`, leave `fs` at its default, redo `accel6`, `adxlscale` and `gyro` |
| Sensor `MISSING` on scan | Wiring, power or pull-ups. `scan` lists every address that answers. Expected addresses are LSM6DSO32 0x6A/0x6B, ADXL375 0x53/0x1D, BMP280 0x76/0x77. Nothing at all means SDA/SCL are swapped, there are no pull-ups, or the sensors are unpowered |
| `accel6` says the ADXL375 axes don't line up | The ADXL375 isn't mounted square to the IMU (axes must be parallel, any rotation by 90° is fine), or the board moved on one face. The IMU fit is still printed; nothing is saved. Re-run on a jig |
| `requestFrom(): i2cWriteReadNonStop returned Error -1` in the monitor | An I2C read failed, usually a loose wire or connector that moves when the board is handled. Re-seat the sensor wiring and run `bus 10 833 800 100`, wiggling the board gently: it must finish with zero errors before flight |
| Typed commands don't appear until Enter | The monitor sends a line on Enter. `monitor_echo = yes` in `platformio.ini` shows it as you type (in PlatformIO's monitor). Other serial monitors: turn on local echo, line ending CR or LF |
| `accel6` never starts capturing | The board isn't still enough (desk vibration, fan, hand on it), or it isn't flat enough for a face to read over 0.8 g |
| `accel6` keeps rejecting a face | Something moves during the 6 s capture. Use a heavier block, or put a folded towel under the desk surface's vibration source |
| `accel6` fails validation | The surface isn't level, or the board was propped at an angle on one face. A square block fixes most cases. A sensor loose on its headers also causes this |
| `adxlscale` says not enough shaking on an axis | Shake harder (above 2 g) and longer along that axis. The per-axis count on screen shows progress |
| `adxlscale` rejects most blocks as rotating | You're swinging the board in an arc. Keep the motion straight, as if sliding it back and forth on a rail |
| `adxlscale` factor outside 0.85-1.15 | The ADXL375 may be mis-wired, misconfigured or loose, or `accel6` was run with a bad ADXL375 capture. Re-run `accel6`, then `adxlscale` |
| `gyro` drift is large between halves | The board wasn't warmed up. Wait 5 minutes and re-run |
| `verify` passes one way up but fails another | The `accel6` fit is poor. Redo it with a better jig |
| `baro` shows drift or steps | Drafts, sunlight, or the sensor being touched. Cover it loosely (foam) and re-run. Persistent steps point to a bad sensor or power supply noise |
| `bus` shows errors or late reads | Long wires, weak pull-ups or too much bus capacitance. Shorten wires or use stronger pull-ups (2.2 kΩ), or lower the ADXL375 rate as section 3.3 suggests |

## 7. Reference

### Commands

| Command | Default | Purpose |
|---|---|---|
| `scan` | | I2C scan and sensor ID check |
| `fs <g> <dps>` | chip maximum (16 2000 on the LSM6DS3) | IMU ranges to calibrate at; leave at the default |
| `accel6` | | 6-position accelerometer calibration, both sensors |
| `adxlscale [s]` | 40 s | ADXL375 scale match against the IMU, all axes in one run |
| `adxlscale x\|y\|z [s]` | 20 s | Same, one axis per run; data adds up across runs until all three have 40 blocks |
| `adxlscale reset` | | Drop the collected shake data |
| `gyro [s]` | 30 s | Gyro bias |
| `verify [s]` | 3 s | Check the stored calibration |
| `baro [s]` | 60 s | Barometer bench test |
| `bus [s] [lsm] [adxl] [bmp]` | 5 s, 833 800 100 Hz | I2C load test |
| `live` | | Raw and calibrated values as CSV at 10 Hz |
| `show` | | Print the stored calibration, plus JSON |
| `dump` | | Last `accel6` face averages as CSV, for `tools/imu_cal_fit.py` |
| `save` / `clear` | | Write the current calibration to NVS / erase it |

### Pass limits

| Check | Limit |
|---|---|
| Still (LSM6DSO32) | gyro σ < 1 °/s, accel σ < 0.02 g per axis |
| Still (ADXL375) | accel σ < 0.25 g per axis |
| `accel6` validation | each axis within 0.01 g (LSM6DSO32) / 0.05 g (ADXL375) of its target on every face |
| `adxlscale` | ≥ 40 usable blocks per axis, factors 0.85-1.15, RMS mismatch < 3% |
| `verify` | \|a\| within 0.01 g / 0.05 g of 1 g, gyro < 0.3 °/s |
| `baro` | drift < 1 m, noise σ < 0.5 m, largest step < 1 m |
| `bus` | measured bus time < 70%, no I2C errors, under 1% late reads |

### Offline cross-check

`tools/imu_cal_fit.py` repeats the 6-position fit with numpy from the `dump` output:

```
python3 tools/imu_cal_fit.py dump.csv
```

It should print the same matrices as the board, to within rounding.
