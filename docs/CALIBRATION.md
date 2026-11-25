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
3. [Step-by-step: full calibration session](#3-step-by-step-full-calibration-session) (accel, ADXL scale, gyro, verify, airframe alignment, gyro and baro checks)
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
| Airframe alignment | IMU, inside the assembled rocket | Which way the nose points in the IMU's frame (board tilt in the bay) | `align`: nose up, then roll in a cradle | Yes (NVS key `align`) |
| Gyro scale check | IMU gyro | Nothing (checks against a known rotation rate) | `live` + a phone or turntable | No |
| Baro height check | BMP280 | Nothing (checks height per pascal against a map) | `baro` at the bottom and top of a hill | No |
| Pad zero (automatic) | Gyro bias and ADXL375 offset | Turn-on and temperature shifts since the bench | Flight firmware, every pad calibration, and tracked while Ready | Logged, not stored |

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
- A square-sided block or 3D-printed calibration cube the board (or its sled) screws into, so
  each face sits flat. See [4.9](#49-printed-jigs) for what makes a good printed one. Calibrating
  the board in its final sled is even better, because the numbers then also absorb any tilt in
  how the sensors are soldered.
- For `align`: the assembled rocket and a cradle it can roll in (a V-block or the printed
  alignment tool, see [4.7](#47-airframe-alignment-align)).
- A USB cable and a serial monitor at 115200 baud (PlatformIO's monitor is set up in
  `calibration/platformio.ini`).

**Rules that apply to everything:**
- Calibrate with the sensors **rigidly** attached. If a sensor breakout can wobble on its wires or
  headers, the calibration is meaningless.
- **Calibrate at the temperature the board runs at, not room-cold.** Power it on and leave it
  15 to 20 minutes first, ideally with a box or cloth over it so it warms the way it does in the
  closed bay. On flight 1 the board went from 12 °C to 24 °C in the bay before launch. That
  matters most for the accelerometer fit (`accel6`), which is not redone on the pad. The gyro
  bias and the ADXL375 offset *are* re-measured on the pad every flight, so their bench
  temperature matters less.
- Any time you re-mount or re-solder a sensor, calibrate again.
- Press **Enter** to abort a running procedure.

## 3. Step-by-step: full calibration session

Do these in order. Steps 1 to 6 take about 10 minutes plus the warm-up; step 7 needs the assembled rocket; steps 8 and 9 are checks you can do another day.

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

**Using a printed cube:** screw the board (or its sled) into the cube so it can't shift, rest
each face on the same flat spot of the desk, and keep your hands off it during the capture. The
cube's faces define the "true" axes, so a cube that is not square puts its error straight into
the fit (1° out of square is about 0.017 g of cross-axis error). Check it against a set square
before using it ([4.9](#49-printed-jigs)).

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

### Step 7: airframe alignment (`align`)

Do this with the logger mounted in the rocket exactly as it flies. Redo it whenever the board,
its sled or the av-bay is rebuilt or could seat differently. Full background in
[4.7](#47-airframe-alignment-align).

1. Assemble the rocket (motor optional) with the logger powered from USB or its battery.
2. Type `align` (or `align 8` for eight roll positions instead of four).
3. **Step 1, nose up:** stand the rocket nose up, roughly vertical (leaning in a corner is fine),
   and let go. It captures after 1 s of stillness (3 s capture). This only tells nose from tail.
4. **Step 2, roll:** lay the rocket in the cradle with your reference mark (for example the rail
   buttons) facing straight up, and let go. Then roll it about its long axis about 90° at a time
   (45° for `align 8`), letting go each time. Each position captures by itself once it's still;
   positions closer than about 54° (27° for `align 8`) to an earlier one are ignored. Don't slide it along the
   cradle between positions.
5. It prints the nose axis, how far it is from the board's -Y axis (the board tilt in the bay),
   the fit residual and the cradle slope, then saves if it passes:
   ```
   airframe alignment: nose [+0.0123 -0.9962 +0.0864] (5.01 deg from -Y), mark [...],
     4 positions, fit rms 0.08 deg, cradle slope +1.92 deg
   Saved to NVS (key 'align'). The logger uses it from its next boot.
   ```
6. `align show` prints it again; `align clear` erases it (the logger then assumes nose = -Y).

### Step 8 (recommended): gyro known-rate check

This checks the gyro's scale and signs against something whose rotation rate you know. Nothing is
stored; it's a pass/fail check you redo after any hardware change. Pick one reference:

- **A phone** (any recent phone gyro is good to 1 to 2%). Install a sensor app that shows rotation
  rate, for example *phyphox* ("Gyroscope (rotation rate)"). Tape or strap the phone and the
  logger flat to the same stiff board or the calibration cube, with the phone's axes parallel to
  the board's.
- **A record turntable**: 33⅓ rpm is exactly 200 °/s, 45 rpm is 270 °/s (turntables hold speed to
  well under 1%). Tape the board flat near the centre.
- **A lazy Susan or office chair** with the phone on it, if you have neither.

Then:
1. Type `live`. It streams CSV at 10 Hz; the calibrated gyro columns are `cgx,cgy,cgz` (°/s).
2. Spin about one board axis at a steady rate for 5 to 10 s. Note the steady `cg` value for that
   axis and the phone's (or the turntable's) rate. On a turntable, the axis pointing up reads
   +200 °/s if the platter turns anticlockwise seen from above, -200 °/s if clockwise.
3. Repeat for the other two axes (put the cube on another face).
4. **Pass:** each axis within 3% of the reference, the right sign (right-hand rule: thumb along
   +axis, fingers curl the positive way), and the two off axes near zero. A wrong sign or an axis
   swap is a wiring or driver fault; fix it before flying. 3 to 5% is worth noting; over 5% means
   something is wrong with the IMU or its configuration.

Press Enter to stop `live`. With a phone you can also save its log and the `live` output and
compare them offline.

### Step 9 (optional): barometer, height and I2C bus checks

- `baro 120`: leave the board still, out of drafts and sun, for 2 minutes. It prints ground
  pressure, noise in metres, drift over the test, and any spikes. You want `PASS: flat and
  stable`.
- **Height check** (no vacuum chamber needed, see [4.5](#45-barometer-bench-test-baro)): run
  `baro 60` at the bottom and the top of a hill or tall building whose height difference you know
  from a map, then at the bottom again, and compare.
- `bus 10 833 800 100`: runs the three sensors at flight-like rates for 10 s and prints the rates
  actually achieved, read times, late reads and I2C errors. You want `PASS` with zero errors.

### Step 10: back to flight firmware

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

**Early boost as a reference.** The motor burn itself, which sits between 2 g and the IMU's range
for most motors, is another chance to compare the two sensors. Since the flight-2 firmware the
flight log stores the ADXL375 as a calibrated **mean** over each log row (`hx_g,hy_g,hz_g`, same
window as the IMU average) plus its peak in `hg_peak_g`, so after a flight the same fit can be run
on the boost rows where the IMU isn't clipped (`sat` column 0).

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

**What it doesn't do.** It doesn't correct the gyro's scale factor. That is checked, not
calibrated, against a known rate (Step 8, [4.8](#48-gyro-known-rate-check)). RocketLoggerV2.md
section 3.4 notes bias removal is usually enough for short flights.

**In flight.** Bias moves with temperature and changes a little at every power-on, so the flight
firmware re-measures it in its pad calibration, and keeps following it slowly (30 s time
constant) while the rocket sits still in Ready, so it tracks the board warming up in the bay. On
flight 1 the pad calibration was 22 minutes old at liftoff and the bias had moved by up to
0.74 °/s; that tracking is the fix. The stored bench value only gives it a starting point.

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

**Height check against a map (instead of a vacuum chamber).** What matters for flight data is the
*height per pascal*, not the absolute pressure: the logger measures ground pressure on the pad
and only uses differences from it. So taking the board to sea level and comparing with a weather
report only checks the absolute offset, which cancels out anyway. Instead, check a known height
difference:

1. Find two places with a known height difference of at least 100 m, ideally 200 m or more: map
   spot heights or trig points at the bottom and top of a hill road, or the ground floor and roof
   of a tall building with a published height.
2. Run the calibration firmware from a battery or laptop. At the bottom, let the board settle out
   of the wind for a few minutes, run `baro 60`, and note `p0` and the outdoor air temperature (a
   thermometer in the shade, not the board's own reading, which runs warm).
3. Go up, repeat at the top, then come back and repeat at the bottom. Average the two bottom
   readings to cancel weather drift. Keep the whole run under an hour.
4. Work out the height difference with the mean air temperature T in °C:
   ```
   dh = 29.27 * (T + 273.15) * ln(p_bottom / p_top)     (m)
   ```
5. **Pass:** within 2% of the map difference (plus about 1 m for the sensor's relative accuracy).
   A larger error at the right temperature means a sensor problem; a matching result means any
   difference in flight comes from temperature, lag or venting, not the sensor.

The temperature matters: using 15 °C on a 5 °C day reads 3.5% high. The flight firmware takes it
from the BMP280 at power-on (or from the portal's *Pad air temperature*), as below.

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

If the BMP280 isn't answering at power-on (the sensor board is plugged in after the battery),
the flight firmware takes the pad temperature from its first reading instead, as long as that
comes within 3 minutes of power-on, and logs a `baro late` note. After that it falls back to
15 °C, so plug the sensor board in promptly or set *Pad air temperature* in the portal.

### 4.6 I2C bus budget (`bus`)

**What it checks.** All three sensors share one 400 kHz I2C bus. RocketLoggerV2.md section 3.3
estimates that 833 / 800 / 100 Hz reads use about 48% of the bus, and recommends staying under
60 to 70%. This test does those reads for real and reports, per sensor: the rate achieved, read
time (average and maximum), the longest gap, late reads (gap over 1.5× the period), and I2C
errors. It also gives the bus load, both theoretical and measured.

**Why.** The bit-count estimate ignores driver overhead, clock stretching and bus capacitance.
Rising read times, late reads or any I2C errors on the bench mean flight data would have gaps.

### 4.7 Airframe alignment (`align`)

**What it measures.** Which direction the rocket's nose points in the IMU's own axes. The flight
firmware needs it to know the rocket's tilt from vertical, to separate roll (spin about the long
axis) from pitch and yaw, and to know when the gyro has clipped on an axis that matters. Before
this step the firmware assumed the board's -Y axis points at the nose. On flight 1 the
telemetry tilt read 95° on the rail because the setting was +Z, and the 13° the IMU saw on the
rail couldn't be split into rail angle and board tilt in the bay.

**How it works.** Lying in a cradle and rolled about its long axis, the rocket's gravity readings
all sit on a cone around the nose axis (a flat circle if the cradle is level). The nose axis is
the normal of the plane through them, found as the eigenvector of their covariance with the
smallest eigenvalue. A cradle that slopes along the rocket only shifts the plane, so the axis is
still right; the slope is reported. The nose-up capture only picks the sign (nose, not tail).
The first roll position's "up" direction is stored as the reference mark.

**Checks before saving:** fit residual under 0.5°, readings spread right round the rocket (not
rocked back and forth), cradle slope under 10°, and the nose-up capture within 30° of the result.

**What makes a good cradle.** Two V-blocks (or a printed alignment tool with two V supports) at
least a third of the rocket's length apart, so the tube rolls about its own centreline. It
doesn't need to be level, but it must not rock. The tube must be straight where it touches the
V's: a creased or bent tube (as on flight 1) gives a wrong axis. Mark the roll positions on the
tool if you like, but they don't need to be exact; ±10° is fine.

**Accuracy.** About as good as the accelerometer calibration: typically 0.1 to 0.3°.

**Mount it the same way every time.** If the sensor board unplugs or comes out of the bay to
connect the battery, it must go back in exactly the same position (keyed sled, screws, not foam
or tape), or the alignment is wrong for that flight. If it can't, redo `align` after every
rebuild. The pad tilt the logger reports in Ready is a quick check: on a vertical rail it should
match the rail angle.

### 4.8 Gyro known-rate check

**What it checks.** The gyro's scale factor (the datasheet allows a few percent), its signs and
axis order. A scale error turns directly into attitude error during fast rotation: 3% of a 90°
pitch-over is about 3°. A wrong sign or swapped axis makes the attitude useless.

**Why it's a check and not a calibration.** Bias removal is the big one for short flights (4.3),
and a hand-held reference is only good to about 1 to 2%, not much better than the chip. So the
check catches faults rather than tuning numbers. If it shows a consistent error over 3% on an
axis on two different references, that's worth adding as a correction later.

**Why the off axes matter.** If the board is tilted on the turntable, the spin shows up on two
axes. The rate is then the length of the whole vector, sqrt(cgx² + cgy² + cgz²), not one axis.

### 4.9 Printed jigs

**Calibration cube (for `accel6`).** The six faces are the reference, so:
- Print it with the faces you will rest it on against the print bed or as vertical walls, not
  on top surfaces, and with enough walls and infill (4 walls, 30%+) that it doesn't flex.
- Check every pair of adjacent faces with a set square: a gap of 0.5 mm over 30 mm is 1°.
  Sand or reprint until it's square.
- Hold the board (or its sled) with screws or a snug pocket, PCB parallel to one face. A board
  that rocks in the pocket ruins the fit.
- Rest it on the same flat, hard spot for every face, not a mat or tablecloth.

**Alignment tool (for `align`).** Two V-blocks joined by a stiff rail, sized for the body tube,
far enough apart to support the tube near each end of the av-bay section and the fin can. A 90°
V is a good default. Optional: a collar with 4 or 8 flats, or engraved marks every 45° or 90°,
to make the roll positions repeatable.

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
- `alignLoad(align)` reads key `align` in the same namespace: the nose axis from `align`. Without
  it the firmware uses nose = -Y and says so at boot and in the log.
- Not from this tool, but measured by the flight firmware itself on the pad (10 s still, at
  power-up and again with *Recalibrate on pad* in the WiFi portal or `recal` on USB):
  - ground pressure p0,
  - the remaining gyro bias,
  - the **ADXL375 offset**: its reading is re-zeroed so it agrees with the (better) IMU on gravity.
    Flight 1 showed the ADXL375 offsets had moved about 0.2 g per axis since the bench
    calibration. A shift over 1 g on any axis is refused as a fault and flagged
    (`adxl_zero_ok` 0 in the log, *ADXL pad zero: not done* in the portal),
  - and the pad air temperature for the baro height scale (see 4.5).
- While it sits still in Ready it keeps following the gyro bias and the ADXL375 zero slowly
  (30 s time constant), so a long wait on the pad doesn't leave stale values. It pauses whenever
  the rocket is moved.
- In flight it uses the IMU below about 12 g and blends to the ADXL375 by 14 g (or as soon as the
  IMU clips), so boost acceleration is no longer cut off at 16 g. If the gyro clips on a pitch or
  yaw axis or the rocket tumbles, it stops trusting the attitude and switches to a baro-led
  estimate with a drag-based apogee detector (the `IMU_LOST` event).
- Every boot logs the complete calibration it is using (all matrices, offsets, gyro bias, ADXL
  scale, nose axis, read mode) as text rows, plus the reset reason and which sensors answered at
  power-on, so a flight log can be re-processed without the board.

**Warm-up: calibrating vs flying.** For the calibration procedures, calibrate at the board's
running temperature (powered 15 to 20 minutes, covered), see section 2. For flying it's the other
way round: power it on cold, after it has acclimatised in outside air, so the first temperature
reading is the air temperature. The pad calibration and the Ready tracking take care of the
gyro and ADXL375 drift as it warms up. Do the pad calibration (`Recalibrate on pad`) as the last
thing on the rail.

Changing the layout of `CalData` requires bumping `CAL_VERSION`. Older stored records are then
ignored, and the board needs recalibrating. Version 2 added the ADXL375 scale-match fields. The
alignment is a separate record (`AlignCal`, key `align`, its own version), so adding it didn't
touch the existing calibration.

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
| `gyro` drift is large between halves | The board wasn't warmed up. Leave it powered 15 minutes and re-run |
| `verify` passes one way up but fails another | The `accel6` fit is poor. Redo it with a better jig |
| `align` never captures in step 2 | It only captures when the reading is 60 to 120° from the nose-up capture (the rocket is lying down) and at least ~54° of roll from earlier positions. Roll it further. If step 1 was captured by mistake while the rocket was lying down, press Enter and start again |
| `align` fails on fit residual | The rocket slid along the cradle, the cradle rocks, or the tube is bent where it sits in the V's |
| `align` result is far from -Y | That's the board's real tilt in the bay, which is what it's for. Over ~10° is worth fixing mechanically |
| Gyro check reads a few % off on all axes the same way | Check the reference first (turntable speed, phone app). If two references agree, note the scale error |
| Gyro check: wrong sign or swapped axis | Driver or wiring fault. Don't fly until it's fixed |
| Height check is off by more than 2% | Wrong air temperature first (use a shaded thermometer, not the board). Then weather change during the run (use the bottom-top-bottom average) |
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
| `align [n]` | 4 positions | Airframe alignment: nose up, then n roll positions in a cradle (3 to 12) |
| `align show` / `align clear` | | Print / erase the stored airframe alignment |
| `live` | | Raw and calibrated values as CSV at 10 Hz (also used for the gyro known-rate check) |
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
| `align` | fit rms < 0.5°, positions spread round the rocket, cradle slope < 10°, nose-up within 30° |
| Gyro known-rate check (manual) | each axis within 3% of the reference, correct sign |
| Baro height check (manual) | within 2% (+1 m) of the map height difference |

### Offline cross-check

`tools/imu_cal_fit.py` repeats the 6-position fit with numpy from the `dump` output:

```
python3 tools/imu_cal_fit.py dump.csv
```

It should print the same matrices as the board, to within rounding.
