# Calibration and bench-test firmware

Separate firmware for the logger board (Heltec Wireless Tracker) that runs the non-flight
procedures from `RocketLoggerV2.md`: IMU and gyro calibration, the barometer bench test and
the I2C bus budget check. Results are stored in NVS, so you can flash this, calibrate, then
flash the flight firmware and it still has the numbers.

Sensors are expected on I2C SDA 46 / SCL 45: LSM6DSO32 (0x6A/0x6B), ADXL375 (0x53/0x1D),
BMP280 (0x76/0x77). Missing sensors are skipped.

## Use

1. Open this `calibration/` folder in PlatformIO, upload, and open the serial monitor (115200).
2. It scans the bus on boot and prints the command list. The TFT shows which sensors were found
   and what's calibrated, and prompts you during each procedure.
3. Press Enter to abort a running procedure.

| Command | What it does |
|---|---|
| `scan` | I2C scan and sensor ID check |
| `fs 32 2000` | Set LSM6DSO32 ranges. **Use the same ranges as the flight firmware**, before calibrating |
| `accel6` | Guided 6-position calibration of both accelerometers (section 3.4) |
| `gyro 30` | Gyro bias over 30 s with the board motionless (section 3.4 step 7) |
| `verify` | Checks the stored calibration in the current pose: \|a\| = 1 g, gyro near 0 (checklist 8.1) |
| `baro 120` | Ground pressure, noise, drift and spike check (checklist 8.2) |
| `bus 10 833 800 100` | Reads LSM / ADXL / BMP at those rates and reports achieved rates, read times, late reads, errors and bus load (section 3.3) |
| `live` | Streams raw and calibrated values as CSV at 10 Hz |
| `show` / `dump` | Print the stored calibration (plus JSON) / the last `accel6` face averages as CSV |
| `save` / `clear` | Write the current calibration to NVS / erase it |

### 6-position accelerometer calibration

Put the board on a flat, level surface (a square block or 3D-printed jig is best) and turn it so
each face points up in turn: +X, -X, +Y, -Y, +Z, -Z, in any order. Each time it has been still
for 1 s on a face it hasn't captured yet, it averages 6 s of data. If anything moves during the
capture (gyro or accel spread over the limit), the face is rejected and you just try again.

After all six it fits `cal = M * raw + b` per sensor by least squares (bias, scale and axis
skew), checks every face reads within 1% of ±1 g (5% for the ADXL375, which is 49 mg/LSB), and
saves only if that passes. The LSM6DSO32 and ADXL375 are captured together, and each sensor's
faces are detected from its own axes, so they don't need to be mounted in the same orientation.

`tools/imu_cal_fit.py` repeats the fit offline with numpy from the `dump` output, as a cross-check:

```
python3 tools/imu_cal_fit.py dump.csv
```

## Using the calibration in the flight firmware

`include/cal_store.h` is header-only and is the contract between this tool and the logger:

```cpp
// platformio.ini: build_flags = ... -I ../calibration/include
#include "cal_store.h"
CalData cal;
bool haveCal = calLoad(cal);                // identity defaults if nothing stored
float raw[3] = {ax_g, ay_g, az_g}, acc[3];  // nominal-sensitivity values in g
calApplyAccel(cal.lsm_acc, raw, acc);       // or cal.adxl for the ADXL375
calApplyGyro(cal, gyroRawDps, gyroDps);
```

Values are in g and deg/s using each sensor's nominal datasheet sensitivity, so any driver
library works, but the LSM6DSO32 must run at the ranges stored in `cal.lsm_acc_fs_g` /
`cal.lsm_gyro_fs_dps`. Ground pressure (p0) is not stored: the flight firmware should average it
on the pad in its Calibration state, because it changes with the weather.
