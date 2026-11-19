# rocket-logger
An all-in-one hobby rocketry flight computer using IMUs, barometric pressure data, and GNSS with LoRa telemetry to capture everything that happens from the launch pad to recovery.

## Layout

| Folder | What | Tooling |
|---|---|---|
| `logger/` | Rocket data logger firmware (Heltec Wireless Tracker) | PlatformIO |
| `logger/lib/flight_core/` | Hardware-free estimator: 3σ clipping, attitude, Kalman filter, flight state machine, pyro logic | plain C++ |
| `logger/sim/` | PC flight simulation that exercises `flight_core` | g++ |
| `ground_station/` | Ground station LoRa-to-USB bridge firmware (Heltec WiFi LoRa 32 V3) | PlatformIO |
| `calibration/` | Calibration and bench-test firmware for the logger board (IMU/gyro calibration, baro and I2C tests) | PlatformIO |
| `tools/` | Host-side helper scripts (offline IMU calibration fit) | Python 3 + numpy |
| `ground_station_gui/` | Laptop GUI | Processing (open the folder via File > Open) |

`packet.h` is duplicated in `logger/include` and `ground_station/include`; keep the two copies identical. Packet version 2 (flight state, Kalman, sensors) also moved the radio to 500 kHz bandwidth (now SF8, 22 dBm), so **reflash the logger and the ground station together**.
The ground station's USB serial output (read by the GUI) is specified in `ground_station/SERIAL_PROTOCOL.md`.
See `RocketLoggerV2.md` for the full system design, `docs/CALIBRATION.md` for sensor calibration and `docs/PREFLIGHT_CHECKLIST.md` for the first-time setup and pre-flight checklist.

## Logger firmware

Sensors on one I2C bus (SDA 46, SCL 45, 400 kHz), auto-detected at either address: BMP280, LSM6DSO32 (±32 g, 2000 dps; an LSM6DS3/DS3TR-C/DSL/DSR is also accepted and runs at ±16 g, with calibration only applied if it was taken at that range), ADXL375. Boot output lists every I2C address that answers. Missing sensors are re-probed every second on the ground. IMU calibration comes from the `calibration/` firmware (NVS); without it nominal sensitivities are used.

| Core | Task | Does |
|---|---|---|
| 1 | sensors (high priority) | 500 Hz IMU + high-g, 25 Hz baro (x16 oversampling, IIR 16) → estimator → log records |
| 1 | log writer (low priority) | RAM ring buffer → flash, so a slow write never delays a sample |
| 0 | comms | GNSS, LoRa telemetry (10 Hz) + listening for ground-station ACKs, TFT, WiFi portal |
| – | `loop()` | USB console: `status`, `i2c` (bus scan + IMU WHO_AM_I), `dump` (log as CSV), `erase`, `recal` |

Flight logic (`flight_core`):
- **Calibration → Ready** after 10 s of stillness: gyro bias residual, ground pressure and starting attitude come from that window; ground pressure keeps tracking weather drift on the pad.
- **±3σ spike clipping** on every IMU axis before the filters (raw values are what gets logged); barometer through a 5-sample median and a 3σ innovation gate.
- **Attitude** (Madgwick, accelerometer correction only on the pad) gives tilt-compensated vertical acceleration and a logged quaternion for later flight recreation.
- **Kalman filter** `[height, velocity, accel bias]`, gain-scheduled by state (IMU-led in boost, baro trust rising through coast, IMU ignored under canopy), with the barometer's ~0.65 s IIR lag modelled.
- **States**: Boost on > 2.5 g for 100 ms, Coast when vertical acceleration goes negative, Apogee when velocity stays ≤ 0 for 300 ms, Drogue after the drogue delay, Main at the main altitude while descending, Touchdown after 5 s still or 10 s below 1 m/s. **Pyro events (drogue, main, both backups) are logged only, never transmitted.**

Flash log (no SD card yet): a raw 4.9 MB `flightlog` partition (`logger/partitions.csv`) of 64-byte records (sensor raw + filtered, GNSS with fix quality/HDOP/PDOP, events, boot settings, calibration). 100 Hz in flight and for 10 s after landing, 1 Hz otherwise, and the last second before liftoff is kept in RAM and written at liftoff: about 12 minutes of flight-rate data fit. Nothing is erased automatically.

WiFi portal: join `RocketLogger-XXXX` (password `rocketlogger`), open http://192.168.4.1. Live status (state, link, GNSS, sensors, battery, log), basic settings (link phrase, frequency, telemetry rate, logging, pad air temperature override for the baro height correction), a hidden *Advanced* section with the four pyro timings and the liftoff threshold, CSV download and log erase. WiFi turns off at liftoff and back on 10 s after landing. The ground station listens on `LORA_FREQ_MHZ` with the link phrase `LINK_PHRASE_DEFAULT` from `packet.h`, so change those too if you change them in the portal.

Screen: state + link (`LK:UP` while the ground station's ACKs arrive), GNSS fix + sats, Kalman height/velocity (or the calibration countdown), battery + flash use, and a rotating row with sensor health (`I2C B+ L+ A+`), uptime and WiFi.

Simulation (pre-flight checklist item 9):
```
cd logger/sim
g++ -O2 -std=c++17 -I../lib/flight_core flight_sim.cpp ../lib/flight_core/flight_estimator.cpp -o flight_sim && ./flight_sim
```
