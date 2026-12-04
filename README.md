# Contrail
An all-in-one hobby rocketry flight computer using IMUs, barometric pressure data, and GNSS with LoRa telemetry to capture everything that happens from the launch pad to recovery.


## Hardware / iteration

The logger started as a stock GPS tracker and is turning into a purpose-built flight computer. Each version keeps the same Heltec Wireless Tracker V1.1 (ESP32-S3, SX1262 LoRa, UC6580 L1+L5 GNSS) as the core.

| | **V1: stock tracker** | **V2: custom firmware + perfboard sensors** | **V3: custom carrier PCB** (boards arriving soon) |
|---|---|---|---|
| Status | Retired | Flown on flight 1, 2026-11-21 | Designed 2026-11-25, sensors hand-fitted on arrival |
| Board | Heltec Wireless Tracker V1.1 | Tracker V1.1 on a perfboard carrier in a printed sled | Tracker V1.1 on removable header sockets on an 84 x 28 mm 2-layer carrier PCB (JLCPCB) |
| Firmware | Meshtastic, tracker mode | This repo: 500 Hz sensor task, Kalman filter, flight state machine, flash log, WiFi portal | V2 firmware plus the post-flight-1 revisions below, and new LSM6DSV320X / BMP581 drivers (not written yet) |
| What it measures | GPS position only (a separate ESP32 logged barometric pressure) | Full flight: acceleration, rotation, pressure altitude, GNSS | Same, with a wider range and lower noise |
| IMU | None | LSM6DS3 breakout module at 0x6B, ±16 g / 2000 dps | LSM6DSV320X at 0x6A: ±16 g low-g plus ±320 g high-g accel, ±4000 dps gyro |
| High-g accelerometer | None | ADXL375 breakout module at 0x53, ±200 g | Built into the LSM6DSV320X (ADXL375 dropped) |
| Barometer | None | BMP280 breakout module at 0x76 | BMP581 at 0x46 (about ±6 Pa relative accuracy) |
| Sensor wiring | n/a | Off-the-shelf breakout modules soldered to perfboard, I2C SDA 46 / SCL 45, polled | Sensors on the PCB under the Tracker, same I2C pins, interrupts on IO5 (IMU INT1) and IO7 (baro INT) |
| Logging | None on the tracker (barometric pressure on the separate ESP32) | 4.9 MB onboard flash, 100 Hz in flight (microSD module on the perfboard, not used by the firmware yet) | Same |
| Telemetry | Meshtastic position packets | 868 MHz, SF8 / 500 kHz, 22 dBm, 10 Hz, with ground station ACKs | Same |
| LoRa antenna (rocket) | Included 1/4-wave stubby antenna (SMA, on a U.FL pigtail) | Taoglas FXP280 868 MHz flex antenna | Taoglas FXP280 flex |
| GNSS antenna (rocket) | Onboard ceramic patch | Onboard ceramic patch | Waveshare L1/L2/L5 active helix on the U.FL port (needs the Tracker's 0 Ω GNSS resistor rotated) |
| Power | 18650 cell shared with the ESP32 baro logger | 1S LiPo wired to the Tracker | 1S LiPo on screw terminals, arming-switch terminals with bypass jumper, reverse-polarity P-FET, VBAT wired to the Tracker's battery pad |
| Deployment | n/a | Missile Works RRC3+ (the logger never fires charges) | Same |

<table>
<tr>
<td align="center" width="33%"><img src="docs/images/hardware/v2_tracker_perfboard.jpg" alt="Wireless Tracker mounted to the perfboard"><br><sub><b>V2</b>: the Wireless Tracker mounted to the perfboard</sub></td>
<td align="center" width="33%"><img src="docs/images/hardware/v2_sensor_perfboard.jpg" alt="V2 sensor perfboard with LSM6DS3, ADXL375 and BMP280 breakouts"><br><sub><b>V2</b>: sensor perfboard with the LSM6DS3, ADXL375 and BMP280 (HW-611) off-the-shelf breakout modules, plus a microSD module (blue)</sub></td>
<td align="center" width="33%"><img src="docs/images/hardware/v3_carrier_pcb_render.png" alt="V3 carrier PCB render"><br><sub><b>V3</b>: carrier PCB v1.0 render (IMU U1 and baro U2 under the Tracker, battery and switch terminals on the tab)</sub></td>
</tr>
<tr>
<td align="center" colspan="2"><img src="docs/images/hardware/v1_av_sled.jpg" alt="V1 avionics stack beside the nose cone" width="80%"><br><sub><b>V1</b>: avionics stack, with the Wireless Tracker and its 1/4-wave stubby antenna at the top and the separate ESP32 barometric pressure logger below, beside the 38 mm nose cone</sub></td>
<td align="center"><img src="docs/images/hardware/v2_lipo_flex_antenna.jpg" alt="V2 with LiPo and FXP280 flex antenna"><br><sub><b>V2</b>: with the 1S LiPo and the Taoglas FXP280 flex antenna (still on its adhesive backing)</sub></td>
</tr>
</table>

### Firmware changes since flight 1

Flight 1 ended at T+0.8 s when a creased lower tube folded at max-q (about 270 m/s), followed by a hard landing; the flash log survived. Full analysis in [`flight_reports/2026-11-21_flight1/`](flight_reports/2026-11-21_flight1/). The flight-2 firmware (commit `e3385ed`, 2026-11-25) fixes what the log showed:

- **ADXL375 fusion** above about 12 to 14 g or whenever the LSM6DS3 clips (it sat clipped at 16 g for the whole 35 to 50 g boost).
- **Pad re-zero**: the ADXL375 is zeroed against the IMU at every pad calibration, and gyro bias and ADXL zero keep tracking while in Ready.
- **Airframe nose axis** from the new `align` calibration step replaces the fixed up axis.
- **Attitude-lost detection** (gyro clip or tumble) with a baro-led, drag-based apogee fallback.
- **FIFO reads** for the LSM6DS3 and ADXL375, falling back to polling.
- **Late sensors**: pad temperature taken from the first baro reading within 3 minutes when a sensor is missed at power-on.
- **More in the log**: full calibration, reset reason, sensors present at boot, ADXL mean and peak, clip flags.
- **Screen** turns off 5 s after boot to save power; the USER button wakes it.
- **Simulator**: a 35 g high-thrust case, and `replay_log` re-runs a recorded flight CSV.

### Ground station

| | **V1** | **V2 (current)** |
|---|---|---|
| Hardware | Heltec WiFi LoRa 32 | Heltec WiFi LoRa 32 V3.2 in a printed case, USB to a laptop |
| Antenna | Included 1/4-wave stubby antenna | Taoglas Meteor FW.86 868 MHz whip on SMA (U.FL-to-SMA pigtail) |
| Firmware | Meshtastic, client mode | This repo: LoRa-to-USB bridge with a checksummed serial protocol, uplink ACKs so the logger shows `LK:UP`, optional second SX1262 for diversity receive, OLED flight state and link stats page |
| Display | Meshtastic client | Processing GUI: flight state, Kalman / baro / GNSS altitude, velocity, raw sensors, GNSS quality, RSSI / SNR, map track with offline OSM tiles, CSV recording |

<table>
<tr>
<td align="center" width="40%"><img src="docs/images/hardware/ground_station_v32.jpg" alt="Ground station: Heltec V3.2 in a black case with whip antenna"><br><sub>Heltec V3.2 ground station with the whip antenna, OLED on the stats page</sub></td>
<td align="center" width="60%"><img src="docs/images/hardware/ground_station_gui.png" alt="Ground station GUI"><br><sub>Ground station GUI (demo data)</sub></td>
</tr>
</table>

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
See `docs/RocketLoggerV2.md` for the full system design, `docs/CALIBRATION.md` for sensor calibration and `docs/PREFLIGHT_CHECKLIST.md` for the first-time setup and pre-flight checklist.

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

## License

Firmware, tools and the GUI are under the [MIT License](LICENSE). The PCB design files in `logger_pcb/` are under the [CERN Open Hardware Licence v2, Permissive](logger_pcb/LICENSE) (CERN-OHL-P-2.0).
