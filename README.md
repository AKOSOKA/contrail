# rocket-logger
An all-in-one hobby rocketry flight computer using IMUs, barometric pressure data, and GNSS with LoRa telemetry to capture everything that happens from the launch pad to recovery.

## Layout

| Folder | What | Tooling |
|---|---|---|
| `logger/` | Rocket data logger firmware (Heltec Wireless Tracker) | PlatformIO |
| `ground_station/` | Ground station LoRa-to-USB bridge firmware (Heltec WiFi LoRa 32 V3) | PlatformIO |
| `calibration/` | Calibration and bench-test firmware for the logger board (IMU/gyro calibration, baro and I2C tests) | PlatformIO |
| `tools/` | Host-side helper scripts (offline IMU calibration fit) | Python 3 + numpy |
| `ground_station_gui/` | Laptop GUI | Processing (open the folder via File > Open) |

`packet.h` is duplicated in `logger/include` and `ground_station/include`; keep the two copies identical.
The ground station's USB serial output (read by the GUI) is specified in `ground_station/SERIAL_PROTOCOL.md`.
See `RocketLoggerV2.md` for the full system design.
