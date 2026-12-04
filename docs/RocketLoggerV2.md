# Rocket Flight Data Logger & Ground Station — System Overview

## 1. System Architecture (Top Level)

```
                         ROCKET AIRFRAME
 ┌────────────────────────────────────────────────────────────┐
 │  Heltec Wireless Tracker (ESP32-S3 + SX1262 + UC6580 GNSS)  │
 │                                                              │
 │   I2C bus 1: BMP280 (baro)  ── LSM6DSO32 (±32g IMU)         │
 │              ADXL375 (±200g high-g accel)                   │
 │   SPI bus:   Generic microSD reader module                  │
 │   Internal:  QSPI/SPI flash (onboard, for redundant log)    │
 │                                                              │
 │   Firmware: FSM (CATS Vega-style) + sensor fusion +         │
 │             Kalman filter + pyro logic (log-only) +         │
 │             WiFi AP config portal                           │
 │                                                              │
 │   Onboard status display: FSM state, GNSS fix Y/N,          │
 │              LoRa link status (connected/lost), diagnostics │
 │                                                              │
 │   Outputs: SD card CSV/bin log, flash log,                  │
 │            LoRa telemetry (10 Hz, state+KF+link data only — │
 │            pyro channels NOT transmitted)                   │
 └───────────────────────────┬──────────────────────────────────┘
                              │ LoRa (SX1262, 868 MHz EU)
                              ▼
                         GROUND STATION
 ┌────────────────────────────────────────────────────────────┐
 │  Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)                 │
 │   - Receives LoRa telemetry frames (diversity RX, 2 antennas)│
 │   - Onboard status display: link connected/lost, RSSI/SNR   │
 │   - Passes frame over USB-serial (frame-based protocol)     │
 └───────────────────────────┬──────────────────────────────────┘
                              │ USB Serial (CDC, e.g. 115200+ baud)
                              ▼
                         LAPTOP (GUI)
 ┌────────────────────────────────────────────────────────────┐
 │  Processing (Java-based IDE) application                    │
 │   - Serial parser → decodes frames                          │
 │   - Computes "time since last packet" locally               │
 │   - Live map (position), FSM state indicator,               │
 │     Kalman-filtered altitude/velocity, raw sensor gauges,   │
 │     link-quality (RSSI/SNR) chart                            │
 │   - Optional CSV logging on ground-station side for backup  │
 └────────────────────────────────────────────────────────────┘
```

The key architectural decision already present in your prior work [file:2][file:4] is separation of concerns: raw + filtered data are both logged so a bad onboard Kalman tune never destroys the ability to re-process offline — this is carried through consistently in the logger, telemetry frame, and ground-station display design below.

---

## 2. Logger Hardware

### 2.1 Core board — Heltec Wireless Tracker
The Wireless Tracker integrates exactly the three subsystems you need in one PCB: an ESP32-S3FN8 (dual-core Xtensa LX7, 240 MHz, 512 KB SRAM, 8 MB flash), a Semtech SX1262 LoRa transceiver, and a UC6580 multi-constellation GNSS chip (GPS/GLONASS/BDS/Galileo/NavIC/QZSS, L1+L5, up to 20 Hz update, ~1 m accuracy class) [web:21][web:25]. It exposes 2×I2C and 2×SPI buses plus a healthy GPIO/ADC count, which comfortably covers your sensor stack [web:21].

| Bus | Device | Purpose |
|---|---|---|
| I2C1 | BMP280 | Barometric altitude, temperature |
| I2C1 | LSM6DSO32 | ±4/±8/±16/±32 g accel + gyro (main flight IMU) |
| I2C1 (or 2nd addr) | ADXL375 | ±200 g high-g accel (captures ejection/impact events IMU may clip on) |
| SPI | Generic SD module | Primary bulk data log |
| Internal QSPI | Onboard 8 MB flash | Redundant/backup log, survives SD failure |

Since BMP280, LSM6DSO32, and ADXL375 are all I2C-capable, put them on one bus with distinct addresses (BMP280 defaults 0x76/0x77, LSM6DSO32 0x6A/0x6B, ADXL375 0x53/0x1D) — no address conflicts expected, so a single I2C bus at 400 kHz (Fast Mode) is workable; if bus contention becomes a problem at your target polling rate, the second I2C or SPI-mode ADXL375 is a fallback since the ADXL375 supports SPI natively [web:20].

### 2.2 Antenna decision

| Function | Stock | Alternative | Recommendation |
|---|---|---|---|
| GNSS | Integrated patch (linear/RHCP ceramic patch on PCB) | External QFH (quadrifilar helix) | QFH gives true RHCP gain and a wider effective beamwidth than a small patch, historically the preferred low-cost, high-performance choice for GNSS/weather-satellite reception [web:31][web:43]. For a rocket, though, a patch mounted with clear sky view is usually adequate and lighter; a QFH is bulkier and needs careful mounting orientation (nadir-pointing) which is awkward on a spinning/tumbling airframe |
| LoRa (SX1262) | "Stubby" rubber duck | Larger 868 MHz whip/dipole | The stock stubby antenna is optimized for compactness, not gain — matched, general purpose antennas typically show 0–2 dBi vs. 3+ dBi for a well-tuned quarter/half-wave whip. A longer 868 MHz whip with proper ground-plane or a tuned dipole meaningfully extends link range or margin |

**Practical recommendation:** keep the stock GNSS patch (RF-transparent airframe nosecone permitting) since QFH antennas are directional and hard to keep boresighted on a tumbling rocket body — a patch's hemispherical pattern is more forgiving. For LoRa, upgrade to a larger whip/dipole since link budget (not pattern shape) is usually the limiting factor for ground recovery range, and CATS' own field data shows real average packet reception around 65% even with a well-designed ground station, underscoring that every dB matters [file:1]. Validate whichever antenna you choose with a NanoVNA before flight (Section 8).

---

## 3. Logger Software Architecture

### 3.1 Finite State Machine (CATS Vega-style)

Your FSM should mirror the CATS Vega model, which is a proven, competition-tested design [web:37][web:33][file:1]:

| State | Entry condition | Kalman filter behavior | Logged pyro logic |
|---|---|---|---|
| Calibration | Power-on | No estimation; gather static bias/offset data | None |
| Ready (Armed) | No IMU motion for ~10 s after calibration | Filter initialized, waiting | Backups armed but not started |
| Boost/Thrusting | Acceleration exceeds user-defined liftoff threshold | Trust IMU heavily; baro readings can be unreliable/transonic | Launch timer starts (for backup timers) |
| Coast | Vertical acceleration crosses below 0 (motor burnout) | Gradually increase trust in baro vs. velocity | Drogue backup timer running |
| Apogee | Kalman-estimated vertical velocity stays ≤0 for a defined dwell time | Baro trusted heavily; IMU largely ignored (parachute dangling corrupts z-axis readings) | **Drogue fire event logged**: "Apogee + N seconds" |
| Drogue descent | Post-apogee | Baro-led altitude estimate | Main backup timer running |
| Main | Estimated AGL altitude ≤ user-defined threshold | Baro-led | **Main fire event logged**: "N meters AGL" |
| Touchdown | No IMU motion for a defined period | Estimate freezes | Logging can throttle down / stop |

This structure directly follows CATS' documented apogee-detection logic (velocity crossing zero, sustained to avoid false positives from turbulence) and gain-scheduling approach (trusting IMU during boost, baro during descent) [web:33][file:1].

### 3.2 Task scheduling: RTOS vs. bare-metal polling

Given the ESP32-S3's dual cores, FreeRTOS (already baked into the ESP-IDF/Arduino-ESP32 core) is the pragmatic choice over hand-rolled polling — it avoids the fragility of manually interleaving GNSS UART parsing, I2C sensor reads, SD writes, and LoRa TX in one loop:

- **Core 0:** Wi-Fi/BLE stack (config portal), LoRa TX/RX handling, GNSS UART parsing (NMEA/UBX at its native rate)
- **Core 1 (time-critical):** dedicated high-priority task for IMU+baro polling and Kalman filter update, a lower-priority task for SD/flash writes (buffered, not synchronous per-sample), FSM evaluation tied to filter output

Recommended task priorities: sensor sampling ISR/task > Kalman update > FSM evaluation > logging (buffered writer) > telemetry TX > WiFi/config. Use a ring buffer between the sampling task and the SD-writer task so a slow SD write never blocks the next sensor sample — this is the same pattern CATS uses (100 Hz sensor read fed into recorder + 10 Hz telemetry, decoupled) [file:1].

### 3.3 Sensor polling rates and I2C bus budget

Target the highest **reasonable** rate each sensor supports without saturating the bus or CPU:

| Sensor | Max practical rate | Notes |
|---|---|---|
| LSM6DSO32 | 833 Hz–1.6 kHz (accel/gyro ODR) | High rate helps catch liftoff spike and transients; downsample/average for logging if storage-constrained |
| BMP280 | ~150 Hz max ODR, but oversampling trades rate for noise reduction | Use x16 oversampling + IIR filter (coefficient 16–128) as previously scoped [file:4]; practical logging rate 50–100 Hz |
| ADXL375 | Up to 800 Hz–1.6 kHz depending on mode | Only needs to capture high-g transients (liftoff, ejection, impact) — can run slower than main IMU if bus bandwidth is tight |
| GNSS (UC6580) | Up to 20 Hz | Push to 10–20 Hz for best trajectory resolution; note GNSS solutions lag/jitter more under high dynamics, so weight accordingly in the filter |

**Determining I2C bus saturation.** Each I2C transaction at Fast Mode (400 kHz) costs roughly `1 (START) + 9 (addr+ACK) + 9×N_bytes (data+ACK) + 1 (repeated-START/STOP)` bits for a register-write-then-burst-read pattern [web:53][web:59]. Multiply per-transaction bit cost by polling rate and sum across sensors:

| Scenario | LSM6DSO32 | ADXL375 | BMP280 | Total load | Bus utilization |
|---|---|---|---|---|---|
| Conservative (100 Hz each) | 13.8 kbit/s | 8.4 kbit/s | 8.4 kbit/s | 30.6 kbit/s | 7.6% |
| High-rate target (833/800/100 Hz) | 115 kbit/s | 67.2 kbit/s | 8.4 kbit/s | 190.6 kbit/s | 47.6% |
| Aggressive (1600/1600/150 Hz) | 220.8 kbit/s | 134.4 kbit/s | 12.6 kbit/s | 367.8 kbit/s | 92.0% |

**Recommended utilization limit: keep total bus load under 60–70% of the raw bit-rate capacity.** This leaves margin for clock stretching, retries, and bus arbitration overhead that the simple bit-counting model doesn't capture [web:51][web:55]. Beyond the theoretical calculation, confirm empirically on hardware by:
- Logging the actual wall-clock time between consecutive reads of each sensor and comparing to the expected `1/target_rate` — growing or irregular gaps indicate the bus or CPU scheduling can't keep up.
- Watching for clock-stretching stalls: the ESP32's I2C master has a hardware timeout (up to ~13 ms at 80 MHz APB clock), and hitting it repeatedly means a slave or bus noise is stalling transfers [web:47][web:52].
- Tracking NACK/timeout error counts from the I2C driver — a rising error rate under load is a direct saturation symptom.
- Probing SCL/SDA with a scope or logic analyzer to check actual transaction duration against the theoretical bit-time minimum; added bus capacitance from each device (spec limit 400 pF total) stretches rise/fall times and quietly eats margin [web:51][web:55].

Given the ADXL375 only needs to catch high-g transients rather than track continuous dynamics, it's the best candidate to run at a reduced fixed rate (e.g., 400–800 Hz) if the LSM6DSO32's 833 Hz+ stream pushes utilization past a comfortable margin.

### 3.4 Calibration, denoising, and outlier rejection

Building directly on the calibration issues already surfaced in your flight_0.csv analysis [file:2]:

**6-position accelerometer calibration procedure (apply identically to LSM6DSO32 and ADXL375):**

1. **Setup.** Mount each IMU rigidly on a flat, level surface (a machined block or 3D-printed jig helps repeatability). You need a way to orient the sensor with each axis pointing up and down in turn.
2. **Data collection.** For each of the 6 orientations (+X up, −X up, +Y up, −Y up, +Z up, −Z up), rest the sensor motionless and collect 5–10 seconds of raw accelerometer data at a fixed ODR (e.g., 100 Hz) [web:63][web:69]. Discard the first ~1 second of each capture to let any settling transient die out.
3. **Build the measurement matrix.** For each orientation you know the expected calibrated output (e.g., +Z up → expected reading ≈ [0, 0, +1 g]; −Z up → [0, 0, −1 g], etc.). Average the raw samples in each orientation to get one raw measurement vector per position, giving you 6 raw vectors and 6 known "truth" vectors.
4. **Solve for calibration parameters via least squares.** Model each axis's calibrated output as an affine function of all three raw axes: \( \mathbf{b} = \mathbf{A}\mathbf{x} \), where \(\mathbf{A}\) is built from the raw measurements (with a constant column for offset) and \(\mathbf{x}\) holds 12 unknowns — a 3×3 scale/cross-axis matrix plus a 3×1 offset vector per axis [web:69][web:63]. This corrects not just per-axis bias and scale error but also non-orthogonality between axes, which a simple "subtract the mean" calibration cannot. Solve with standard least squares (`numpy.linalg.lstsq` or equivalent) — this is a linear problem given the 6 fixed reference orientations.
5. **Validate.** Apply the solved calibration to the raw data and confirm each axis reads within ~1% of ±1 g (or ±1 g equivalent for the ADXL375's larger range) at each of the 6 positions, and that the magnitude \(\sqrt{a_x^2+a_y^2+a_z^2}\) is close to 1 g in every orientation.
6. **Stationarity gate.** Reject or re-run calibration automatically if gyro or accelerometer variance exceeds a threshold during any capture window — this prevents vibration, bumps, or an unsteady hand from poisoning the fit [file:2].
7. **Gyro bias.** Separately, with the sensor motionless in any single orientation, average gyro output over a long window (30+ seconds) to extract per-axis bias; gyro scale-factor calibration is a secondary refinement (typically via a turntable or known-rate rotation) but bias removal alone is usually sufficient for short rocket flights [web:62].

This 6-point method is the standard approach used in application notes for MEMS accelerometers (including ST's own guidance, directly relevant to the LSM6DSO32 as an ST part) and is well documented in the hobbyist/robotics literature [web:63][web:69][web:70].

**Barometer calibration**
- Average ground-level pressure over an extended stationary window before arming to fix p₀ for altitude-above-ground calculations [file:4][file:2].
- Apply x16 pressure oversampling plus an IIR filter (coefficient 16–128) and a median filter over ~10 samples to reject transient spikes before the value reaches the Kalman filter [file:4].

**Outlier rejection (±3σ)**
- Compute a rolling mean/variance per channel (accel, gyro, baro) and reject/clip any sample beyond 3 standard deviations before it's allowed into the Kalman filter's measurement update — this was explicitly flagged as necessary to avoid "poisoning" the filter, consistent with best practice for spike rejection ahead of state estimation [file:4].
- Log both the raw (pre-rejection) and cleaned values, so post-flight analysis can distinguish sensor glitches from real dynamics.

### 3.5 Kalman filter design

Following the structure already scoped for this project [file:4] and validated against CATS' published derivation [file:1]:

**State vector:** \( \mathbf{x} = [h, v, a_0]^T \) at minimum (height, vertical velocity, accelerometer bias), matching CATS Vega's model [file:1]; extend to \( [h, v, a_0, \theta, b_g]^T \) if adding tilt/attitude compensation for off-axis mounting [file:4].

**Prediction step:** uses vertical acceleration (tilt-compensated, gravity-subtracted) as the control input; discretize the continuous-time model with first-order (matrix exponential) approximation as derived in the CATS paper [file:1].

**Measurement update:** barometric altitude derived from pressure via the standard barometric formula, fused in with measurement noise \( R_{height} \).

**Gain scheduling by FSM state** — critical for avoiding transonic/ejection artifacts:
- Boost: weight IMU heavily (baro is unreliable through transonic shock)
- Coast: progressively increase baro trust as velocity decreases
- Post-apogee/descent: largely ignore IMU (parachute swing corrupts z-axis readings), trust baro
This exact scheme is what CATS uses operationally and is proven across their EuRoC fleet [file:1][web:33].

**Pre/post filtering:** apply the ±3σ rejection and low-pass/median filtering described above *before* the filter; apply light smoothing to the filter's output only for the *displayed/telemetry* value, never for the logged raw+filtered pair, so the recorded data stays analyzable offline [file:4].

### 3.6 Logging scheme — SD + onboard flash

- **Primary log (SD):** full-rate CSV or binary log of every sensor channel at native polling rate, FSM state, Kalman filter estimate (height, velocity, acceleration bias), GNSS fix quality metrics, and pyro-channel event log — modeled on the flight_1.csv structure already in use (`t_ms, state, ax, ay, az, gx, gy, gz, p_raw, alt_baro, alt_est, vel_est, temp`) [file:5], extended with GNSS and ADXL375/high-g columns and explicit pyro-fire timestamps/flags.
- **Backup log (onboard flash):** same schema at a reduced rate (or ring-buffer of the last N minutes) so a card failure or ejection-shock disconnect doesn't lose the flight — flush both logs frequently rather than buffering large blocks in RAM only [file:2].
- **GNSS quality fields to log:** fix type (2D/3D/none), number of satellites, HDOP/PDOP, and raw lat/lon/alt — separately from the Kalman-fused position — so post-flight analysis can tell whether an apparent anomaly is a real flight event or a GNSS dropout.

### 3.7 Pyro logic — logged, not transmitted

Per your requirement, pyro firing logic runs entirely onboard and is recorded in the log stream but deliberately excluded from the LoRa telemetry payload (keeping the RF link lean and avoiding any possibility of remote pyro triggering):

| Channel | Trigger definition | Configurable via |
|---|---|---|
| Drogue | Apogee + user-defined delay (seconds) | WiFi config page |
| Main | User-defined altitude AGL (meters), descending | WiFi config page |
| Drogue backup | Launch + user-defined seconds | Hidden/advanced config |
| Main backup | Launch + user-defined seconds | Hidden/advanced config |

This mirrors CATS Vega's "configurable actions per FSM transition" model, where each state transition fires an event you can bind to a pyro/GPIO output with associated timers [file:1][web:44].

### 3.8 WiFi configuration portal ("on the pad" arming)

Keep the existing behavior: ESP32 boots a WiFi AP (or joins a known SSID) exposing a local web config page for pre-flight arming, matching what you've used before. Add:
- A visible section for basic settings (link phrase/frequency, telemetry rate, logging toggle).
- A **hidden/advanced dropdown** exposing the four pyro timing parameters above (drogue delay, main AGL threshold, drogue backup time, main backup time) — deliberately tucked away from the primary arming flow to avoid accidental misconfiguration on the pad, consistent with how CATS' own ground-station settings menu segregates "testing"/advanced options from live-data views [file:1].

### 3.9 Onboard status display (logger)

The Wireless Tracker's onboard screen (or a small status LED set, if screen real estate is tight) should surface, without needing the laptop GUI:
- **FSM state** — current phase name (Calibration/Ready/Boost/Coast/Apogee/Drogue/Main/Touchdown), so a pad technician can confirm arming succeeded by eye.
- **GNSS fix Y/N** — a simple boolean/icon plus satellite count, since a "no fix" condition is the single most common pre-launch abort reason and needs to be immediately visible without opening the WiFi config page.
- **LoRa link status** — whether the logger is currently receiving acknowledgment/handshake traffic from the ground station (connected/disconnected), so you know telemetry will actually reach the ground station before you walk away from the pad.
- **Basic diagnostics** — battery voltage, SD card present/write-OK, flash write-OK, and I2C bus health (e.g., last successful read timestamp per sensor) — enough to catch a loose connector or dead card before committing to a flight.

### 3.10 LoRa link status (both ends)

Both the logger (Wireless Tracker) and the ground station (Heltec V3) should independently display whether they currently have an active LoRa link to each other:

- Implement this as a **heartbeat/handshake**: the logger periodically expects an ACK or sync response from the ground station (or simply tracks "time since last successfully decoded packet was acknowledged/expected"), and vice versa.
- A simple robust approach: define a "link up" state as *any valid, CRC-passing packet received within the last N seconds* (e.g., 2–3x the nominal telemetry interval), and "link down" otherwise — this avoids needing true bidirectional handshaking if you'd rather keep the uplink minimal, at the cost of the logger not being certain the ground station received its last packet (only that the ground station is capable of receiving, if the logger also listens briefly).
- If you want the *logger* to know the ground station is truly receiving it (not just present), add a lightweight periodic ACK packet from ground station to logger — small payload, low duty cycle, so it doesn't meaningfully eat into telemetry airtime budget.
- Display this as a simple connected/disconnected indicator (icon, LED color, or text) on both units' screens, distinct from the more detailed RSSI/SNR/packet-age values that live in the full ground-station GUI.

---

## 4. Ground Station

### 4.1 Hardware

- **Heltec WiFi LoRa 32 V3** (ESP32-S3 + SX1262), USB-connected to a laptop. It acts purely as a radio-to-serial bridge — decode LoRa frames on-device (CRC check, basic deframing) and forward raw/structured data over USB CDC serial; leave display/mapping/GUI logic entirely to the laptop side, since the V3's small OLED isn't suited to a map or multi-gauge display. Its onboard screen is, however, well suited to the link-status/RSSI/SNR summary described below.
- **Antenna:** swap the stock stub for a larger 868 MHz dipole or higher-gain omni on the ground station — since the ground unit is stationary, a bigger fixed antenna (even a simple ground-plane or J-pole) is a low-cost, high-impact upgrade for link margin, similar to CATS' own recommendation of combining directional/omnidirectional antennas in diversity mode for their ground station [file:1].

### 4.2 Diversity antenna implementation

Antenna diversity combats multipath fading and orientation-dependent nulls: if one antenna is in a fade (e.g., due to rocket tumbling or multipath off terrain), a second antenna placed a different location or polarization is statistically likely to be receiving a stronger signal at that same instant [web:75]. Since the SX1262 itself is a single-radio chip (no native dual-antenna diversity input), there are two practical ways to implement this on the ground station:

**Option A — RF switch + single SX1262 (selection diversity).** Wire two antennas into an RF switch (e.g., an SPDT PIN-diode or mechanical RF switch) feeding the SX1262's single antenna port. On packet detection (preamble), briefly sample RSSI on antenna 1, switch and sample RSSI on antenna 2, then lock onto whichever gives the stronger signal for that packet's reception — this is the standard selection-diversity approach used in dedicated diversity-capable radio chips like the CC1120 [web:75], and can be approximated in firmware by toggling the switch between receive attempts (e.g., alternate antennas packet-to-packet, or switch and retry on a failed CRC) since the SX1262 doesn't expose the fast in-preamble switching that purpose-built diversity radios do.

**Option B — Two independent SX1262 radios (true parallel diversity).** Use two Heltec V3 boards (or one board plus a second SX1262 breakout on a spare SPI bus), each with its own antenna, both listening simultaneously. Whichever radio gets a clean CRC-passing packet first is used, and RSSI/SNR from both can be logged and compared. This mirrors CATS' own ground station, which uses **two SX1280 radios** specifically to combine directional and omnidirectional antennas in diversity mode for better real-world link margin [file:1] — it costs a second radio/board but avoids any switching-speed compromise and gives you two fully independent RSSI/SNR traces for diagnostics.

For your setup, **Option B is the more faithful analog to the CATS approach** and is simpler to implement reliably in firmware (no fast RF switching or timing-critical antenna-select logic needed) — practically, this means dedicating a second Heltec board (or SX1262 module) purely as a second receive chain feeding the same serial-out logic, with the main ESP32-S3 selecting the better of the two decoded packets each cycle (by CRC validity first, then RSSI/SNR as a tiebreaker).

### 4.3 Software — serial protocol and GUI

**Data passed ESP32 → laptop over serial**, per your spec:
- IMU, baro, GNSS, and LoRa link-quality data (RSSI, SNR, packet count/age)
- FSM state
- Kalman filter estimate (height, velocity)
- *(Time-since-last-packet is computed client-side in Processing from the serial arrival timestamps, not sent by the ESP32 — simpler and avoids clock-sync issues.)*

Use a simple framed, checksummed serial protocol (e.g., a fixed-header + length + payload + CRC16, or a lightweight comma/binary struct) so the Processing sketch can reliably resync after a dropped byte.

**Processing IDE GUI** — since Processing already has mature serial and mapping support, structure the sketch around:
- A **map view** using a tile-based library (e.g., Unfolding Maps for Processing) plotting the live GNSS fix and a breadcrumb trail; overlay last-known-good position if fix is lost.
- **Gauges/numeric readouts** for altitude (baro + Kalman), vertical velocity, acceleration, FSM state (as a labeled state indicator, not just a number), GNSS fix quality (sat count, HDOP), and link quality (RSSI/SNR bar or trend chart).
- A **time-since-last-packet** indicator, color-coded (green → red) as it grows, computed from `millis()`/`System.currentTimeMillis()` deltas between successful serial frame receptions.
- Optional local CSV logging of everything received, as a redundant telemetry-side record independent of the rocket's own SD/flash logs — this mirrors CATS' ground station, which stores its own CSV logs separate from the flight computer's onboard storage [file:1].

This closely follows the CATS Vega ground-station design pattern: live-data screen with altitude/velocity/GNSS/battery/pyro-continuity/link-quality, distinct from a separate recovery/direction-finding view [file:1] — you're implementing the same feature set but with a laptop+Processing GUI instead of the CATS handheld's onboard transflective display.

---

## 5. Future Feature: AoA/Tilt Data and Full Flight Recreation

The LSM6DSO32 provides both accelerometer and gyroscope data, which together are enough to estimate full 3D attitude (orientation), not just vertical acceleration — this is currently under-used if you're only extracting a scalar vertical acceleration for the 1D Kalman filter.

### 5.1 Attitude/tilt estimation approach

Rather than a 1D vertical-only filter, run a parallel **attitude estimator** using a quaternion-based sensor fusion algorithm such as the **Madgwick filter** — a gradient-descent algorithm that fuses gyro-integrated orientation with accelerometer-derived gravity-vector correction, entirely in quaternion space (avoiding gimbal lock), and is lightweight enough for a microcontroller [web:78][web:84][web:80]. Key points:

- Without a magnetometer, you get full pitch/roll but yaw will drift (gyro-integration only, no absolute heading reference) — acceptable for flight visualization purposes where yaw/roll-about-the-long-axis is often less critical than pitch/tilt relative to vertical, but worth flagging if you want true heading.
- The Madgwick filter has a single tunable gain (β) trading responsiveness vs. noise rejection, and is well documented with reference implementations in C/C++ suitable for the ESP32 [web:84][web:83].
- This attitude/quaternion stream is a natural companion to your existing 1D height/velocity Kalman filter — they can run independently: the 1D filter handles vertical state estimation for FSM/pyro logic, while the quaternion filter tracks orientation for visualization and post-flight analysis, sharing the same raw gyro/accel input stream.
- Angle-of-attack (AoA) proper (the angle between the velocity vector and the body's longitudinal axis) requires combining this attitude estimate with a velocity vector — for a rocket without a pitot/multi-hole probe, you'd approximate AoA by comparing the body-frame orientation (from the quaternion) against the inertial velocity direction derived from GNSS position differentiation or the vertical-velocity Kalman output, recognizing this is only truly valid for the dominant vertical-flight regime and gets noisy near apogee where velocity is near zero.

### 5.2 Flight recreation animation

With a full quaternion time series plus a 3D position time series (from GNSS + the vertical Kalman estimate, or a fused 3D position/velocity Kalman filter if you extend the state vector further), you have everything needed to drive a 3D animated flight recreation:

- **Data needed per timestep:** position (lat/lon/alt or a local ENU frame), and orientation quaternion.
- **Rendering approach:** MATLAB's Aerospace Toolbox has purpose-built animation objects (`Aero.Animation`, `Aero.Body`) that take exactly this kind of timeseries and animate a 3D body moving/rotating along a flight path, optionally driving FlightGear for a full visual flight simulator recreation [web:79] — a good option if you already have MATLAB access. For a fully open-source pipeline, a Python-based approach (e.g., driving a 3D rocket mesh in a library like PyVista or Blender via its Python API, feeding it the same position+quaternion series frame-by-frame) achieves the same result without licensing costs.
- **Post-flight workflow:** log the quaternion stream to the SD card alongside existing channels, then in post-processing (not onboard) re-run/smooth the attitude filter offline with the benefit of non-causal (whole-flight) data if desired, before feeding it to the animation tool — this mirrors the "log raw, refine offline" philosophy already used for the Kalman filter tuning approach on this project [file:2][file:4].
- This is a natural v2/v3 feature rather than a must-have for first flights, since it adds a second fusion filter and a full offline rendering pipeline on top of the core FSM/Kalman/pyro logging work — but the data capture cost (just logging raw gyro/accel, which you're already doing) is negligible, so it's worth capturing the raw channels now even before the visualization tooling exists.

---

## 6. Future Feature: RTK-over-LoRa (v3.0)

A longer-term upgrade path is adding **RTK (Real-Time Kinematic) GNSS corrections**, delivered over the existing LoRa link, to push GNSS position accuracy from meter-level down to centimeter-level — primarily valuable for precision landing-site mapping or ground-track validation rather than for real-time flight-critical use (RTK fixes typically degrade or drop under high dynamics/vibration, so it complements rather than replaces the barometric/IMU Kalman filter for flight-phase state estimation).

### 6.1 How RTK-over-LoRa works

RTK uses two receivers: a stationary **base** at a precisely known location, and a moving **rover**. The base continuously computes the difference between its known position and what its GNSS receiver reports, packages this as correction data (RTCM3 messages), and transmits it to the rover, which applies the corrections to resolve carrier-phase ambiguities and achieve centimeter-level accuracy [web:65][web:71]. When mobile data/NTRIP isn't available or desired (exactly your local self-hosted, launch-field scenario), transmitting RTCM corrections over a dedicated radio link — LoRa or UHF — is the standard alternative, and several hobbyist RTK base/rover builds already do exactly this with LoRa radios over multi-km ranges [web:65][web:72][web:71].

### 6.2 Proposed architecture for v3.0

```
   GROUND (base station, known fixed position)
 ┌────────────────────────────────────────────┐
 │  RTK-capable GNSS receiver (base)            │
 │  → generates RTCM3 correction messages       │
 │  → fed into Ground Station ESP32 (Heltec V3) │
 │  → RTCM packaged into LoRa uplink packets    │
 └───────────────────┬──────────────────────────┘
                      │ LoRa uplink (base → rocket)
                      ▼
   ROCKET (rover)
 ┌────────────────────────────────────────────┐
 │  Wireless Tracker's UC6580 GNSS              │
 │  (if RTK-capable/firmware-supports RTCM in)  │
 │  receives RTCM via LoRa → applies corrections│
 │  → higher-precision position, logged as usual│
 └────────────────────────────────────────────┘
```

Key implementation considerations:

- **Payload size vs. LoRa airtime.** RTCM3 messages are compact (a full frame tops out at 1029 bytes, but typical individual correction messages are much smaller) [web:87], but real-world RTCM streams commonly run 1–2.3 kbit/s aggregate [web:90] — this must be compared against your LoRa link's actual payload/airtime budget, which is tightly constrained by spreading factor (max payload 59–250 bytes per packet depending on SF in the EU 868 MHz band, with higher SF giving longer range but longer time-on-air) [web:82]. You will likely need to either use a lower spreading factor (shorter range, faster) dedicated to the correction stream, or select/compress specific RTCM message types (e.g., only the MSM messages your rover actually needs) rather than forwarding a full raw correction stream [web:89].
- **This is a second, separate LoRa "channel of use"** from your existing telemetry downlink — it's most practical to run this as a periodic uplink burst (base → rocket) interleaved with the rocket's existing downlink, since sharing one SX1262 radio for both directions (time-division) is far simpler than adding a second radio to the Wireless Tracker.
- **Ground station role.** The Heltec V3 ground station is a natural host for this: it already has a LoRa radio and USB-serial to a laptop, so the laptop (or a small SBC) could run RTK base software (e.g., an open-source RTKLIB-based base station process) that ingests raw GNSS observables from a dedicated base receiver, generates RTCM, and hands it to the V3 for LoRa transmission — similar in spirit to hobbyist builds pairing an RTK breakout board with a Raspberry Pi for the base-station logic and a LoRa radio purely for the correction backhaul [web:71][web:72].
- **Rover-side requirement.** This only delivers value if the UC6580 (or a replacement GNSS module) supports RTK correction ingestion — confirm this against the UC6580's datasheet/firmware capabilities before committing to this path, since not all consumer GNSS chips support RTCM3 input even if they support high update rates.
- **Realistic use case for a rocket:** given the vibration, dynamics, and brief flight duration involved, RTK convergence (which can take seconds to tens of seconds after a correction stream starts) makes it far more useful for **precise base-station-referenced position while the rocket sits on the pad and during recovery/walk-up**, rather than expecting a maintained RTK fix throughout boost/coast/descent — a reasonable v3.0 goal is "centimeter-accurate launch and landing coordinates" rather than "centimeter-accurate trajectory."

This is appropriately scoped as a v3.0 feature: it adds a second correction-data radio protocol on top of the existing telemetry link, a base-station hardware/software stack, and depends on rover GNSS hardware capability that should be confirmed first — worth prototyping on the bench (fixed base + fixed "rover" a known distance away) before any flight integration.

---

## 7. End-to-End Data Flow Summary

| Stage | Data | Rate | Destination |
|---|---|---|---|
| Sensor sampling | Raw BMP280, LSM6DSO32, ADXL375, GNSS | 50 Hz–1+ kHz (sensor-dependent) | Onboard buffers |
| Denoising/outlier rejection | ±3σ clipped, filtered values | Same as sampling | Kalman filter input |
| Kalman filter | Fused height, velocity, bias estimate | Matches sensor loop or downsampled | Log + telemetry |
| FSM evaluation | State transitions, pyro trigger checks | Every filter update | Log (pyro events) |
| SD/flash logging | Raw + filtered + GNSS quality + FSM + pyro events | Full rate | SD card + onboard flash |
| LoRa telemetry | IMU/baro/GNSS summary, FSM state, KF estimate, link stats (no pyro) | ~10 Hz | Ground station |
| Ground station bridge | Deframed telemetry packets, diversity-selected | As received | Serial → laptop |
| Processing GUI | Map, gauges, charts, state, time-since-last-packet | Real-time | Operator display |

---

## 8. Pre-Flight Validation Checklist

Before any flight test, work through these in order — each catches a distinct class of failure that's much cheaper to find on the bench than in the air:

1. **IMU calibration and static test.** Run the 6-position calibration procedure (Section 3.4) separately for the LSM6DSO32 and ADXL375, and verify corrected acceleration magnitude reads ~9.81 m/s² (scaled appropriately for the ADXL375's ±200 g range) in all orientations; confirm a multi-minute static log shows near-zero drift in the Kalman-estimated altitude/velocity — this directly addresses the drift problem seen in your earlier flight data, where the estimator ran away during a stationary test [file:2].
2. **Barometer calibration and bench test.** Confirm ground-pressure averaging gives a stable p₀, and that pressure/temperature stay flat (no spurious steps) over a multi-minute desk test [file:2][file:4].
3. **Hand-motion / drop test.** Move the logger vertically by 1–2 m by hand and confirm the baro-derived altitude tracks correctly and Kalman-filtered velocity changes sign at the right points — validates sign conventions end-to-end before trusting flight data [file:2].
4. **GNSS fix testing in-vehicle.** With the tracker mounted in the actual airframe/section it will fly in, verify time-to-first-fix, sustained fix quality (satellite count, HDOP), and check for degraded reception caused by airframe material, nearby electronics, or antenna placement — GNSS patch antennas are especially sensitive to nearby ground planes and composite/carbon airframes can attenuate signal significantly. Confirm the onboard GNSS fix Y/N indicator (Section 3.9) correctly reflects fix status throughout this test.
5. **Antenna testing with a NanoVNA.** For both the GNSS antenna and the SX1262 LoRa antenna (rocket and ground station sides, including both diversity antennas if using Option B), calibrate the NanoVNA (OPEN/SHORT/LOAD) at the end of the feedline, sweep across the target band (e.g., 850–950 MHz for 868 MHz LoRa), and check SWR is close to 1:1 at the operating frequency — a dip that's off-frequency means the antenna is physically too long or short and needs trimming [web:35][web:40]. Do this for whichever whip/dipole you settle on before committing it to the airframe.
6. **Vibration/shake test.** Strap the assembled logger to a shaker or drill-mounted rig to see how much the IMU/Kalman output degrades under flight-like vibration, and confirm the ±3σ outlier rejection is catching spurious spikes without discarding real high-g events (check against the ADXL375 channel, which shouldn't clip during this test) [file:2].
7. **LoRa link status verification.** With the logger and ground station separated by a realistic distance (and ideally with an obstruction or two), confirm both units' connected/disconnected indicators (Section 3.10) update correctly, and that diversity antenna switching/selection (if implemented) is actually improving reception versus a single-antenna baseline.
8. **Full-stack dry run.** Power the complete chain (logger armed via WiFi config → LoRa telemetry → ground station → Processing GUI) and confirm FSM state, Kalman estimate, GNSS, and link-quality all populate correctly on the GUI, and that time-since-last-packet behaves sensibly when you temporarily block the antenna.
9. **Pyro continuity check (logged, not fired).** Verify the drogue/main/backup timer logic computes correct trigger times against a simulated apogee/altitude profile in bench testing, and that all four events are correctly written to the log — without live pyro charges connected.

Completing this sequence closes the loop from your earlier diagnostic work (which found IMU/gravity-frame errors dominating the altitude estimate) [file:2] through to a flight-ready, fully cross-validated logger and ground station.
