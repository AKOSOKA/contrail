# Pre-flight checklist

A practical checklist for getting the logger and ground station from the bench to the pad.
Part 1 is done once (and again after any hardware change). Part 2 is the bench check before each
flying day. Part 3 is done at the field, every flight. Part 4 describes the optional settings and
tools (WiFi portal, USB console, ground station button, GUI keys).

The bench validation list this is based on is RocketLoggerV2.md section 8. Calibration detail
lives in [`CALIBRATION.md`](CALIBRATION.md); this page only lists the steps.

---

## Part 1: first time (and after any hardware change)

Redo this part whenever you re-solder, re-mount or swap a sensor, do a full chip erase
(`pio run -t erase` wipes the stored calibration), or move the logger to a new sled.

### 1.1 Hardware and wiring

- [ ] Sensors wired to the one I2C bus on **SDA 46 / SCL 45**: IMU (LSM6DS3 at 0x6B on the current
      build), ADXL375 at 0x53, BMP280 at 0x76.
- [ ] Every sensor breakout is **rigidly** fixed in its final mount. A board that can wobble on its
      headers makes the calibration meaningless.
- [ ] LoRa antennas fitted on both boards before powering the radios.
- [ ] GNSS antenna: the Tracker ships wired to its onboard patch, which is what the current build
      flies. The GNSS U.FL socket is only connected after moving a 0 Ω resistor; with that moved,
      the patch is disconnected and there is no fix unless an external antenna is plugged in.
- [ ] No SD card is fitted on the current build: the flight log goes to the logger's onboard flash
      (about 12 minutes of flight-rate data).

### 1.2 Flash firmware and check the sensors

- [ ] Flash `ground_station/` to the Heltec LoRa ESP32 V3.2.
- [ ] Flash `calibration/` to the Heltec Wireless Tracker and open the serial monitor at 115200.
- [ ] The boot scan finds all three sensors. With the LSM6DS3 it prints a note that the chip has no
      ±32 g range and runs at **±16 g**; that's expected, and the stored calibration records ±16 g
      so it matches what the flight firmware runs. Leave `fs` at its default.
- [ ] Anything `MISSING`: fix wiring before going on (type `scan` to re-check, see
      [Troubleshooting](CALIBRATION.md#6-troubleshooting)).

### 1.3 Calibrate ([full steps](CALIBRATION.md#3-step-by-step-full-calibration-session), about 10 minutes)

- [ ] Let the board warm up for about 5 minutes first.
- [ ] `accel6`: six faces on a flat surface, ideally screwed or taped to a square block. Must end in
      `PASS` and `Saved to NVS`.
- [ ] `adxlscale`: shake in straight lines along each axis until each count reaches 40. Must end in
      `PASS`. Redo it any time `accel6` is redone.
- [ ] `gyro`: 30 s untouched. Must `PASS`.
- [ ] `verify` in two or three orientations: `|a|` within 0.01 g (IMU) / 0.05 g (ADXL375) of 1 g,
      gyro within 0.3 °/s, `Verify PASS` each time.
- [ ] `baro 120`: `PASS: flat and stable` (keep it out of drafts and sun).
- [ ] `bus 10 833 800 100`: `PASS` with zero I2C errors.
- [ ] `show`, and save the printout (ending in `JSON {...}`) with your flight notes.

### 1.4 Flash the flight firmware

- [ ] Flash `logger/` to the Tracker. The boot output says the calibration was loaded and lists the
      IMU it found at ±16 g. If it says no calibration or a range mismatch, redo 1.2 and 1.3.
- [ ] Type `i2c` on the USB console to confirm every address answers.

### 1.5 Pair the link

- [ ] Both boards were built from the same commit. `packet.h` is shared, and a mismatched packet
      version or radio setting means no link.
- [ ] Link phrase and frequency match on both ends. The ground station uses `LINK_PHRASE_DEFAULT`
      and `LORA_FREQ_MHZ` from `ground_station/include/packet.h` and **does not follow changes
      made in the logger's WiFi portal**. If you change either in the portal, change and reflash
      the ground station too.
- [ ] Telemetry rate: 10 Hz by default. Launch sites manage airtime themselves, so only lower it
      (portal: 1, 2, 5 or 10 Hz) if a site's rules ask for it.

### 1.6 Bench validation (RocketLoggerV2.md section 8)

- [ ] **Flight logic simulation** (item 9). Ends in `ALL PASSED`:
      ```
      cd logger/sim
      g++ -O2 -std=c++17 -I../lib/flight_core flight_sim.cpp ../lib/flight_core/flight_estimator.cpp -o flight_sim && ./flight_sim
      ```
- [ ] **Static drift** (item 1). Leave the logger still for several minutes after it reaches Ready:
      height and velocity on the screen stay near zero.
- [ ] **Hand-motion test** (item 3). Lift the logger 1 to 2 m and back down: height follows, and
      velocity goes positive then negative.
- [ ] **GNSS in the airframe** (item 4). Mounted in the section it will fly in, outdoors: note
      time to first fix and that it holds 6+ satellites. Indoors or by a window it may never get a
      fix; that's normal. Before a fix the logger screen shows satellites in view (`FIX N VIEW 7`),
      after it satellites in use (`FIX Y SAT 9`). `GNSS NO DATA` means the receiver has sent
      nothing for 3 s (power or wiring), which is a fault.
- [ ] **Antennas** (item 5). If you have a NanoVNA, check SWR of the LoRa and GNSS antennas at
      the operating frequency.
- [ ] **Range test** (item 7). With the units a realistic distance apart, the logger shows `LK:UP`
      and the ground station and GUI show the link up; cover an antenna and confirm both ends notice.
- [ ] **Full-stack dry run** (item 8). Logger → LoRa → ground station → GUI: state, Kalman
      height/velocity, GNSS and link quality all populate.
- [ ] **Pyro timing** (item 9). Check the four timings in the portal's *Advanced* section suit the
      motor and recovery setup (defaults: drogue at apogee + 0 s, main at 150 m, backups at
      launch + 15 s and + 60 s). Events are logged only; nothing is fired. Deployment is done by
      the RRC3+, so set the logger's drogue delay and main altitude to match the RRC3+ settings
      (its default main is 500 ft, about 152 m) and the logged events line up with what actually
      fired.

---

## Part 2: before each flying day (bench)

- [ ] Logger battery charged; ground station and laptop powered.
- [ ] Logger boots with all three sensors found and calibration loaded (screen row shows
      `I2C B+ L+ A+`).
- [ ] Calibration still good: if the logger was stored a long time, reflashed or knocked hard,
      flash `calibration/`, run `verify`, then reflash `logger/`.
- [ ] Flash log has room for the day (shown on the screen and the portal). Download anything you
      want to keep (`dump` on the USB console, or the CSV in the portal) and `erase` if needed.
      Nothing is erased automatically.
- [ ] Both boards on matching firmware, link phrase and frequency (see 1.5).
- [ ] Portal settings checked: telemetry rate, logging on, pyro timings and liftoff threshold.
      *Pad air temperature* blank (it is never saved, so it always starts blank after power-off).
- [ ] GUI opens on the laptop and finds the ground station's serial port (`R` to rescan).

---

## Part 3: at the pad (every flight)

### Before going to the pad

- [ ] Ground station on, laptop GUI connected to it, link up.
- [ ] Home point: the GUI sets it automatically from the logger's first GNSS fix. If that fix
      happened somewhere other than the pad, press `H` once the logger has a fix on the pad. Range,
      bearing, *GNSS above home* and the `gnss (above home)` line on the altitude chart are all
      relative to it. The GNSS panel shows the raw altitude above sea level (AMSL).
- [ ] Press `L` in the GUI to start a CSV log of the telemetry.

### On the pad

- [ ] **Acclimatise the logger before first power-on.** Leave it unpowered in open, shaded air
      (bay open, out of the sun and off a warm car seat) for about 10 minutes. At power-on it
      takes one BMP280 temperature reading and uses it to correct baro height for air
      temperature (about 0.35 % of height per °C, roughly 100 m on a 3 km flight on a 5 °C day).
      If the logger has to be rebooted after it has warmed up, type the field air temperature
      into the portal instead (*Pad air temperature*). That value is forgotten at power-off.
- [ ] Portal status shows *Pad air temp* close to the real air temperature and its source
      (`sensor at power-on` or `portal`). `default 15 C` means no usable reading: enter one.
- [ ] Power the logger once the rocket is on the rail, then **leave it untouched for 10 s**: it
      averages ground pressure, gyro bias and starting attitude in Calibration and moves to
      Ready. If it was bumped, type `recal` on USB, or power-cycle.
- [ ] State shows **Ready** on the logger screen and in the GUI.
- [ ] GNSS: every power-up is a cold start, about 30 to 60 s outdoors with open sky. The screen
      counts satellites in view while it searches (`FIX N VIEW n`). Wait for `FIX Y SAT 6` or more
      before launch.
- [ ] Link: logger screen shows `LK:UP`; GUI shows packets arriving and sensible RSSI/SNR.
- [ ] Height and velocity read close to zero on the GUI.
- [ ] Battery voltage healthy on the logger screen and GUI.
- [ ] WiFi portal: anything you need to change, do it now. WiFi turns off by itself at liftoff.
- [ ] Portal *Pad air temp* reads close to the real air temperature (see the acclimatise step).
- [ ] If the logger was bumped or moved after reaching Ready (re-seating the rocket on the rail,
      arming the RRC3+), press **Recalibrate on pad** in the portal (or type `recal`) and leave it
      still for 10 s.

### Launch

- [ ] Peak height, velocity and acceleration in the GUI reset automatically at liftoff, so
      bumps on the pad don't stick. Press `C` to clear history and peaks manually if needed.
- [ ] Watch state go Boost → Coast → Apogee → Drogue → Main → Touchdown.

### After landing

- [ ] Use the last GNSS position in the GUI to walk to the rocket.
- [ ] WiFi comes back 10 s after touchdown: join `RocketLogger-XXXX` (default password `rocketlogger`),
      open http://192.168.4.1 and download the CSV. Or use `dump` on the USB console.
- [ ] Stop the GUI's CSV log (`L`).
- [ ] Note anything odd (missed states, lost link, GNSS dropouts) with the saved calibration
      printout from 1.3.

---

## Part 4: optional settings and tools

### WiFi portal (logger)

Join `RocketLogger-XXXX` (password `rocketlogger` unless changed) and open http://192.168.4.1.
The portal is on from power-up until liftoff and comes back 10 s after touchdown. Settings
can't be changed in flight.

**Status panel** (refreshes every second): flight state, LoRa link and how well the ground
station hears the logger, GNSS fix with satellites used / in view and HDOP, Kalman and baro
height, tilt, battery, pad air temperature (value in use, where it came from, and the power-on
reading), IMU calibration in use, health of each sensor, and flash log usage.

**Settings** (press *Save*; applied immediately unless noted):

| Setting | Default | Notes |
|---|---|---|
| Link phrase | `rocket` | Must match the ground station's `LINK_PHRASE_DEFAULT` (recompile it to change) |
| Frequency | 868.0 MHz | 863 to 870 MHz. Must match the ground station's `LORA_FREQ_MHZ` |
| Telemetry rate | 10 Hz | 1, 2, 5 or 10 Hz |
| Flash logging | On | Off stops writing to the flight log |
| WiFi password | `rocketlogger` | 8 to 23 characters, applies after a reboot |
| Pad air temperature | blank | Optional. Blank uses the BMP280 reading from the first second after power-on to correct baro height for air temperature. Type the field air temperature (-20 to 45 °C) only if the logger was powered on warm (a reboot after it had been running, or after sitting in the sun). Not saved: forgotten at power-off |

**Advanced** (expand *Advanced: pyro timings*): drogue delay after apogee (s), main altitude
(m above ground, descending), drogue and main backup timers (s after launch, 0 = off) and the
liftoff threshold (g, default 2.5). These only decide when the pyro *events* are logged; the logger
fires nothing.

**Flight log:** *Download CSV* saves the whole log. *Erase log* wipes it (asks first). Nothing is
erased automatically.

**System:**
- **Recalibrate on pad:** restarts the pad calibration: the logger goes back to Calibration,
  re-averages ground pressure, gyro bias and starting attitude over 10 s of stillness, then
  returns to Ready with height and velocity zeroed. Use it after the rocket was moved or bumped
  following Ready, or if height drifts on the pad. It is refused in flight. It does not change
  the stored IMU calibration or re-read the pad temperature.
- **Reboot:** restarts the logger. Ground pressure and gyro bias are re-measured, and the pad
  temperature is read again from a board that is now warm: type the air temperature into the
  portal afterwards.

### USB console (logger, 115200 baud)

| Command | What it does |
|---|---|
| `help` | List the commands |
| `status` | State, heights, p0, pad temperature and baro scale, GNSS, link, sensor health, IMU range and calibration, log usage |
| `recal` | Same as *Recalibrate on pad* |
| `i2c` | Scan the sensor bus (not in flight) |
| `dump` | Print the flight log as CSV (not in flight) |
| `erase` | Erase the flight log (not in flight) |

### Ground station

The **PRG** button flips the OLED between the main page (state, Kalman height and velocity,
position, satellites, RSSI/SNR, `UL` when the logger hears the ACKs) and a link stats page
(packets received, lost and bad, ACKs sent, % received, RSSI per radio, logger battery).

### Ground station GUI keys

| Key | Action |
|---|---|
| `1`-`9` | Open the listed serial port (`R` rescans) |
| `P` | Back to the port picker |
| `D` | Demo data, no hardware needed |
| `H` | Set home to the current fix |
| `L` | Start / stop the CSV telemetry log |
| `C` | Clear history, track and peaks |
| `M` | Map tiles on / off |
| `T` | Prefetch map tiles around the current fix (do it at home with internet) |

