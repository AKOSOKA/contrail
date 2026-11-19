# Ground station USB serial protocol

The ground station (Heltec WiFi LoRa 32 V3) writes text lines to USB serial at 115200 baud.

## Framing

```
$TYPE,field,field,...*CCCC\r\n
```

- `CCCC` is CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection, no final XOR) of every byte strictly between `$` and `*`, as 4 uppercase hex digits. Check value: `123456789` → `29B1`; `MSG,Ground station starting` → `C6AE`.
  Python: `binascii.crc_hqx(body, 0xFFFF)`.
- To resync after a dropped byte, discard input up to the next `$`. Drop (and count) lines whose CRC does not match.
- An empty field means "no value" (for example the diversity radio's RSSI when it is not fitted).
- Anything outside a `$...*CCCC` frame (ROM bootloader output after a reset) should be ignored.

## Line types

### `$TLM`: one per received telemetry packet

```
$TLM,ant,rssi,snr,rssi_b,snr_b,<packet fields>*CCCC
```

| Field | Meaning |
|---|---|
| `ant` | Bitmask of radios that decoded this packet: 1 = onboard radio, 2 = diversity radio, 3 = both |
| `rssi`, `snr` | From the copy that was used (best RSSI), dBm and dB, 1 decimal |
| `rssi_b`, `snr_b` | Diversity radio's own reading, empty if it is not fitted or missed this packet |

Packet fields follow, in `packet.h` order:

| Field | Meaning |
|---|---|
| `seq` | Packet counter from the logger (wraps at 65535) |
| `fix` | 1 = GNSS fix valid |
| `sats` | Satellites in use when `fix` = 1, satellites in view before a fix |
| `lat`, `lon` | Degrees, 7 decimals |
| `gnss_alt_m` | GNSS altitude above mean sea level (AMSL), metres, 1 decimal (whole metres over the radio) |
| `uptime_ms` | Logger uptime |
| `state` | Flight state: 0 CALIBRATION, 1 READY, 2 BOOST, 3 COAST, 4 APOGEE, 5 DROGUE, 6 MAIN, 7 TOUCHDOWN |
| `flags` | `TLM_FLAG_*` bits from `packet.h` (fix, logger hears ACKs, logging, baro/IMU/high-g/flash OK, 0x80 GNSS receiver silent) |
| `hdop` | GNSS HDOP, empty when unknown |
| `kf_alt_m`, `kf_vel_ms` | Kalman height above the pad and vertical velocity |
| `baro_alt_m` | Barometric height above the pad (median-filtered) |
| `ax`, `ay`, `az` | LSM6DSO32 acceleration, m/s² |
| `accel_ms2` | Magnitude of that acceleration, m/s² |
| `high_g` | ADXL375 peak \|a\| since the previous packet, g |
| `tilt_deg` | Tilt from vertical |
| `batt_v`, `temp_c` | Logger battery and board temperature |
| `logger_link` | 1 = the logger is hearing this ground station's ACKs |
| `up_rssi` | RSSI of those ACKs at the logger, empty if none |

Fields may be appended as the packet grows. Map fields by name using the latest `$HDR` line, so fields can be added or reordered without breaking the GUI.

Time since the last packet is not sent; the GUI computes it from when `$TLM` lines arrive.

### `$HDR`: names of the `$TLM` fields

```
$HDR,TLM,ant,rssi,snr,rssi_b,snr_b,seq,fix,sats,lat,lon,gnss_alt_m,uptime_ms*CCCC
```

Sent at boot and every 5 s. After `HDR,` comes the line type it describes, then that type's field names in order. Field names follow the GUI's vocabulary (`state`, `kf_alt_m`, `kf_vel_ms`, `baro_alt_m`, ...) as the logger's packet grows.

### `$LNK`: ground station status, once a second

```
$LNK,gs_uptime_ms,link,rx_ok,rx_lost,rx_bad,acks_tx,radios*CCCC
```

| Field | Meaning |
|---|---|
| `gs_uptime_ms` | Ground station uptime |
| `link` | 1 = a valid packet arrived within the link timeout (3x the measured packet interval, clamped to 1–5 s) |
| `rx_ok` | Valid telemetry packets received |
| `rx_lost` | Packets missed, from gaps in `seq` |
| `rx_bad` | Receptions that failed CRC or were not a telemetry packet on every radio |
| `acks_tx` | ACK packets sent back to the logger |
| `radios` | Bitmask of radios that initialised (1 = onboard, 2 = diversity) |

### `$MSG`: free text

```
$MSG,Radio 1 ok, listening*CCCC
```

Boot and diagnostic messages. The text is everything after `MSG,` and may contain commas.

## Example

```
$MSG,Ground station starting*C6AE
$HDR,TLM,ant,rssi,snr,rssi_b,snr_b,seq,fix,sats,lat,lon,gnss_alt_m,uptime_ms*D876
$TLM,1,-62.0,9.5,,,412,1,9,51.5007292,-0.1246254,48.3,412337*E511
$LNK,60012,1,58,2,0,58,1*6753
```
