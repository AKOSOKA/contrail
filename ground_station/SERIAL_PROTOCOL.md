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
$TLM,ant,rssi,snr,rssi2,snr2,<packet fields>*CCCC
```

| Field | Meaning |
|---|---|
| `ant` | Bitmask of radios that decoded this packet: 1 = onboard radio, 2 = diversity radio, 3 = both |
| `rssi`, `snr` | From the copy that was used (best RSSI), dBm and dB, 1 decimal |
| `rssi2`, `snr2` | Diversity radio's own reading, empty if it is not fitted or missed this packet |

Packet fields follow, in `packet.h` order:

| Field | Meaning |
|---|---|
| `seq` | Packet counter from the logger (wraps at 65535) |
| `fix` | 1 = GNSS fix valid |
| `sats` | Satellites in use |
| `lat`, `lon` | Degrees, 7 decimals |
| `alt_m` | GNSS altitude, metres, 1 decimal |
| `logger_uptime_ms` | Logger uptime |

When the logger's packet gains fields (FSM state, Kalman height/velocity, IMU, baro), they are appended here in `packet.h` order. Parse by position and ignore extra trailing fields so an older GUI keeps working.

Time since the last packet is not sent; the GUI computes it from when `$TLM` lines arrive.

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
$TLM,1,-62.0,9.5,,,412,1,9,51.5007292,-0.1246254,48.3,412337*E511
$LNK,60012,1,58,2,0,58,1*6753
```
