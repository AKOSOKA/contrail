// LoRa link definitions. IDENTICAL COPY lives in ground_station/include/packet.h -
// any change here must be made in both files (and PACKET_VERSION bumped).
#pragma once
#include <stdint.h>

#define PACKET_MAGIC   0xA5
#define PACKET_VERSION 2

// Radio settings shared by both ends, tuned for link margin (launch sites are outside
// the EU and manage airtime themselves). SF8 at 500 kHz puts a telemetry packet at
// ~44 ms on air, so 10 Hz downlink plus the ground station's ACKs still fit; SF8 buys
// ~2.5 dB over SF7. 22 dBm is the SX1262 maximum (+8 dB over the old 14 dBm).
#define LORA_FREQ_MHZ   868.0f // default; the logger's portal can change it (ground station must match)
#define LORA_BW_KHZ     500.0f
#define LORA_SF         8
#define LORA_CR         5      // 4/5
#define LORA_SYNC_WORD  0x2B   // non-default so stray LoRa traffic is ignored
#define LORA_POWER_DBM  22
#define LORA_CURRENT_MA 140.0f // PA over-current limit; RadioLib's 60 mA default clips 22 dBm
#define LORA_PREAMBLE   8

#define LINK_PHRASE_DEFAULT "rocket"   // default link phrase (portal setting on the logger)

#define PACKET_TYPE_TELEMETRY 1   // logger -> ground station
#define PACKET_TYPE_ACK       2   // ground station -> logger (link heartbeat)

// Telemetry flags
#define TLM_FLAG_FIX       0x01   // GNSS fix valid
#define TLM_FLAG_LINK_UP   0x02   // logger is hearing the ground station's ACKs
#define TLM_FLAG_LOGGING   0x04   // flash log writing
#define TLM_FLAG_BARO_OK   0x08
#define TLM_FLAG_IMU_OK    0x10
#define TLM_FLAG_HIGHG_OK  0x20
#define TLM_FLAG_FLASH_OK  0x40
#define TLM_FLAG_GNSS_SILENT 0x80 // no NMEA from the GNSS receiver for 3 s (unpowered or wiring)

// Logger -> ground station, ~10 Hz. State + Kalman + sensor summary + link data.
// Pyro channels are deliberately NOT in here (RocketLoggerV2.md 3.7).
struct __attribute__((packed)) TelemetryPacket {
    uint8_t  magic;        // PACKET_MAGIC
    uint8_t  version;      // PACKET_VERSION
    uint8_t  type;         // PACKET_TYPE_TELEMETRY
    uint8_t  link_id;      // linkIdFromPhrase(link phrase)
    uint16_t seq;          // increments per packet, wraps
    uint32_t uptime_ms;    // logger uptime
    uint8_t  state;        // FlightState
    uint8_t  flags;        // TLM_FLAG_*
    uint8_t  sats;         // satellites in use with a fix, satellites in view before one
    uint8_t  hdop_x10;     // HDOP * 10, 255 = unknown
    int32_t  lat_e7;       // degrees * 1e7
    int32_t  lon_e7;       // degrees * 1e7
    int16_t  gnss_alt_m;   // GNSS altitude MSL (m)
    int32_t  kf_h_cm;      // Kalman height above ground (cm)
    int16_t  kf_v_dms;     // Kalman vertical velocity (dm/s)
    int32_t  baro_h_cm;    // barometric height above ground (cm)
    int16_t  acc_cg[3];    // LSM6DSO32 acceleration x/y/z (0.01 g)
    int16_t  highg_cg;     // ADXL375 peak |a| since the last packet (0.01 g)
    int16_t  tilt_cdeg;    // tilt from vertical (0.01 deg)
    uint16_t batt_mv;      // battery voltage (mV)
    int8_t   temp_c;       // board temperature (deg C)
    int8_t   up_rssi;      // RSSI of the last ACK the logger heard (dBm), 0 = none
};

// Ground station -> logger, about once a second. Lets the logger show whether the
// ground station is actually hearing it (RocketLoggerV2.md 3.10).
struct __attribute__((packed)) AckPacket {
    uint8_t  magic;
    uint8_t  version;
    uint8_t  type;         // PACKET_TYPE_ACK
    uint8_t  link_id;      // 0 = any link
    uint16_t ack_seq;      // last telemetry seq the ground station decoded
    int8_t   rssi_dbm;     // ground-station RSSI of that packet
    int8_t   snr_qdb;      // ground-station SNR in 0.25 dB steps
    uint16_t rx_count;     // telemetry packets the ground station has decoded
};

// FNV-1a of the link phrase folded to 8 bits (never 0). Both ends filter on it.
static inline uint8_t linkIdFromPhrase(const char *phrase) {
    uint32_t h = 2166136261u;
    for (const char *c = phrase; *c; c++) { h ^= (uint8_t)*c; h *= 16777619u; }
    uint8_t id = (uint8_t)(h ^ (h >> 8) ^ (h >> 16) ^ (h >> 24));
    return id ? id : 1;
}

// Flight state names, indexed by TelemetryPacket::state
static inline const char *packetStateName(uint8_t s) {
    static const char *names[] = {"CALIB", "READY", "BOOST", "COAST", "APOGEE", "DROGUE", "MAIN", "LANDED"};
    return s < 8 ? names[s] : "?";
}
