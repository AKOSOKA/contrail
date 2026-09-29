// LoRa position packet. IDENTICAL COPY lives in ground_station/include/packet.h -
// any change here must be made in both files (and PACKET_VERSION bumped).
#pragma once
#include <stdint.h>

#define PACKET_MAGIC   0xA5
#define PACKET_VERSION 1

// Radio settings shared by both ends
#define LORA_FREQ_MHZ   868.0f
#define LORA_BW_KHZ     125.0f
#define LORA_SF         7
#define LORA_CR         5      // 4/5
#define LORA_SYNC_WORD  0x2B   // non-default so stray LoRa traffic is ignored
#define LORA_POWER_DBM  14
#define LORA_PREAMBLE   8

struct __attribute__((packed)) PositionPacket {
    uint8_t  magic;      // PACKET_MAGIC
    uint8_t  version;    // PACKET_VERSION
    uint16_t seq;        // increments per packet, wraps
    uint8_t  flags;      // bit0 = GNSS fix valid
    uint8_t  sats;       // satellites in use
    int32_t  lat_e7;     // degrees * 1e7
    int32_t  lon_e7;     // degrees * 1e7
    int32_t  alt_dm;     // altitude in decimetres
    uint32_t uptime_ms;  // logger uptime
};

#define PACKET_FLAG_FIX 0x01
