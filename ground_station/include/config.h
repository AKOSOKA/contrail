// Ground station pins and tunables (Heltec WiFi LoRa 32 V3).
#pragma once
#include <stdint.h>

// ---- Main radio (onboard SX1262). VERIFY against the Heltec V3 pinout ----
#define LORA_NSS   8
#define LORA_SCK   9
#define LORA_MOSI  10
#define LORA_MISO  11
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14
#define LORA_TCXO_V 1.8f       // set to 0 if radio.begin() fails on a crystal (non-TCXO) board

// ---- Optional diversity radio (RocketLoggerV2.md 4.2, option B) ----
// A second SX1262 breakout with its own antenna on the HSPI bus. Both radios
// listen at once; each packet is taken from whichever decoded it best.
// Set to 1 once the module is wired. The pins below are free GPIOs on the V3
// headers but are placeholders: VERIFY against your wiring.
#define GS_DIVERSITY 0
#define LORA2_NSS   47
#define LORA2_SCK   48
#define LORA2_MOSI  33
#define LORA2_MISO  34
#define LORA2_RST   35
#define LORA2_BUSY  26
#define LORA2_DIO1  45
#define LORA2_TCXO_V 0.0f      // most bare SX1262 breakouts use a crystal; set 1.8 for a TCXO module (e.g. Ebyte E22)
#define LORA2_DIO2_RF_SWITCH 1 // breakout drives its RF switch from DIO2 (true for E22 / Waveshare / Heltec modules)

// ---- OLED ----
#define OLED_SDA   17
#define OLED_SCL   18
#define OLED_RST   21
#define VEXT_CTRL  36          // LOW = Vext on (powers the OLED)
#define BUTTON_PIN 0           // PRG button, LOW when pressed: flips the screen page

// ---- Timing ----
static const uint32_t SCREEN_INTERVAL_MS   = 250;
static const uint32_t STATUS_INTERVAL_MS   = 1000;  // $LNK line on USB serial
static const uint32_t HEADER_INTERVAL_MS   = 5000;  // $HDR line naming the $TLM fields
static const uint32_t ACK_INTERVAL_MS      = 1000;  // uplink ACK to the logger, sent right after a telemetry packet
static const uint32_t DIVERSITY_WINDOW_MS  = 20;    // wait this long for the other radio's copy of a packet
// Link is "up" while a valid packet arrived within 3x the measured packet
// interval (RocketLoggerV2.md 3.10), clamped to this range.
static const uint32_t LINK_TIMEOUT_MIN_MS  = 1000;
static const uint32_t LINK_TIMEOUT_MAX_MS  = 5000;
