// Logger pin map and fixed rates (Heltec Wireless Tracker V1.1).
#pragma once

// ---- LoRa SX1262 (default SPI bus) ----
#define LORA_NSS   8
#define LORA_SCK   9
#define LORA_MOSI  10
#define LORA_MISO  11
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14
#define LORA_TCXO_V 1.8f       // set to 0 if radio.begin() fails on a crystal (non-TCXO) board

// ---- UC6580 GNSS ----
#define GNSS_RX    33          // ESP32 RX  <- UC6580 TX
#define GNSS_TX    34          // ESP32 TX  -> UC6580 RX
#define GNSS_BAUD  115200

// ---- ST7735 160x80 TFT (HSPI) ----
#define TFT_CS     38
#define TFT_RST    39
#define TFT_DC     40
#define TFT_SCLK   41
#define TFT_MOSI   42
#define TFT_LED_K  21          // backlight, HIGH = on
#define VEXT_CTRL  3           // HIGH = Vext on (LDO enable); Vext powers both the TFT and the GNSS

// ---- Battery ----
#define VBAT_ADC   1           // Vbat_Read, VBAT = reading * 4.9
#define VBAT_CTRL  2           // ADC_Ctrl, HIGH connects the divider
#define VBAT_SCALE 4.9f

// ---- External sensors, one I2C bus at 400 kHz ----
// GPIO45 is a strapping pin (VDD_SPI voltage). If the board stops booting with
// the sensors attached, the breakout pull-ups on SCL are holding it high at reset.
#define I2C_SDA    46
#define I2C_SCL    45
#define I2C_HZ     400000

// ---- Rates ----
#define SENSOR_HZ          500   // IMU + high-g poll rate (LSM6DSO32 / ADXL375 ODR 833 / 800 Hz)
#define BARO_DIVIDER       20    // BMP280 read every 20th sensor tick = 25 Hz (x16 OS + IIR16 gives ~26 Hz)
#define LOG_FLIGHT_HZ      100   // flash log rate in flight (IMU averaged over 5 samples)
#define LOG_PAD_HZ         1     // flash log rate on the pad and after landing
#define PRETRIGGER_MS      1000  // flight-rate history kept in RAM and written at liftoff
#define LOG_TAIL_MS        10000 // keep the flight rate this long after touchdown
#define SCREEN_INTERVAL_MS 250
#define LINK_TIMEOUT_MS    3000  // logger shows LINK UP if a ground-station ACK arrived within this
