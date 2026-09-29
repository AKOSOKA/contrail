// Ground station radio bridge (Heltec WiFi LoRa 32 V3)
// First script: receive position packets over LoRa, show them + uptime on the OLED, echo CSV over USB serial.

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include "packet.h"

// ---- Pin map: VERIFY against the Heltec WiFi LoRa 32 V3 pinout ----
#define LORA_NSS   8
#define LORA_SCK   9
#define LORA_MOSI  10
#define LORA_MISO  11
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14
#define LORA_TCXO_V 1.8f       // set to 0 if radio.begin() fails on a crystal (non-TCXO) board

#define OLED_SDA   17
#define OLED_SCL   18
#define OLED_RST   21
#define VEXT_CTRL  36          // LOW = Vext on (powers the OLED)
// --------------------------------------------------------------------

static const uint32_t LINK_TIMEOUT_MS = 5000;
static const uint32_t SCREEN_INTERVAL_MS = 250;

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

static volatile bool rxFlag = false;
static void IRAM_ATTR onRx() { rxFlag = true; }

static bool haveData = false;
static PositionPacket last;
static float lastRssi = 0, lastSnr = 0;
static int16_t radioState = RADIOLIB_ERR_NONE;
static uint32_t lastRxMs = 0;
static uint32_t lastScreenMs = 0;

static void formatUptime(char *out, size_t n, uint32_t ms) {
    uint32_t s = ms / 1000;
    snprintf(out, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

static void initRadio() {
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    int16_t st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                             LORA_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
    if (st != RADIOLIB_ERR_NONE) {
        radioState = st;
        Serial.printf("LoRa init FAILED, code %d\n", st);
        return;
    }
    radio.setDio2AsRfSwitch(true);
    radio.setCRC(2);
    radio.setPacketReceivedAction(onRx);
    radioState = radio.startReceive();
    if (radioState != RADIOLIB_ERR_NONE) {
        Serial.printf("LoRa startReceive FAILED, code %d\n", radioState);
        return;
    }
    Serial.println("LoRa init ok, listening");
}

static void handleRx() {
    rxFlag = false;
    uint8_t buf[64];
    size_t len = radio.getPacketLength();
    int16_t st = radio.readData(buf, sizeof(buf));
    float rssi = radio.getRSSI();   // packet stats must be read before re-arming
    float snr = radio.getSNR();
    radio.startReceive();           // re-arm immediately
    if (st != RADIOLIB_ERR_NONE) {
        Serial.printf("RX error %d\n", st);
        return;
    }
    if (len != sizeof(PositionPacket) || buf[0] != PACKET_MAGIC || buf[1] != PACKET_VERSION) {
        Serial.printf("RX ignored: len=%u\n", (unsigned)len);
        return;
    }
    memcpy(&last, buf, sizeof(last));
    lastRssi = rssi;
    lastSnr = snr;
    lastRxMs = millis();
    haveData = true;
    // CSV: GS,seq,fix,sats,lat,lon,alt_m,logger_uptime_ms,rssi,snr
    Serial.printf("GS,%u,%d,%u,%.7f,%.7f,%.1f,%lu,%.1f,%.1f\n", last.seq, (last.flags & PACKET_FLAG_FIX) ? 1 : 0,
                  last.sats, last.lat_e7 / 1e7, last.lon_e7 / 1e7, last.alt_dm / 10.0,
                  (unsigned long)last.uptime_ms, lastRssi, lastSnr);
}

static void drawScreen() {
    char up[12], b[32];
    formatUptime(up, sizeof(up), millis());
    uint32_t age = millis() - lastRxMs;
    bool linkOk = haveData && age < LINK_TIMEOUT_MS;

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    snprintf(b, sizeof(b), "GS      UP %s", up);
    u8g2.drawStr(0, 9, b);

    if (radioState != RADIOLIB_ERR_NONE) snprintf(b, sizeof(b), "RADIO FAIL %d", radioState);
    else if (!haveData)   snprintf(b, sizeof(b), "WAITING FOR LOGGER");
    else if (linkOk)      snprintf(b, sizeof(b), "LINK OK %.1fs #%u", age / 1000.0, last.seq);
    else                  snprintf(b, sizeof(b), "LINK LOST %lus", (unsigned long)(age / 1000));
    u8g2.drawStr(0, 19, b);

    if (haveData) {
        bool fix = last.flags & PACKET_FLAG_FIX;
        if (fix) {
            snprintf(b, sizeof(b), "LAT %.6f", last.lat_e7 / 1e7);
            u8g2.drawStr(0, 29, b);
            snprintf(b, sizeof(b), "LON %.6f", last.lon_e7 / 1e7);
            u8g2.drawStr(0, 39, b);
        } else {
            u8g2.drawStr(0, 29, "LAT --");
            u8g2.drawStr(0, 39, "LON --");
        }
        snprintf(b, sizeof(b), "S%u F:%c ALT %.0fm", last.sats, fix ? 'Y' : 'N', last.alt_dm / 10.0);
        u8g2.drawStr(0, 49, b);
        snprintf(b, sizeof(b), "RSSI %.0f SNR %.1f", lastRssi, lastSnr);
        u8g2.drawStr(0, 59, b);
    }
    u8g2.sendBuffer();
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("Ground station starting");

    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, LOW);
    delay(100);
    u8g2.begin();

    initRadio();
}

void loop() {
    if (rxFlag) handleRx();

    uint32_t now = millis();
    if (now - lastScreenMs >= SCREEN_INTERVAL_MS) {
        lastScreenMs = now;
        drawScreen();
    }
}
