// Rocket logger (Heltec Wireless Tracker)
// First script: read GNSS, send position over LoRa once a second, show status + uptime on the TFT.

#include <Arduino.h>
#include <stdarg.h>
#include <SPI.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include "packet.h"

// ---- Pin map: VERIFY against the Heltec Wireless Tracker pinout for your board revision ----
#define LORA_NSS   8
#define LORA_SCK   9
#define LORA_MOSI  10
#define LORA_MISO  11
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14
#define LORA_TCXO_V 1.8f       // set to 0 if radio.begin() fails on a crystal (non-TCXO) board

#define GNSS_RX    33          // ESP32 RX  <- UC6580 TX
#define GNSS_TX    34          // ESP32 TX  -> UC6580 RX
#define GNSS_BAUD  115200

#define TFT_CS     38
#define TFT_RST    39
#define TFT_DC     40
#define TFT_SCLK   41
#define TFT_MOSI   42
#define TFT_LED_K  21          // backlight, HIGH = on
#define VEXT_CTRL  3           // HIGH = Vext on (LDO enable); Vext powers both the TFT and the GNSS
// -------------------------------------------------------------------------------------------

static const uint32_t TX_INTERVAL_MS = 1000;
static const uint32_t SCREEN_INTERVAL_MS = 250;

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
HardwareSerial gnssSerial(1);
TinyGPSPlus gps;
SPIClass tftSPI(HSPI);                                    // second hardware SPI bus, LoRa keeps the default one
// setColRowStart() is protected in the library; re-export it so we can set the 160x80 RAM offset.
class TftPanel : public Adafruit_ST7735 {
public:
    using Adafruit_ST7735::Adafruit_ST7735;
    using Adafruit_ST77xx::setColRowStart;
};
TftPanel tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

static uint16_t txSeq = 0;
static uint32_t txCount = 0;
static int16_t lastTxState = RADIOLIB_ERR_NONE;
static uint32_t lastTxMs = 0;
static uint32_t lastScreenMs = 0;

static void formatUptime(char *out, size_t n, uint32_t ms) {
    uint32_t s = ms / 1000;
    snprintf(out, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

static void initRadio() {
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    int16_t st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                             LORA_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
    if (st == RADIOLIB_ERR_NONE) {
        radio.setDio2AsRfSwitch(true);
        radio.setCRC(2);
        Serial.println("LoRa init ok");
    } else {
        Serial.printf("LoRa init FAILED, code %d\n", st);
    }
}

static void sendPosition() {
    PositionPacket p;
    p.magic = PACKET_MAGIC;
    p.version = PACKET_VERSION;
    p.seq = txSeq++;
    bool fix = gps.location.isValid() && gps.location.age() < 3000;
    p.flags = fix ? PACKET_FLAG_FIX : 0;
    p.sats = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;
    p.lat_e7 = fix ? (int32_t)llround(gps.location.lat() * 1e7) : 0;
    p.lon_e7 = fix ? (int32_t)llround(gps.location.lng() * 1e7) : 0;
    p.alt_dm = (fix && gps.altitude.isValid()) ? (int32_t)llround(gps.altitude.meters() * 10.0) : 0;
    p.uptime_ms = millis();

    lastTxState = radio.transmit((uint8_t *)&p, sizeof(p));   // blocking, ~50 ms at SF7
    if (lastTxState == RADIOLIB_ERR_NONE) txCount++;
    Serial.printf("TX seq=%u fix=%d sats=%u lat=%.6f lon=%.6f alt=%.1f state=%d\n", p.seq, fix, p.sats,
                  p.lat_e7 / 1e7, p.lon_e7 / 1e7, p.alt_dm / 10.0, lastTxState);
}

// Display: 160x80 panel, rotation 1 (landscape), text size 2 -> 13 chars x 5 rows of 12x16 px cells.
// This panel is wired BGR (RGB565 red/blue fields swapped), so build the colour with R and B swapped.
// Teal = (R0, G204, B200); passed as (200, 204, 0) so it displays correctly.
#define TFT_TEAL      ((uint16_t)(((200 >> 3) << 11) | ((204 >> 2) << 5) | (0 >> 3)))
#define TFT_BG        0x0000
#define TFT_TEXT_SIZE 2
#define TFT_COLS      13
#define TFT_ROW_H     (8 * TFT_TEXT_SIZE)

// Print one fixed-width line so text overwrites itself without clearing the screen.
static void line(int row, const char *fmt, ...) {
    char buf[40];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    char padded[TFT_COLS + 1];
    snprintf(padded, sizeof(padded), "%-*.*s", TFT_COLS, TFT_COLS, buf);
    tft.setCursor(0, row * TFT_ROW_H);
    tft.print(padded);
}

static void drawScreen() {
    char up[12];
    formatUptime(up, sizeof(up), millis());
    bool fix = gps.location.isValid() && gps.location.age() < 3000;
    unsigned sats = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0u;
    tft.setTextColor(TFT_TEAL, TFT_BG);
    line(0, "UP %s", up);
    line(1, "FIX %s SAT %u", fix ? "Y" : "N", sats);
    if (fix) {
        line(2, "%.6f", gps.location.lat());
        line(3, "%.6f", gps.location.lng());
        line(4, "A%.0fm TX%lu%s", gps.altitude.meters(), (unsigned long)txCount, lastTxState == RADIOLIB_ERR_NONE ? "" : "!");
    } else {
        line(2, "LAT --");
        line(3, "LON --");
        line(4, "TX %lu%s", (unsigned long)txCount, lastTxState == RADIOLIB_ERR_NONE ? "" : " ERR");
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("Rocket logger starting");

    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, HIGH);
    pinMode(TFT_LED_K, OUTPUT);
    digitalWrite(TFT_LED_K, HIGH);
    delay(100);

    tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
    tft.initR(INITR_MINI160x80);   // white background / garbled edge rows? try INITR_MINI160x80_PLUGIN
    tft.invertDisplay(true);       // this panel shows inverted colours otherwise (white background)
    tft.setColRowStart(26, 1);     // 160x80 glass sits at col 26 / row 1 of the ST7735 RAM (lib default is 24/0)
    tft.setRotation(1);
    tft.fillScreen(TFT_BG);
    tft.setTextSize(TFT_TEXT_SIZE);
    tft.setTextWrap(false);

    gnssSerial.setRxBufferSize(1024);     // radio.transmit() blocks ~50 ms; don't drop NMEA meanwhile
    gnssSerial.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX, GNSS_TX);

    initRadio();
}

void loop() {
    while (gnssSerial.available()) gps.encode(gnssSerial.read());

    uint32_t now = millis();
    if (now - lastTxMs >= TX_INTERVAL_MS) {
        lastTxMs = now;
        sendPosition();
    }
    if (now - lastScreenMs >= SCREEN_INTERVAL_MS) {
        lastScreenMs = now;
        drawScreen();
    }
}
