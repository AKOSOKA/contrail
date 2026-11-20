#include "display.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SPI.h>
#include <stdarg.h>
#include "app.h"
#include "config.h"
#include "settings.h"

static SPIClass tftSPI(HSPI);   // second hardware SPI bus, LoRa keeps the default one
// setColRowStart() is protected in the library; re-export it so we can set the 160x80 RAM offset.
class TftPanel : public Adafruit_ST7735 {
public:
    using Adafruit_ST7735::Adafruit_ST7735;
    using Adafruit_ST77xx::setColRowStart;
};
static TftPanel tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

// Display: 160x80 panel, rotation 1 (landscape), text size 2 -> 13 chars x 5 rows of 12x16 px cells.
// This panel is wired BGR (RGB565 red/blue fields swapped), so build the colour with R and B swapped.
// Teal = (R0, G204, B200); passed as (200, 204, 0) so it displays correctly.
#define TFT_TEAL      ((uint16_t)(((200 >> 3) << 11) | ((204 >> 2) << 5) | (0 >> 3)))
#define TFT_BG        0x0000
#define TFT_TEXT_SIZE 2
#define TFT_COLS      13
#define TFT_ROW_H     (8 * TFT_TEXT_SIZE)

void displayBegin() {
    pinMode(TFT_LED_K, OUTPUT);
    digitalWrite(TFT_LED_K, HIGH);
    tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
    tft.initR(INITR_MINI160x80);   // white background / garbled edge rows? try INITR_MINI160x80_PLUGIN
    tft.invertDisplay(true);       // this panel shows inverted colours otherwise (white background)
    tft.setColRowStart(26, 1);     // 160x80 glass sits at col 26 / row 1 of the ST7735 RAM (lib default is 24/0)
    tft.setRotation(1);
    tft.fillScreen(TFT_BG);
    tft.setTextSize(TFT_TEXT_SIZE);
    tft.setTextWrap(false);
    tft.setTextColor(TFT_TEAL, TFT_BG);
}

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

void displayUpdate(uint32_t nowMs) {
    AppState a = appCopy();
    const EstimatorSnapshot &s = a.snap;
    auto ok = [&](const SensorHealth &h) { return sensorFresh(h, nowMs); };

    // Row 0: flight state + LoRa link
    line(0, "%-6s LK:%s", flightStateName(s.state), a.link.up ? "UP" : (a.link.radioOk ? "--" : "!!"));

    // Row 1: GNSS fix + satellites (in use with a fix, in view before one)
    if (a.gnss.silent) line(1, "GNSS NO DATA");
    else if (a.gnss.fix) line(1, "FIX Y SAT %u", a.gnss.sats);
    else line(1, "FIX N VIEW %u", a.gnss.satsView);

    // Row 2: estimator
    if (!a.hImu.present) line(2, "NO IMU!");
    else if (s.state == STATE_CALIBRATION)
        line(2, s.still ? "HOLD STILL%2us" : "KEEP STILL", (unsigned)((1.0f - s.cal_progress) * 10 + 0.99f));
    else line(2, "H%5ld V%4ld", (long)lroundf(s.h), (long)lroundf(s.v));   // integers: no "-0" flicker at rest

    // Row 3: battery + flash log
    char fl[8];
    if (!flightLog.ok()) snprintf(fl, sizeof(fl), "ERR");
    else if (flightLog.erasing()) snprintf(fl, sizeof(fl), "ERS");
    else if (flightLog.full()) snprintf(fl, sizeof(fl), "FULL");
    else if (flightLog.writeErrors()) snprintf(fl, sizeof(fl), "WR!");
    else if (!settings.logging) snprintf(fl, sizeof(fl), "OFF");
    else snprintf(fl, sizeof(fl), "%u%%", (unsigned)(100ull * flightLog.usedBytes() / flightLog.capacity()));
    line(3, "B%.2fV FL %s", a.battV, fl);

    // Row 4: rotating diagnostics. Sensor health stays up while anything is wrong.
    bool sensorsOk = ok(a.hBaro) && ok(a.hImu) && ok(a.hHighg);
    int page = (nowMs / 2000) % 3;
    if (!sensorsOk || page == 0) {
        line(4, "I2C B%c L%c A%c", ok(a.hBaro) ? '+' : '-', ok(a.hImu) ? '+' : '-', ok(a.hHighg) ? '+' : '-');
    } else if (page == 1) {
        uint32_t t = nowMs / 1000;
        line(4, "UP %02lu:%02lu:%02lu", (unsigned long)(t / 3600), (unsigned long)((t / 60) % 60), (unsigned long)(t % 60));
    } else {
        line(4, a.wifiOn ? "WIFI ON" : "WIFI OFF");
    }
}
