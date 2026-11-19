// Ground station radio bridge (Heltec WiFi LoRa 32 V3), per RocketLoggerV2.md section 4:
// - receives LoRa telemetry (hardware CRC + length/magic/version check)
// - optional second SX1262 for diversity reception, best copy of each packet wins
// - sends a small ACK back to the logger so it can show its own link status (3.10)
// - forwards each packet over USB serial as a checksummed line (SERIAL_PROTOCOL.md)
// - OLED: link up/lost, flight state, Kalman height/velocity, position, RSSI/SNR;
//   PRG button flips to a link-stats page

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <math.h>
#include "config.h"
#include "packet.h"
#include "serial_proto.h"
#include "telemetry.h"

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

// ---------------------------------------------------------------- radios

struct RxChain {
    SX1262 *radio;
    volatile bool flag;
    bool ok;            // initialised and listening
    int16_t state;      // last init error, for the screen
    float lastRssi, lastSnr;
};

// One decoded (or failed) reception from one radio, waiting for diversity selection
struct Candidate {
    bool got;
    bool valid;
    int16_t err;
    size_t len;
    float rssi, snr;
    Telemetry t;
};

static SX1262 radio1 = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
static RxChain chains[2] = {{&radio1, false, false, RADIOLIB_ERR_NONE, NAN, NAN},
                            {nullptr, false, false, RADIOLIB_ERR_NONE, NAN, NAN}};
static void IRAM_ATTR onRx1() { chains[0].flag = true; }

#if GS_DIVERSITY
static SPIClass spi2(HSPI);
static SX1262 radio2 = new Module(LORA2_NSS, LORA2_DIO1, LORA2_RST, LORA2_BUSY, spi2);
static void IRAM_ATTR onRx2() { chains[1].flag = true; }
#endif

static Candidate cand[2];
static uint32_t pendingSinceMs = 0;

// ---------------------------------------------------------------- link state

static bool haveData = false;
static Telemetry last;
static float lastRssi = NAN, lastSnr = NAN;
static uint8_t lastAnt = 0;
static uint32_t lastRxMs = 0;
static float avgIntervalMs = 0;     // smoothed time between valid packets
static uint32_t rxOk = 0, rxLost = 0, rxBad = 0, acksTx = 0;
static uint32_t lastAckMs = 0;

static uint32_t lastScreenMs = 0, lastStatusMs = 0, lastHeaderMs = 0;
static uint8_t page = 0;
static bool buttonWasDown = false;
static uint32_t buttonChangeMs = 0;

static uint8_t radiosMask() { return (chains[0].ok ? 1 : 0) | (chains[1].ok ? 2 : 0); }

static uint32_t linkTimeoutMs() {
    float t = avgIntervalMs * 3;
    if (t < LINK_TIMEOUT_MIN_MS) t = LINK_TIMEOUT_MIN_MS;
    if (t > LINK_TIMEOUT_MAX_MS) t = LINK_TIMEOUT_MAX_MS;
    return (uint32_t)t;
}

static bool linkUp() { return haveData && millis() - lastRxMs < linkTimeoutMs(); }

static bool initChain(RxChain &c, int n, float tcxo, bool dio2Switch, void (*isr)()) {
    int16_t st = c.radio->begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                                LORA_POWER_DBM, LORA_PREAMBLE, tcxo);
    if (st == RADIOLIB_ERR_NONE && dio2Switch) st = c.radio->setDio2AsRfSwitch(true);
    if (st == RADIOLIB_ERR_NONE) st = c.radio->setCurrentLimit(LORA_CURRENT_MA);
    if (st == RADIOLIB_ERR_NONE) st = c.radio->setRxBoostedGainMode(true);   // ~2 dB better sensitivity
    if (st == RADIOLIB_ERR_NONE) st = c.radio->setCRC(2);
    if (st == RADIOLIB_ERR_NONE) {
        c.radio->setPacketReceivedAction(isr);
        st = c.radio->startReceive();
    }
    c.state = st;
    c.ok = st == RADIOLIB_ERR_NONE;
    if (c.ok) serialMsg("Radio %d ok, listening", n);
    else serialMsg("Radio %d init FAILED, code %d", n, st);
    return c.ok;
}

static void initRadios() {
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    initChain(chains[0], 1, LORA_TCXO_V, true, onRx1);
#if GS_DIVERSITY
    spi2.begin(LORA2_SCK, LORA2_MISO, LORA2_MOSI, LORA2_NSS);
    chains[1].radio = &radio2;
    initChain(chains[1], 2, LORA2_TCXO_V, LORA2_DIO2_RF_SWITCH, onRx2);
#endif
}

// Reads whatever the radio just received into a candidate and re-arms it.
static void readChain(int i) {
    RxChain &c = chains[i];
    c.flag = false;
    Candidate &k = cand[i];
    uint8_t buf[256];
    k.len = c.radio->getPacketLength();
    k.err = c.radio->readData(buf, sizeof(buf));
    k.rssi = c.radio->getRSSI();   // packet stats must be read before re-arming
    k.snr = c.radio->getSNR();
    c.radio->startReceive();
    k.got = true;
    k.valid = k.err == RADIOLIB_ERR_NONE && k.len <= sizeof(buf) && decodeTelemetry(buf, k.len, k.t);
    if (k.valid) {
        c.lastRssi = k.rssi;
        c.lastSnr = k.snr;
    }
    if (!pendingSinceMs) pendingSinceMs = millis() | 1;
}

// ---------------------------------------------------------------- uplink ACK

static void sendAck() {
#ifdef PACKET_TYPE_ACK
    AckPacket a = {};
    a.magic = PACKET_MAGIC;
    a.version = PACKET_VERSION;
    a.type = PACKET_TYPE_ACK;
    a.link_id = linkIdFromPhrase(LINK_PHRASE_DEFAULT);
    a.ack_seq = last.seq;
    a.rssi_dbm = (int8_t)constrain(lroundf(lastRssi), -128, 127);
    a.snr_qdb = (int8_t)constrain(lroundf(lastSnr * 4), -128, 127);
    a.rx_count = (uint16_t)rxOk;
    int16_t st = chains[0].radio->transmit((uint8_t *)&a, sizeof(a));
    chains[0].flag = false;            // DIO1 also fires on TX done
    chains[0].radio->startReceive();
    if (st == RADIOLIB_ERR_NONE) acksTx++;
    else serialMsg("ACK TX failed, code %d", st);
#endif
}

// ---------------------------------------------------------------- packet handling

static void emitTelemetry(const Candidate &best, uint8_t ant) {
    SerialLine line("TLM");
    line.addUInt(ant);
    line.addFloat(best.rssi, 1);
    line.addFloat(best.snr, 1);
    if (cand[1].got && cand[1].valid) {
        line.addFloat(cand[1].rssi, 1);
        line.addFloat(cand[1].snr, 1);
    } else {
        line.addEmpty();
        line.addEmpty();
    }
    appendTelemetryFields(best.t, line);
    line.send();
}

// Picks the best copy of the pending packet (valid first, then stronger RSSI).
static void resolvePending() {
    pendingSinceMs = 0;
    int best = -1;
    uint8_t ant = 0;
    for (int i = 0; i < 2; i++) {
        if (!cand[i].got || !cand[i].valid) continue;
        ant |= 1 << i;
        if (best < 0 || cand[i].rssi > cand[best].rssi) best = i;
    }

    if (best < 0) {
        rxBad++;
        for (int i = 0; i < 2; i++)
            if (cand[i].got)
                serialMsg("RX bad on radio %d: code %d len %u", i + 1, cand[i].err, (unsigned)cand[i].len);
    } else {
        const Candidate &b = cand[best];
        uint32_t now = millis();
        uint16_t gap = (uint16_t)(b.t.seq - last.seq);
        bool duplicate = haveData && gap == 0 && now - lastRxMs < 1000;   // late copy from the other radio
        if (!duplicate) {
            if (haveData) {
                if (gap < 1000) rxLost += gap - 1;                        // larger jumps = logger rebooted
                uint32_t dt = now - lastRxMs;
                avgIntervalMs = avgIntervalMs == 0 ? dt : avgIntervalMs * 0.8f + dt * 0.2f;
            }
            rxOk++;
            last = b.t;
            lastRssi = b.rssi;
            lastSnr = b.snr;
            lastAnt = ant;
            lastRxMs = now;
            haveData = true;
            emitTelemetry(b, ant);
            if (now - lastAckMs >= ACK_INTERVAL_MS) {
                lastAckMs = now;
                sendAck();   // logger listens briefly after each transmit
            }
        }
    }
    cand[0].got = cand[1].got = false;
}

static void pollRadios() {
    for (int i = 0; i < 2; i++)
        if (chains[i].ok && chains[i].flag) readChain(i);
    if (!pendingSinceMs) return;
    bool allIn = true;
    for (int i = 0; i < 2; i++)
        if (chains[i].ok && !cand[i].got) allIn = false;
    if (allIn || millis() - pendingSinceMs >= DIVERSITY_WINDOW_MS) resolvePending();
}

static void sendStatus() {
    SerialLine line("LNK");
    line.addUInt(millis());
    line.addUInt(linkUp() ? 1 : 0);
    line.addUInt(rxOk);
    line.addUInt(rxLost);
    line.addUInt(rxBad);
    line.addUInt(acksTx);
    line.addUInt(radiosMask());
    line.send();
}

static void sendHeader() {
    SerialLine line("HDR");
    line.addText("TLM,ant,rssi,snr,rssi_b,snr_b");
    line.addText(TELEMETRY_FIELD_NAMES);
    line.send();
}

// ---------------------------------------------------------------- display

static void formatUptime(char *out, size_t n, uint32_t ms) {
    uint32_t s = ms / 1000;
    snprintf(out, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

static void drawLinkLine(char *b, size_t n) {
    uint32_t age = millis() - lastRxMs;
    if (!chains[0].ok && !chains[1].ok) snprintf(b, n, "RADIO FAIL %d", chains[0].state);
    else if (!haveData)                 snprintf(b, n, "WAITING FOR LOGGER");
    else if (linkUp())                  snprintf(b, n, "LINK OK %.1fs #%u", age / 1000.0, last.seq);
    else                                snprintf(b, n, "LINK LOST %lus", (unsigned long)(age / 1000));
    u8g2.drawStr(0, 19, b);
}

static void drawMainPage(char *b, size_t n) {
    if (!haveData) return;
    snprintf(b, n, "%-6s H %.0fm V %.0f", packetStateName(last.state), last.kfAltM, last.kfVelMs);
    u8g2.drawStr(0, 29, b);
    if (last.fix) snprintf(b, n, "%.5f %.5f", last.lat, last.lon);
    else snprintf(b, n, "LAT -- LON --");
    u8g2.drawStr(0, 39, b);
    if (last.flags & TLM_FLAG_GNSS_SILENT) snprintf(b, n, "GNSS NO DATA");
    else if (last.fix) snprintf(b, n, "S%u F:Y ALT %.0fm", last.sats, last.altM);   // in use, AMSL
    else snprintf(b, n, "VIEW %u F:N", last.sats);                                // in view before a fix
    u8g2.drawStr(0, 49, b);
    // "UL" = the logger is hearing our ACKs
    snprintf(b, n, "RSSI %.0f SNR %.1f%s", lastRssi, lastSnr, (last.flags & TLM_FLAG_LINK_UP) ? " UL" : "");
    u8g2.drawStr(0, 59, b);
}

static void drawStatsPage(char *b, size_t n) {
    uint32_t total = rxOk + rxLost;
    snprintf(b, n, "RX %lu LOST %lu", (unsigned long)rxOk, (unsigned long)rxLost);
    u8g2.drawStr(0, 29, b);
    snprintf(b, n, "BAD %lu ACK %lu", (unsigned long)rxBad, (unsigned long)acksTx);
    u8g2.drawStr(0, 39, b);
    snprintf(b, n, "OK %.0f%% BATT %.2fV", total ? 100.0 * rxOk / total : 0.0, haveData ? last.battV : 0.0f);
    u8g2.drawStr(0, 49, b);
    if (!chains[1].ok) {
        snprintf(b, n, "R1 %.0f/%.1f R2 --", chains[0].lastRssi, chains[0].lastSnr);
    } else {
        snprintf(b, n, "R1 %.0f R2 %.0f %s", chains[0].lastRssi, chains[1].lastRssi,
                 lastAnt == 3 ? "B" : lastAnt == 2 ? "2" : "1");
    }
    u8g2.drawStr(0, 59, b);
}

static void drawScreen() {
    char up[12], b[32];
    formatUptime(up, sizeof(up), millis());
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    snprintf(b, sizeof(b), "%-8sUP %s", page ? "STATS" : "GS", up);
    u8g2.drawStr(0, 9, b);
    drawLinkLine(b, sizeof(b));
    if (page) drawStatsPage(b, sizeof(b));
    else drawMainPage(b, sizeof(b));
    u8g2.sendBuffer();
}

static void pollButton() {
    bool down = digitalRead(BUTTON_PIN) == LOW;
    if (down == buttonWasDown || millis() - buttonChangeMs < 50) return;   // debounce
    buttonChangeMs = millis();
    buttonWasDown = down;
    if (down) {
        page ^= 1;
        lastScreenMs = 0;   // redraw now
    }
}

// ---------------------------------------------------------------- main

void setup() {
    Serial.begin(115200);
    delay(500);
    serialMsg("Ground station starting");

    pinMode(BUTTON_PIN, INPUT_PULLUP);
    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, LOW);
    delay(100);
    u8g2.begin();

    initRadios();
    sendHeader();
    lastHeaderMs = millis();
}

void loop() {
    pollRadios();

    uint32_t now = millis();
    if (now - lastStatusMs >= STATUS_INTERVAL_MS) {
        lastStatusMs = now;
        sendStatus();
    }
    if (now - lastHeaderMs >= HEADER_INTERVAL_MS) {
        lastHeaderMs = now;
        sendHeader();
    }
    pollButton();
    if (now - lastScreenMs >= SCREEN_INTERVAL_MS) {
        lastScreenMs = now;
        drawScreen();
    }
}
