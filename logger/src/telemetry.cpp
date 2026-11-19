#include "telemetry.h"
#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include "app.h"
#include "config.h"
#include "settings.h"

static SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
static volatile bool irqFlag = false;
static void IRAM_ATTR onDio1() { irqFlag = true; }

static bool radioOk = false;
static bool txBusy = false;
static uint32_t txStartMs = 0, lastTxMs = 0;
static uint16_t txSeq = 0;
static uint8_t linkId = 1;

void telemetryBegin(float freqMhz, uint8_t id) {
    linkId = id;
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    int16_t st = radio.begin(freqMhz, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD, LORA_POWER_DBM,
                             LORA_PREAMBLE, LORA_TCXO_V);
    if (st == RADIOLIB_ERR_NONE) {
        radio.setDio2AsRfSwitch(true);
        radio.setCurrentLimit(LORA_CURRENT_MA);
        radio.setRxBoostedGainMode(true);   // ~2 dB better ACK sensitivity
        radio.setCRC(2);
        radio.setDio1Action(onDio1);
        st = radio.startReceive();
    }
    radioOk = st == RADIOLIB_ERR_NONE;
    portENTER_CRITICAL(&gLock);
    app.link.radioOk = radioOk;
    app.link.radioErr = st;
    portEXIT_CRITICAL(&gLock);
    Serial.printf("LoRa %s (%d) at %.3f MHz, link id %u\n", radioOk ? "ok" : "init FAILED", st, freqMhz, linkId);
}

void telemetrySetFrequency(float freqMhz) {
    if (!radioOk) return;
    radio.standby();
    txBusy = false;
    radio.setFrequency(freqMhz);
    radio.startReceive();
}

void telemetrySetLinkId(uint8_t id) { linkId = id; }

static void handleAck() {
    uint8_t buf[32];
    size_t len = radio.getPacketLength();
    int16_t st = radio.readData(buf, sizeof(buf));
    float rssi = radio.getRSSI(), snr = radio.getSNR();
    radio.startReceive();
    if (st != RADIOLIB_ERR_NONE || len != sizeof(AckPacket)) return;
    AckPacket a;
    memcpy(&a, buf, sizeof(a));
    if (a.magic != PACKET_MAGIC || a.version != PACKET_VERSION || a.type != PACKET_TYPE_ACK) return;
    if (a.link_id != 0 && a.link_id != linkId) return;
    portENTER_CRITICAL(&gLock);
    app.link.lastAckMs = millis();
    app.link.upRssi = rssi;
    app.link.upSnr = snr;
    app.link.gsRssi = a.rssi_dbm;
    app.link.gsSnr = a.snr_qdb / 4.0f;
    app.link.acks++;
    portEXIT_CRITICAL(&gLock);
}

static int16_t clamp16(float v) { return (int16_t)constrain(lroundf(v), -32768L, 32767L); }

static void buildPacket(TelemetryPacket &p, uint32_t nowMs) {
    portENTER_CRITICAL(&gLock);
    AppState a = app;
    app.highgPeak = 0;   // peak is per packet
    portEXIT_CRITICAL(&gLock);

    auto fresh = [&](const SensorHealth &h) { return h.present && nowMs - h.lastOkMs < 500; };
    p.magic = PACKET_MAGIC;
    p.version = PACKET_VERSION;
    p.type = PACKET_TYPE_TELEMETRY;
    p.link_id = linkId;
    p.seq = txSeq++;
    p.uptime_ms = nowMs;
    p.state = a.snap.state;
    p.flags = (a.gnss.fix ? TLM_FLAG_FIX : 0) | (a.link.up ? TLM_FLAG_LINK_UP : 0) | (a.logging ? TLM_FLAG_LOGGING : 0) |
              (fresh(a.hBaro) ? TLM_FLAG_BARO_OK : 0) | (fresh(a.hImu) ? TLM_FLAG_IMU_OK : 0) |
              (fresh(a.hHighg) ? TLM_FLAG_HIGHG_OK : 0) |
              (flightLog.ok() && !flightLog.full() && flightLog.writeErrors() == 0 ? TLM_FLAG_FLASH_OK : 0) |
              (a.gnss.silent ? TLM_FLAG_GNSS_SILENT : 0);
    p.sats = a.gnss.fix ? a.gnss.sats : a.gnss.satsView;   // in use with a fix, in view before one
    p.hdop_x10 = a.gnss.hdop > 0 ? (uint8_t)min(254L, lroundf(a.gnss.hdop * 10)) : 255;
    p.lat_e7 = a.gnss.fix ? (int32_t)llround(a.gnss.lat * 1e7) : 0;
    p.lon_e7 = a.gnss.fix ? (int32_t)llround(a.gnss.lon * 1e7) : 0;
    p.gnss_alt_m = a.gnss.fix ? clamp16(a.gnss.altM) : 0;
    p.kf_h_cm = (int32_t)lroundf(a.snap.h * 100);
    p.kf_v_dms = clamp16(a.snap.v * 10);
    p.baro_h_cm = (int32_t)lroundf(a.snap.baro_h * 100);
    p.acc_cg[0] = clamp16(a.imu.ax * 100);
    p.acc_cg[1] = clamp16(a.imu.ay * 100);
    p.acc_cg[2] = clamp16(a.imu.az * 100);
    p.highg_cg = clamp16(a.highgPeak * 100);
    p.tilt_cdeg = clamp16(a.snap.tilt_deg * 100);
    p.batt_mv = (uint16_t)lroundf(a.battV * 1000);
    p.temp_c = (int8_t)constrain(lroundf(a.baro.tempC ? a.baro.tempC : a.imu.tempC), -128L, 127L);
    p.up_rssi = a.link.up ? (int8_t)constrain(lroundf(a.link.upRssi), -128L, -1L) : 0;
}

void telemetryService(uint32_t nowMs, uint8_t rateHz) {
    if (!radioOk) return;

    if (irqFlag) {
        irqFlag = false;
        if (txBusy) {
            radio.finishTransmit();
            txBusy = false;
            radio.startReceive();
            portENTER_CRITICAL(&gLock);
            app.link.txCount++;
            portEXIT_CRITICAL(&gLock);
        } else {
            handleAck();
        }
    }
    if (txBusy && nowMs - txStartMs > 250) {   // TX-done interrupt missed: recover
        txBusy = false;
        radio.standby();
        radio.startReceive();
        portENTER_CRITICAL(&gLock);
        app.link.txErrors++;
        portEXIT_CRITICAL(&gLock);
    }

    portENTER_CRITICAL(&gLock);
    app.link.up = app.link.lastAckMs && nowMs - app.link.lastAckMs < LINK_TIMEOUT_MS;
    portEXIT_CRITICAL(&gLock);

    if (rateHz == 0) rateHz = 1;
    uint32_t interval = 1000 / rateHz;
    if (!txBusy && nowMs - lastTxMs >= interval) {
        // keep the slot grid steady; don't burst if we fell behind
        lastTxMs = (nowMs - lastTxMs < 2 * interval) ? lastTxMs + interval : nowMs;
        TelemetryPacket p;
        buildPacket(p, nowMs);
        int16_t st = radio.startTransmit((uint8_t *)&p, sizeof(p));
        if (st == RADIOLIB_ERR_NONE) {
            txBusy = true;
            txStartMs = nowMs;
        } else {
            radio.startReceive();
            portENTER_CRITICAL(&gLock);
            app.link.txErrors++;
            portEXIT_CRITICAL(&gLock);
        }
    }
}
