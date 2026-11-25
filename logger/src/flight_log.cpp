#include "flight_log.h"
#include <Preferences.h>
#include <esp_partition.h>
#include "flight_types.h"

#define PART(p) ((const esp_partition_t *)(p))
static const esp_partition_subtype_t LOG_SUBTYPE = (esp_partition_subtype_t)0x40;

uint16_t crc16Ccitt(const uint8_t *data, size_t n, uint16_t crc) {
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

static uint16_t recordCrc(const uint8_t *rec) {
    uint8_t tmp[LOG_REC_SIZE];
    memcpy(tmp, rec, LOG_REC_SIZE);
    tmp[2] = tmp[3] = 0;
    return crc16Ccitt(tmp, LOG_REC_SIZE);
}

bool FlightLog::validRecord(const uint8_t *rec) {
    if (rec[0] < REC_BOOT || rec[0] > REC_CAL) return false;
    uint16_t stored = rec[2] | (rec[3] << 8);
    return stored == recordCrc(rec);
}

bool FlightLog::slotErased(uint32_t slot) {
    uint8_t b = 0;
    esp_partition_read(PART(part_), slot * LOG_REC_SIZE, &b, 1);
    return b == 0xFF;
}

// Records are appended contiguously from offset 0, so the first erased slot is the head.
uint32_t FlightLog::findHead() {
    uint32_t lo = 0, hi = size_ / LOG_REC_SIZE;   // answer in [lo, hi]
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        if (slotErased(mid)) hi = mid;
        else lo = mid + 1;
    }
    return lo * LOG_REC_SIZE;
}

bool FlightLog::begin() {
    part_ = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, LOG_SUBTYPE, "flightlog");
    if (!part_) {
        Serial.println("Flight log: no 'flightlog' partition (check board_build.partitions)");
        return false;
    }
    size_ = PART(part_)->size;

    // A brand-new partition may hold leftovers from an old firmware: wipe it once.
    uint8_t first[LOG_REC_SIZE];
    esp_partition_read(PART(part_), 0, first, sizeof(first));
    if (first[0] != 0xFF && !validRecord(first)) {
        Serial.println("Flight log: partition not initialised, erasing (one-off, takes a while)");
        esp_partition_erase_range(PART(part_), 0, size_);
    }
    head_ = findHead();
    full_ = head_ + LOG_REC_SIZE > size_;

    Preferences p;
    p.begin("rlog", false);
    bootCount_ = p.getUInt("boots", 0) + 1;
    p.putUInt("boots", bootCount_);
    p.end();

    ok_ = true;
    Serial.printf("Flight log: %lu / %lu KB used, boot #%lu\n", (unsigned long)(head_ / 1024),
                  (unsigned long)(size_ / 1024), (unsigned long)bootCount_);
    return true;
}

bool FlightLog::push(void *rec) {
    uint8_t *r = (uint8_t *)rec;
    uint16_t crc = recordCrc(r);
    r[2] = crc & 0xFF;
    r[3] = crc >> 8;
    bool queued = false;
    portENTER_CRITICAL(&mux_);
    int next = (rHead_ + 1) % RING_RECS;
    if (next != rTail_) {
        memcpy(ring_[rHead_], r, LOG_REC_SIZE);
        rHead_ = next;
        queued = true;
    } else {
        dropped_++;
    }
    portEXIT_CRITICAL(&mux_);
    return queued;
}

void FlightLog::writerTick() {
    if (!ok_) return;
    if (eraseRequested_) {
        eraseRequested_ = false;
        erasing_ = true;
        esp_partition_erase_range(PART(part_), 0, size_);
        head_ = 0;
        full_ = false;
        erasing_ = false;
        portENTER_CRITICAL(&mux_);
        rTail_ = rHead_;   // anything queued during the erase is stale
        portEXIT_CRITICAL(&mux_);
        return;
    }
    // Drain in contiguous chunks so each flash write is as large as possible.
    while (true) {
        int tail, headSnap;
        portENTER_CRITICAL(&mux_);
        tail = rTail_;
        headSnap = rHead_;
        portEXIT_CRITICAL(&mux_);
        if (tail == headSnap) break;
        int n = (headSnap > tail) ? headSnap - tail : RING_RECS - tail;
        if (n > 16) n = 16;   // <= 1 KB per write keeps each cache-disabled window short
        uint32_t bytes = n * LOG_REC_SIZE;
        if (head_ + bytes > size_) {
            full_ = true;
            portENTER_CRITICAL(&mux_);
            dropped_ += (rHead_ - rTail_ + RING_RECS) % RING_RECS;
            rTail_ = rHead_;
            portEXIT_CRITICAL(&mux_);
            break;
        }
        if (esp_partition_write(PART(part_), head_, ring_[tail], bytes) != ESP_OK) writeErrors_++;
        head_ += bytes;
        portENTER_CRITICAL(&mux_);
        rTail_ = (tail + n) % RING_RECS;
        portEXIT_CRITICAL(&mux_);
    }
}

// ---------------------------------------------------------------- CSV export

static const char *eventName(uint8_t c) {
    switch (c) {
        case EVT_STATE_CHANGE: return "STATE";
        case EVT_LIFTOFF: return "LIFTOFF";
        case EVT_APOGEE: return "APOGEE";
        case EVT_PYRO_DROGUE: return "PYRO_DROGUE";
        case EVT_PYRO_MAIN: return "PYRO_MAIN";
        case EVT_PYRO_DROGUE_BACKUP: return "PYRO_DROGUE_BACKUP";
        case EVT_PYRO_MAIN_BACKUP: return "PYRO_MAIN_BACKUP";
        case EVT_TOUCHDOWN: return "TOUCHDOWN";
        case EVT_CALIBRATED: return "CALIBRATED";
        case EVT_BARO_FORCED: return "BARO_FORCED";
        case EVT_IMU_LOST: return "IMU_LOST";
        default: return "?";
    }
}

static const char CSV_HEADER[] =
    "type,t_ms,state,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,hx_g,hy_g,hz_g,p_pa,temp_c,alt_baro_m,"
    "alt_est_m,vel_est_ms,acc_vert_ms2,acc_bias_ms2,q0,q1,q2,q3,tilt_deg,clips,flags,"
    "lat,lon,gnss_alt_m,fix_quality,fix_type,sats,hdop,pdop,speed_ms,course_deg,utc_time,utc_date,"
    "event,ev_a,ev_b,info,hg_peak_g,n_imu,sat\n";

uint32_t FlightLog::exportCsv(Print &out) {
    if (!ok_) return 0;
    out.print(CSV_HEADER);
    char line[480];
    uint8_t rec[LOG_REC_SIZE];
    uint32_t n = 0, end = head_;
    for (uint32_t off = 0; off + LOG_REC_SIZE <= end; off += LOG_REC_SIZE) {
        esp_partition_read(PART(part_), off, rec, LOG_REC_SIZE);
        if (!validRecord(rec)) continue;
        const LogHeader *h = (const LogHeader *)rec;
        const char *st = flightStateName(h->state);
        int len = 0;
        switch (h->type) {
            case REC_SENSOR: {
                const SensorRec *s = (const SensorRec *)rec;
                char peak[12] = "";
                if (s->n_imu) snprintf(peak, sizeof(peak), "%.1f", s->highg_peak_dg / 10.0);
                len = snprintf(line, sizeof(line),
                    "S,%lu,%s,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,"
                    "%.4f,%.4f,%.4f,%.4f,%.2f,%u,%u,,,,,,,,,,,,,,,,,%s,%u,%u\n",
                    (unsigned long)h->t_ms, st, s->acc_mg[0] / 1000.0, s->acc_mg[1] / 1000.0, s->acc_mg[2] / 1000.0,
                    s->gyro_ddps[0] / 10.0, s->gyro_ddps[1] / 10.0, s->gyro_ddps[2] / 10.0, s->highg_cg[0] / 100.0,
                    s->highg_cg[1] / 100.0, s->highg_cg[2] / 100.0, s->pressure_pa, s->temp_cc / 100.0, s->baro_h,
                    s->kf_h, s->kf_v, s->acc_vert_cms2 / 100.0, s->bias_mms2 / 1000.0, s->q[0] / 32767.0,
                    s->q[1] / 32767.0, s->q[2] / 32767.0, s->q[3] / 32767.0, s->tilt_cdeg / 100.0, s->clips, s->flags,
                    peak, s->n_imu, s->sat);
                break;
            }
            case REC_GNSS: {
                const GnssRec *g = (const GnssRec *)rec;
                len = snprintf(line, sizeof(line),
                    "G,%lu,%s,,,,,,,,,,,,,,,,,,,,,,,,%.7f,%.7f,%.2f,%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%08lu,%06lu,,,,,,,\n",
                    (unsigned long)h->t_ms, st, g->lat_e7 / 1e7, g->lon_e7 / 1e7, g->alt_cm / 100.0, g->fix_quality,
                    g->fix_type, g->sats, g->hdop_x100 / 100.0, g->pdop_x100 / 100.0, g->speed_cms / 100.0,
                    g->course_cdeg / 100.0, (unsigned long)g->utc_time, (unsigned long)g->utc_date);
                break;
            }
            case REC_EVENT: {
                const EventRec *e = (const EventRec *)rec;
                char info[24] = "";
                if (e->code == EVT_STATE_CHANGE)
                    snprintf(info, sizeof(info), "%s->%s", flightStateName(e->b), flightStateName(e->a));
                len = snprintf(line, sizeof(line), "E,%lu,%s,,,,,,,,,,,,,%.2f,%.2f,,,,,,,,,,,,,,,,,,,,,,%s,%u,%u,%s,,,\n",
                               (unsigned long)h->t_ms, st, e->h, e->v, eventName(e->code), e->a, e->b, info);
                break;
            }
            case REC_BOOT: {
                const BootRec *b = (const BootRec *)rec;
                len = snprintf(line, sizeof(line),
                    "B,%lu,%s,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,boot=%lu freq=%.3f telem_hz=%u link_id=%u logging=%u "
                    "liftoff_g=%.2f drogue_delay_s=%.1f main_alt_m=%.0f drogue_backup_s=%.1f main_backup_s=%.1f "
                    "cal_lsm=%u cal_adxl=%u boot_temp_c=%.1f pad_temp_c=%.1f pad_temp_src=%u reset_reason=%u "
                    "at_boot_imu=%u at_boot_adxl=%u at_boot_baro=%u,,,\n",
                    (unsigned long)h->t_ms, st, (unsigned long)b->boot_count, b->freq_mhz, b->telem_hz, b->link_id,
                    b->logging, b->liftoff_g, b->drogue_delay_s, b->main_alt_m, b->drogue_backup_s, b->main_backup_s,
                    b->cal_lsm, b->cal_adxl, b->boot_temp_c, b->pad_temp_c, b->pad_temp_src, b->reset_reason,
                    b->present_at_boot & 1, (b->present_at_boot >> 1) & 1, (b->present_at_boot >> 2) & 1);
                break;
            }
            case REC_CAL: {
                const CalRec *c = (const CalRec *)rec;
                len = snprintf(line, sizeof(line),
                    "C,%lu,%s,,,,,,,,,,,,,,,,,%.4f,%.4f,%.4f,%.4f,,,,,,,,,,,,,,,,,,,p0=%.1f gyro_bias=%.3f/%.3f/%.3f pad_temp_c=%.1f baro_scale=%.4f "
                    "adxl_zero=%.3f/%.3f/%.3f adxl_zero_ok=%u,,,\n",
                    (unsigned long)h->t_ms, st, c->q[0], c->q[1], c->q[2], c->q[3], c->p0, c->gyro_bias[0],
                    c->gyro_bias[1], c->gyro_bias[2], c->pad_temp_c, c->baro_scale, c->highg_zero[0], c->highg_zero[1],
                    c->highg_zero[2], c->highg_zero_ok);
                break;
            }
            case REC_TEXT: {
                const TextRec *x = (const TextRec *)rec;
                char text[57];
                memcpy(text, x->text, 56);
                text[56] = 0;
                for (char *c = text; *c; c++) if (*c == ',' || *c == '\n') *c = ' ';
                len = snprintf(line, sizeof(line), "T,%lu,%s,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,%s,,,\n",
                               (unsigned long)h->t_ms, st, text);
                break;
            }
        }
        if (len > 0) {
            out.write((const uint8_t *)line, len);
            n++;
        }
        if ((n & 255) == 0) delay(1);   // let the idle task (watchdog) run on long exports
    }
    return n;
}
