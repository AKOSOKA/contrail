#include <Arduino.h>
#include <math.h>
#include <stdarg.h>
#include "serial_proto.h"

uint16_t crc16_ccitt(const char *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(uint8_t)data[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

SerialLine::SerialLine(const char *type) : len_(0) {
    buf_[len_++] = '$';
    append(type);
}

void SerialLine::append(const char *s) {
    // keep room for "*CCCC\r\n\0"
    while (*s && len_ < sizeof(buf_) - 8) buf_[len_++] = *s++;
}

void SerialLine::sep() { append(","); }

void SerialLine::addInt(long v) {
    char t[16];
    snprintf(t, sizeof(t), "%ld", v);
    sep();
    append(t);
}

void SerialLine::addUInt(unsigned long v) {
    char t[16];
    snprintf(t, sizeof(t), "%lu", v);
    sep();
    append(t);
}

void SerialLine::addFloat(float v, int decimals) {
    sep();
    if (isnan(v)) return;
    char t[24];
    snprintf(t, sizeof(t), "%.*f", decimals, (double)v);
    append(t);
}

void SerialLine::addEmpty() { sep(); }

void SerialLine::addText(const char *s) {
    sep();
    for (; *s && len_ < sizeof(buf_) - 8; s++) {
        char c = *s;
        if (c == '$' || c == '*') c = '_';
        else if (c == '\r' || c == '\n') c = ' ';
        buf_[len_++] = c;
    }
}

void SerialLine::send() {
    uint16_t crc = crc16_ccitt(buf_ + 1, len_ - 1);
    snprintf(buf_ + len_, sizeof(buf_) - len_, "*%04X\r\n", crc);
    Serial.write((const uint8_t *)buf_, strlen(buf_));
}

void serialMsg(const char *fmt, ...) {
    char t[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(t, sizeof(t), fmt, ap);
    va_end(ap);
    SerialLine line("MSG");
    line.addText(t);
    line.send();
}
