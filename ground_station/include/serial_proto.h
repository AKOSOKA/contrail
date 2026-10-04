// Checksummed line protocol on USB serial: $TYPE,field,...*CCCC\r\n
// CCCC is CRC16-CCITT (0x1021, init 0xFFFF) over the bytes between '$' and '*'.
// See ground_station/SERIAL_PROTOCOL.md for the line types.
#pragma once
#include <stddef.h>
#include <stdint.h>

uint16_t crc16_ccitt(const char *data, size_t len);

class SerialLine {
public:
    explicit SerialLine(const char *type);
    void addInt(long v);
    void addUInt(unsigned long v);
    void addFloat(float v, int decimals);  // NaN is written as an empty field
    void addEmpty();
    void addText(const char *s);           // '$', '*' and line breaks are replaced
    void send();                           // appends the CRC and writes to Serial

private:
    void sep();
    void append(const char *s);
    char buf_[384];
    size_t len_;
};

// Formats like printf and sends it as a $MSG line.
void serialMsg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
