// Persistent settings (NVS), edited from the WiFi portal.
#pragma once
#include <stdint.h>
#include "flight_types.h"
#include "packet.h"

struct Settings {
    // basic
    char     link_phrase[24] = LINK_PHRASE_DEFAULT;   // both ends must match (packet link id)
    float    freq_mhz = LORA_FREQ_MHZ;    // both ends must match
    uint8_t  telem_hz = 10;                // 1, 2, 5 or 10
    bool     logging = true;               // flash logging on/off
    char     wifi_pass[24] = "rocketlogger";
    // advanced (pyro timings + liftoff threshold)
    FlightConfig flight;
};

extern Settings settings;

void settingsLoad();
void settingsSave();
