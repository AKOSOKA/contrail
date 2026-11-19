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

// Pad air temperature override (deg C) for the baro height scale, set in the portal.
// NAN = use the BMP280 reading taken in the first second after power-on. Deliberately
// NOT saved: it is forgotten at power-off so one day's air temperature can never leak
// into another day's flight.
extern float padTempOverrideC;
static const float PAD_TEMP_MIN_C = -20.0f, PAD_TEMP_MAX_C = 45.0f;   // plausible field air

void settingsLoad();
void settingsSave();
