#include "settings.h"
#include <Preferences.h>
#include <math.h>   // NAN
#include <string.h>

Settings settings;
float padTempOverrideC = NAN;

static const char *NS = "rlog";
static const uint16_t SETTINGS_LAYOUT = 1;   // bump when Settings changes shape

void settingsLoad() {
    Preferences p;
    if (!p.begin(NS, true)) return;   // nothing saved yet: keep defaults
    if (p.getUShort("layout", 0) == SETTINGS_LAYOUT && p.getBytesLength("s") == sizeof(Settings)) {
        p.getBytes("s", &settings, sizeof(Settings));
        settings.link_phrase[sizeof(settings.link_phrase) - 1] = 0;
        settings.wifi_pass[sizeof(settings.wifi_pass) - 1] = 0;
    }
    p.end();
}

void settingsSave() {
    Preferences p;
    if (!p.begin(NS, false)) return;
    p.putUShort("layout", SETTINGS_LAYOUT);
    p.putBytes("s", &settings, sizeof(Settings));
    p.end();
}
