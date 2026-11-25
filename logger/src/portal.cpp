#include "portal.h"
#include <WebServer.h>
#include <WiFi.h>
#include "app.h"
#include "config.h"
#include "packet.h"
#include "settings.h"
#include "telemetry.h"

static WebServer server(80);
static bool running = false;
static char ssid[32];

// ---------------------------------------------------------------- page

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Rocket Logger</title>
<style>
body{background:#121418;color:#e1e1e1;font:15px monospace;margin:0;padding:12px}
h1{font-size:20px;margin:0 0 10px}h2{font-size:14px;color:#8c8c8c;margin:0 0 8px;font-weight:normal}
.p{background:#1e2128;border:1px solid #373c46;border-radius:6px;padding:12px;margin:0 0 12px;max-width:560px}
.r{display:flex;justify-content:space-between;padding:2px 0}.r span:first-child{color:#8c8c8c}
.g{color:#50c878}.w{color:#f0b43c}.b{color:#eb5050}.a{color:#5aaaff}
label{display:block;margin:6px 0 2px;color:#8c8c8c}
input,select{background:#121418;color:#e1e1e1;border:1px solid #373c46;border-radius:4px;padding:6px;width:100%;box-sizing:border-box;font:inherit}
button,a.btn{background:#2a3a55;color:#e1e1e1;border:1px solid #5aaaff;border-radius:4px;padding:7px 10px;margin:4px 4px 0 0;font:inherit;cursor:pointer;text-decoration:none;display:inline-block}
button.danger{border-color:#eb5050;background:#4a2424}
details summary{cursor:pointer;color:#f0b43c;margin:8px 0}
#msg{min-height:1.2em}
</style></head><body>
<h1>ROCKET LOGGER</h1>
<div class="p"><h2>STATUS</h2><div id="st">loading...</div></div>
<div class="p"><h2>SETTINGS</h2>
<label>Link phrase (ground station must match)</label><input id="link_phrase" maxlength="23">
<label>Frequency MHz (863-870, ground station must match)</label><input id="freq_mhz" type="number" step="0.025">
<label>Telemetry rate</label><select id="telem_hz"><option>1</option><option>2</option><option>5</option><option>10</option></select>
<label>Flash logging</label><select id="logging"><option value="1">On</option><option value="0">Off</option></select>
<label>WiFi password (8+ chars, applies after reboot)</label><input id="wifi_pass" maxlength="23">
<label>Pad air temperature &deg;C for baro height (blank = sensor reading at power-on; forgotten at power-off)</label><input id="pad_temp_c" type="number" step="0.5" min="-20" max="45" placeholder="auto">
<details><summary>Advanced: pyro timings (logged only, never transmitted)</summary>
<label>Drogue: seconds after apogee</label><input id="drogue_delay_s" type="number" step="0.1" min="0">
<label>Main: metres above ground, descending</label><input id="main_alt_m" type="number" step="1" min="0">
<label>Drogue backup: seconds after launch (0 = off)</label><input id="drogue_backup_s" type="number" step="0.1" min="0">
<label>Main backup: seconds after launch (0 = off)</label><input id="main_backup_s" type="number" step="0.1" min="0">
<label>Liftoff threshold (g)</label><input id="liftoff_accel_g" type="number" step="0.1" min="1.5">
</details>
<button onclick="save()">Save</button> <span id="msg"></span></div>
<div class="p"><h2>FLIGHT LOG</h2><div id="lg"></div>
<a class="btn" href="/log.csv">Download CSV</a>
<button class="danger" onclick="if(confirm('Erase the whole flight log?'))post('/log/erase')">Erase log</button></div>
<div class="p"><h2>SYSTEM</h2><button onclick="post('/recal')">Recalibrate on pad</button>
<button class="danger" onclick="if(confirm('Reboot?'))post('/reboot')">Reboot</button></div>
<script>
const $=id=>document.getElementById(id);
const F=['link_phrase','freq_mhz','telem_hz','logging','wifi_pass','pad_temp_c','drogue_delay_s','main_alt_m','drogue_backup_s','main_backup_s','liftoff_accel_g'];
function row(k,v,c){return `<div class="r"><span>${k}</span><span class="${c||''}">${v}</span></div>`}
function post(u){fetch(u,{method:'POST'}).then(r=>r.text()).then(t=>$('msg').textContent=t)}
function save(){const b=new URLSearchParams();F.forEach(f=>b.append(f,$(f).value));
fetch('/settings',{method:'POST',body:b}).then(r=>r.text()).then(t=>$('msg').textContent=t)}
fetch('/settings.json').then(r=>r.json()).then(s=>F.forEach(f=>$(f).value=s[f]));
function tick(){fetch('/status.json').then(r=>r.json()).then(s=>{
let h=row('State',s.state,s.state=='READY'?'g':'a')+row('LoRa link',s.link?'CONNECTED':'NO ACK',s.link?'g':'b')
+row('Ground stn hears us',s.link?`${s.gs_rssi} dBm / ${s.gs_snr} dB`:'--')
+row('GNSS fix',s.gnss_silent?'NO DATA':s.fix?'YES':'NO',s.fix?'g':'b')+row('Sats used / in view / HDOP',`${s.sats} / ${s.sats_view} / ${s.hdop}`)
+row('Height / velocity',`${s.h} m / ${s.v} m/s`)+row('Baro height',`${s.baro_h} m`)
+row('Pad air temp',`${s.pad_t} &deg;C (${s.pad_t_src}), power-on ${s.boot_t==null?'--':s.boot_t+' &deg;C'}`,s.pad_t_src=='default 15 C'?'w':'')+row('Tilt',`${s.tilt} deg`)
+row('Battery',`${s.batt} V`,s.batt<3.6?'w':'')
+row('IMU calibration',`LSM ${s.cal_lsm?'yes':'NO'}, gyro ${s.cal_gyro?'yes':'NO'}, ADXL ${s.cal_adxl?'yes':'NO'}`,s.cal_lsm&&s.cal_adxl?'g':'w')
+row('Nose axis',s.align?'measured (align)':'default -Y (not aligned)',s.align?'g':'w')
+row('ADXL pad zero',s.hg_zero_ok?s.hg_zero.map(x=>x.toFixed(2)).join(' ')+' g':'not done',s.hg_zero_ok?'g':'w')
+row('Sensor reads',`IMU ${s.imu_fifo?'FIFO':'polled'}, ADXL ${s.hg_fifo?'FIFO':'polled'}`);
for(const k of ['baro','imu','highg']){const x=s[k];h+=row(k.toUpperCase(),x.ok?`OK  ${x.reads} reads, ${x.errors} err, gap ${x.gap_ms} ms`:(x.present?'STALE':'NOT FOUND'),x.ok?'g':'b')}
$('st').innerHTML=h;
$('lg').innerHTML=row('Used',`${s.log_kb} / ${s.log_cap_kb} KB`)+row('Status',s.log_status,s.log_status=='OK'?'g':'w')+row('Dropped records',s.log_dropped);
}).catch(()=>{})}
tick();setInterval(tick,1000);
</script></body></html>)HTML";

// ---------------------------------------------------------------- handlers

static void sendText(int code, const String &t) { server.send(code, "text/plain", t); }

// Copy `in` with JSON string escaping.
static void jsonEscape(char *out, size_t n, const char *in) {
    size_t o = 0;
    for (; *in && o + 2 < n; in++) {
        if (*in == '"' || *in == '\\') out[o++] = '\\';
        out[o++] = (uint8_t)*in < 0x20 ? ' ' : *in;
    }
    out[o] = 0;
}

static void handleStatus() {
    AppState a = appCopy();
    uint32_t now = millis();
    auto sensor = [&](const SensorHealth &h) {
        char b[128];
        snprintf(b, sizeof(b), "{\"present\":%d,\"ok\":%d,\"reads\":%lu,\"errors\":%lu,\"gap_ms\":%.1f}", h.present,
                 sensorFresh(h, now), (unsigned long)h.reads, (unsigned long)h.errors, h.maxGapUs / 1000.0);
        return String(b);
    };
    const char *logStatus = !flightLog.ok() ? "NO PARTITION" : flightLog.erasing() ? "ERASING" : flightLog.full() ? "FULL"
                          : flightLog.writeErrors() ? "WRITE ERRORS" : !settings.logging ? "OFF" : "OK";
    char bootT[12];
    if (isnan(a.bootTempC)) strcpy(bootT, "null");
    else snprintf(bootT, sizeof(bootT), "%.1f", a.bootTempC);
    char b[1024];
    snprintf(b, sizeof(b),
             "{\"pad_t\":%.1f,\"pad_t_src\":\"%s\",\"boot_t\":%s,\"state\":\"%s\",\"link\":%d,\"gs_rssi\":%d,\"gs_snr\":%.1f,\"fix\":%d,\"sats\":%u,\"sats_view\":%u,\"gnss_silent\":%d,\"hdop\":%.1f,"
             "\"h\":%.1f,\"v\":%.1f,\"baro_h\":%.1f,\"tilt\":%.1f,\"batt\":%.2f,\"log_kb\":%lu,\"log_cap_kb\":%lu,"
             "\"log_status\":\"%s\",\"log_dropped\":%lu,\"cal_lsm\":%d,\"cal_gyro\":%d,\"cal_adxl\":%d,"
             "\"align\":%d,\"imu_fifo\":%d,\"hg_fifo\":%d,\"hg_zero_ok\":%d,\"hg_zero\":[%.3f,%.3f,%.3f],",
             a.padTempC, padTempSourceName(a.padTempSrc), bootT,
             flightStateName(a.snap.state), a.link.up, a.link.gsRssi, a.link.gsSnr, a.gnss.fix, a.gnss.sats, a.gnss.satsView, a.gnss.silent, a.gnss.hdop,
             a.snap.h, a.snap.v, a.snap.baro_h, a.snap.tilt_deg, a.battV, (unsigned long)(flightLog.usedBytes() / 1024),
             (unsigned long)(flightLog.capacity() / 1024), logStatus, (unsigned long)flightLog.dropped(), a.calLsm,
             a.calGyro, a.calAdxl, a.alignOk, a.imuFifo, a.highgFifo, a.snap.highg_zero_ok, a.snap.highg_zero[0],
             a.snap.highg_zero[1], a.snap.highg_zero[2]);
    String out(b);
    out += "\"baro\":" + sensor(a.hBaro) + ",\"imu\":" + sensor(a.hImu) + ",\"highg\":" + sensor(a.hHighg) + "}";
    server.send(200, "application/json", out);
}

static void handleSettingsJson() {
    char b[448], phrase[64], pass[64], padT[12];
    if (isnan(padTempOverrideC)) strcpy(padT, "\"\"");
    else snprintf(padT, sizeof(padT), "%.1f", padTempOverrideC);
    jsonEscape(phrase, sizeof(phrase), settings.link_phrase);
    jsonEscape(pass, sizeof(pass), settings.wifi_pass);
    const FlightConfig &f = settings.flight;
    snprintf(b, sizeof(b),
             "{\"link_phrase\":\"%s\",\"freq_mhz\":%.3f,\"telem_hz\":%u,\"logging\":%d,\"wifi_pass\":\"%s\",\"pad_temp_c\":%s,"
             "\"drogue_delay_s\":%.1f,\"main_alt_m\":%.0f,\"drogue_backup_s\":%.1f,\"main_backup_s\":%.1f,"
             "\"liftoff_accel_g\":%.1f}",
             phrase, settings.freq_mhz, settings.telem_hz, settings.logging, pass, padT,
             f.drogue_delay_s, f.main_alt_m, f.drogue_backup_s, f.main_backup_s, f.liftoff_accel_g);
    server.send(200, "application/json", b);
}

static void handleSettingsPost() {
    AppState a = appCopy();
    if (a.snap.state >= STATE_BOOST && a.snap.state <= STATE_MAIN) { sendText(409, "In flight"); return; }
    Settings s = settings;
    String phrase = server.arg("link_phrase");
    float freq = server.arg("freq_mhz").toFloat();
    int hz = server.arg("telem_hz").toInt();
    String pass = server.arg("wifi_pass");
    if (phrase.length() < 1 || phrase.length() >= sizeof(s.link_phrase)) { sendText(400, "Link phrase: 1-23 chars"); return; }
    if (freq < 863.0f || freq > 870.0f) { sendText(400, "Frequency must be 863-870 MHz"); return; }
    if (hz != 1 && hz != 2 && hz != 5 && hz != 10) { sendText(400, "Telemetry rate: 1, 2, 5 or 10"); return; }
    if (pass.length() < 8 || pass.length() >= sizeof(s.wifi_pass)) { sendText(400, "WiFi password: 8-23 chars"); return; }
    String padArg = server.arg("pad_temp_c");
    padArg.trim();
    float padT = NAN;
    if (padArg.length()) {
        padT = padArg.toFloat();
        if (padT < PAD_TEMP_MIN_C || padT > PAD_TEMP_MAX_C) { sendText(400, "Pad temperature: -20 to 45 C, or blank"); return; }
    }
    FlightConfig f;
    f.drogue_delay_s = server.arg("drogue_delay_s").toFloat();
    f.main_alt_m = server.arg("main_alt_m").toFloat();
    f.drogue_backup_s = server.arg("drogue_backup_s").toFloat();
    f.main_backup_s = server.arg("main_backup_s").toFloat();
    f.liftoff_accel_g = server.arg("liftoff_accel_g").toFloat();
    if (f.drogue_delay_s < 0 || f.drogue_delay_s > 30 || f.main_alt_m < 0 || f.main_alt_m > 3000 ||
        f.drogue_backup_s < 0 || f.main_backup_s < 0 || f.liftoff_accel_g < 1.5f || f.liftoff_accel_g > 20) {
        sendText(400, "Advanced value out of range");
        return;
    }
    strlcpy(s.link_phrase, phrase.c_str(), sizeof(s.link_phrase));
    strlcpy(s.wifi_pass, pass.c_str(), sizeof(s.wifi_pass));
    bool radioChange = s.freq_mhz != freq;
    s.freq_mhz = freq;
    s.telem_hz = hz;
    s.logging = server.arg("logging") == "1";
    s.flight = f;
    settings = s;
    padTempOverrideC = padT;
    settingsSave();
    reqApplySettings = true;
    telemetrySetLinkId(linkIdFromPhrase(settings.link_phrase));
    if (radioChange) telemetrySetFrequency(settings.freq_mhz);
    sendText(200, "Saved");
}

// Streams Print output as HTTP chunks.
class ChunkPrint : public Print {
public:
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t *b, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            buf_[len_++] = b[i];
            if (len_ == sizeof(buf_)) flush();
        }
        return n;
    }
    void flush() override {
        if (len_) server.sendContent((const char *)buf_, len_);
        len_ = 0;
    }

private:
    uint8_t buf_[1400];
    size_t len_ = 0;
};

static void handleLogCsv() {
    AppState a = appCopy();
    if (a.snap.state >= STATE_BOOST && a.snap.state <= STATE_MAIN) { sendText(409, "In flight"); return; }
    char name[64];
    snprintf(name, sizeof(name), "attachment; filename=\"flightlog_boot%lu.csv\"", (unsigned long)flightLog.bootCount());
    server.sendHeader("Content-Disposition", name);
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/csv", "");
    ChunkPrint cp;
    flightLog.exportCsv(cp);
    cp.flush();
    server.sendContent("");
}

static void handleLogErase() {
    AppState a = appCopy();
    if (a.snap.state >= STATE_BOOST && a.snap.state <= STATE_MAIN) { sendText(409, "In flight"); return; }
    flightLog.requestErase();
    sendText(200, "Erasing (watch the status line)");
}

static void handleRecal() {
    reqRecalibrate = true;
    sendText(200, "Recalibrating - keep the logger still for 10 s");
}

// ---------------------------------------------------------------- lifecycle

void portalStart() {
    if (running) return;
    uint8_t mac[6];
    WiFi.macAddress(mac);
    snprintf(ssid, sizeof(ssid), "RocketLogger-%02X%02X", mac[4], mac[5]);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, settings.wifi_pass);
    static bool routes = false;
    if (!routes) {
        routes = true;
        server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
        server.on("/status.json", HTTP_GET, handleStatus);
        server.on("/settings.json", HTTP_GET, handleSettingsJson);
        server.on("/settings", HTTP_POST, handleSettingsPost);
        server.on("/recal", HTTP_POST, handleRecal);
        server.on("/log.csv", HTTP_GET, handleLogCsv);
        server.on("/log/erase", HTTP_POST, handleLogErase);
        server.on("/reboot", HTTP_POST, [] { sendText(200, "Rebooting"); delay(200); ESP.restart(); });
    }
    server.begin();
    running = true;
    portENTER_CRITICAL(&gLock);
    app.wifiOn = true;
    portEXIT_CRITICAL(&gLock);
    Serial.printf("WiFi AP '%s' up, portal at http://%s/\n", ssid, WiFi.softAPIP().toString().c_str());
}

void portalStop() {
    if (!running) return;
    server.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    running = false;
    portENTER_CRITICAL(&gLock);
    app.wifiOn = false;
    portEXIT_CRITICAL(&gLock);
    Serial.println("WiFi off");
}

bool portalRunning() { return running; }

void portalService() {
    if (running) server.handleClient();
}
