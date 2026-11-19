// Ground station GUI (Processing 4)
// Reads the telemetry lines the Heltec V3 ground station prints over USB serial (format in
// telemetry.pde) and shows FSM state, Kalman/baro/GNSS altitude, velocity, raw sensors,
// GNSS quality, link quality, a map track and time since the last packet.
// Any other line from the board (boot messages, RX errors) goes to the console strip.
//
// Tabs: telemetry (parser, data model, CSV log)  demo (simulated flight)  map_tiles (OSM tiles)
//
// Keys: 1-9 pick a serial port   R rescan ports   P change port
//       D demo data (no hardware)  H set home to current fix
//       L toggle CSV logging       C clear track, charts and peaks
//       M map tiles on/off         T prefetch map tiles around the last fix

import processing.serial.*;

static final int BAUD = 115200;
static final int HISTORY = 7200;              // samples kept for charts (12 min at 10 Hz)
static final long WINDOW_MS = 10 * 60 * 1000;  // charts show a rolling last 10 minutes
static final int TRACK_MAX = 5000;            // track points kept
static final int LINK_WARN_MS = 2000;         // packet age turns amber
static final int LINK_LOST_MS = 5000;         // packet age turns red (matches the firmware's LINK_TIMEOUT_MS)
static final float G = 9.81;

Serial port;
String portName = null;
String[] ports = new String[0];
boolean demo = false;
final ArrayList<String> rxQueue = new ArrayList<String>();   // filled on the serial thread, drained in draw()
String[] consoleLines = new String[4];

PFont mono, monoBig, monoSmall;

color BG = color(18, 20, 24), PANEL = color(30, 33, 40), EDGE = color(55, 60, 70);
color TEXT = color(225), DIM = color(140), ACCENT = color(90, 170, 255);
color GOOD = color(80, 200, 120), WARN = color(240, 180, 60), BAD = color(235, 80, 80);
color PURPLE = color(190, 130, 255);

// One colour per FSM state, same order as STATE_NAMES
color[] STATE_COLORS = {
  color(140), color(80, 200, 120), color(235, 80, 80), color(240, 140, 60),
  color(240, 220, 80), color(90, 170, 255), color(190, 130, 255), color(80, 200, 200)
};

void setup() {
  size(1280, 760);
  java.util.Locale.setDefault(java.util.Locale.US);   // '.' decimals in text and CSV everywhere
  surface.setTitle("Rocket Ground Station");
  surface.setResizable(true);
  mono = createFont("Monospaced", 14);
  monoBig = createFont("Monospaced", 26);
  monoSmall = createFont("Monospaced", 12);
  for (int i = 0; i < consoleLines.length; i++) consoleLines[i] = "";
  scanPorts();
  autoConnect();
}

void draw() {
  drainSerial();
  if (demo) demoTick();

  background(BG);
  drawTopBar();
  drawStateStrip(16, 58, width - 32, 40);

  int top = 110, gap = 12, bottom = height - 96;
  int c1x = 16, c1w = 300;
  int c2x = c1x + c1w + gap, c2w = 270;
  int rx = c2x + c2w + gap, rw = width - rx - 16;

  int y = top;
  y = drawFlightPanel(c1x, y, c1w) + gap;
  y = drawGnssPanel(c1x, y, c1w) + gap;
  drawLinkPanel(c1x, y, c1w, bottom - y);

  y = top;
  y = drawSensorPanel(c2x, y, c2w) + gap;
  drawLoggerPanel(c2x, y, c2w, bottom - y);

  int mapH = (int)((bottom - top) * 0.46);
  drawTrack(rx, top, rw, mapH);
  int chartY = top + mapH + gap;
  int chartH = (bottom - chartY - 2 * gap) / 3;
  drawChart(rx, chartY, rw, chartH, "ALTITUDE AGL (m)",
    new FloatRing[] { altGnssHist, altBaroHist, altKfHist }, new color[] { DIM, PURPLE, ACCENT }, new String[] { "gnss (above home)", "baro", "kalman" });
  chartY += chartH + gap;
  drawChart(rx, chartY, rw, chartH, "VERTICAL VELOCITY (m/s)  /  |ACCEL| (m/s²)",
    new FloatRing[] { accelHist, velHist }, new color[] { WARN, GOOD }, new String[] { "accel", "velocity" });
  chartY += chartH + gap;
  drawChart(rx, chartY, rw, bottom - chartY, "RSSI (dBm) / SNR (dB)",
    new FloatRing[] { rssiBHist, rssiHist, snrHist }, new color[] { color(150, 110, 40), WARN, GOOD }, new String[] { "rssi B", "rssi", "snr" });

  drawConsole(16, height - 82, width - 32, 66);

  if (port == null && !demo) drawPortPicker();
}

// ---------------------------------------------------------------- serial

void scanPorts() {
  try {
    ports = Serial.list();
  } catch (Exception e) {
    ports = new String[0];
  }
}

boolean likelyBoard(String p) {
  String s = p.toLowerCase();
  return s.contains("usbserial") || s.contains("usbmodem") || s.contains("ttyusb")
      || s.contains("ttyacm") || s.contains("slab") || s.startsWith("com");
}

// Connect straight away when exactly one port looks like a USB board.
void autoConnect() {
  String only = null;
  int n = 0;
  for (String p : ports) if (likelyBoard(p)) { only = p; n++; }
  if (n == 1) openPort(only);
}

void openPort(String name) {
  closePort();
  try {
    port = new Serial(this, name, BAUD);
    port.bufferUntil('\n');
    portName = name;
    demo = false;
    console("Connected to " + name);
  } catch (Exception e) {
    port = null;
    console("Could not open " + name + ": " + e.getMessage());
  }
}

void closePort() {
  if (port != null) {
    try { port.stop(); } catch (Exception e) { }
  }
  port = null;
  portName = null;
}

// Runs on the serial library's thread: only queue the line here.
void serialEvent(Serial p) {
  try {
    String line = p.readStringUntil('\n');
    if (line == null) return;
    synchronized (rxQueue) { rxQueue.add(line.trim()); }
  } catch (Exception e) { }
}

void drainSerial() {
  String[] lines;
  synchronized (rxQueue) {
    lines = rxQueue.toArray(new String[0]);
    rxQueue.clear();
  }
  for (String l : lines) handleLine(l, millis());
}

void exit() {
  if (csvLog != null) { csvLog.flush(); csvLog.close(); }
  closePort();
  tileExec.shutdownNow();
  super.exit();
}

// ---------------------------------------------------------------- input

void keyPressed() {
  char k = Character.toLowerCase(key);
  if (port == null && !demo && k >= '1' && k <= '9') {
    int i = k - '1';
    if (i < ports.length) openPort(ports[i]);
  } else if (k == 'r') {
    scanPorts();
  } else if (k == 'p') {
    closePort(); demo = false; scanPorts();
  } else if (k == 'd') {
    closePort(); demo = true; demoStart(); console("Demo data on");
  } else if (k == 'h') {
    setHome();
  } else if (k == 'l') {
    toggleLog();
  } else if (k == 'c') {
    clearHistory();
  } else if (k == 'm') {
    mapTiles = !mapTiles;
    console("Map tiles " + (mapTiles ? "on" : "off"));
  } else if (k == 't') {
    prefetchTiles(1500);
  }
}

void mousePressed() {
  if (port != null || demo) return;
  int i = pickerRowAt(mouseX, mouseY);
  if (i >= 0) openPort(ports[i]);
}

// ---------------------------------------------------------------- drawing

void drawTopBar() {
  noStroke();
  fill(PANEL);
  rect(0, 0, width, 50);
  textFont(monoBig);
  textAlign(LEFT, CENTER);
  fill(TEXT);
  text("ROCKET GROUND STATION", 16, 24);

  textFont(mono);
  String src = demo ? "DEMO DATA" : (port != null ? portName + " @ " + BAUD : "NOT CONNECTED");
  fill(demo ? WARN : (port != null ? GOOD : BAD));
  text(src, 380, 16);
  fill(DIM);
  String stats = "packets " + packets + "   missed " + missed + lossText();
  if (badLines > 0) stats += "   bad " + badLines;
  text(stats, 380, 34);
  if (csvLog != null) { fill(BAD); text("● REC", 380 + textWidth(stats) + 20, 34); }

  // Time since last packet, green -> amber -> red
  textAlign(RIGHT, CENTER);
  if (!haveData) {
    fill(DIM);
    textFont(mono);
    text("WAITING FOR LOGGER", width - 16, 24);
  } else {
    int age = millis() - lastRxMillis;
    fill(ageColor(age));
    textFont(monoBig);
    String ageText = ageClock(age);
    text(ageText, width - 16, 22);
    float labelX = min(width - 140, width - 16 - textWidth(ageText) - 20);   // keep clear of a long timer
    textFont(mono);
    text(age < LINK_LOST_MS ? "since last packet" : "LINK LOST", labelX, 16);
    // Wall-clock time of the last packet, so an overnight run shows when the logger went quiet
    textFont(monoSmall);
    fill(DIM);
    text("last heard " + lastHeardText(), labelX, 35);
  }
}

// Packet age: tenths of a second while the link is live (under a minute), then h:mm:ss
String ageClock(int ms) {
  if (ms < 60000) return String.format("%.1f s", ms / 1000.0);
  int sec = ms / 1000;
  return String.format("%d:%02d:%02d", sec / 3600, (sec / 60) % 60, sec % 60);
}

// Smooth green -> amber -> red as the packet age grows
color ageColor(int age) {
  if (age <= LINK_WARN_MS) return lerpColor(GOOD, WARN, constrain(age / (float)LINK_WARN_MS, 0, 1) * 0.3);
  if (age <= LINK_LOST_MS) return lerpColor(WARN, BAD, (age - LINK_WARN_MS) / (float)(LINK_LOST_MS - LINK_WARN_MS));
  return BAD;
}

String lossText() {
  int total = packets + missed;
  if (total == 0) return "";
  return String.format(" (%.1f%%)", 100.0 * missed / total);
}

// FSM states left to right; past states dimmed, the current one filled, plus the flight clock.
void drawStateStrip(int x, int y, int w, int h) {
  int clockW = 330;
  int n = STATE_NAMES.length;
  float bw = (w - clockW - 10) / (float)n;
  textFont(mono);
  textAlign(CENTER, CENTER);
  boolean stale = haveData && millis() - lastRxMillis >= LINK_LOST_MS;
  for (int i = 0; i < n; i++) {
    float bx = x + i * bw;
    color c = STATE_COLORS[i];
    if (i == state) {
      noStroke();
      fill(stale ? lerpColor(c, PANEL, 0.6) : c);
      rect(bx + 2, y, bw - 4, h, 6);
      fill(BG);
    } else {
      stroke(i < state ? lerpColor(c, PANEL, 0.5) : EDGE);
      fill(PANEL);
      rect(bx + 2, y, bw - 4, h, 6);
      fill(i < state ? lerpColor(c, PANEL, 0.3) : DIM);
    }
    text(STATE_NAMES[i], bx + bw / 2, y + h / 2 - 1);
  }
  noStroke();
  if (state >= STATE_NAMES.length) {
    fill(WARN);
    textAlign(LEFT, CENTER);
    text(stateName(state), x, y + h + 6);
  }

  // Flight clock and time in state, both from the logger's own uptime
  float cx = x + w - clockW;
  stroke(EDGE);
  fill(PANEL);
  rect(cx, y, clockW, h, 6);
  noStroke();
  textAlign(LEFT, CENTER);
  fill(DIM);
  text("T+", cx + 10, y + h / 2);
  textFont(monoBig);
  fill(launchUptimeMs >= 0 ? TEXT : DIM);
  text(launchUptimeMs >= 0 ? formatClock(loggerUptimeMs - launchUptimeMs) : "--:--.-", cx + 34, y + h / 2 - 2);
  textFont(mono);
  textAlign(RIGHT, CENTER);
  fill(DIM);
  text(state >= 0 ? "in state " + formatClock(loggerUptimeMs - stateSinceMs) : "", cx + clockW - 10, y + h / 2);
}

String formatClock(long ms) {
  ms = max(0, (int)ms);
  return String.format("%02d:%04.1f", ms / 60000, (ms % 60000) / 1000.0);
}

int panel(int x, int y, int w, int h, String title) {
  stroke(EDGE);
  fill(PANEL);
  rect(x, y, w, h, 6);
  noStroke();
  textFont(mono);
  textAlign(LEFT, TOP);
  fill(DIM);
  text(title, x + 12, y + 8);
  return y + 30;
}

void row(int x, int y, int w, String label, String value, color c) {
  textFont(mono);
  textAlign(LEFT, TOP);
  fill(DIM);
  text(label, x + 12, y);
  textAlign(RIGHT, TOP);
  fill(c);
  text(value, x + w - 12, y);
}

// Row for a named field: "--" in dim text when the packet doesn't carry it.
void fieldRow(int x, int y, int w, String label, String key, String fmt, color c) {
  boolean ok = haveData && has(key);
  row(x, y, w, label, ok ? String.format(fmt, v(key)) : "--", ok ? c : DIM);
}

String fmtOr(float f, String fmt) { return Float.isNaN(f) ? "--" : String.format(fmt, f); }

int drawFlightPanel(int x, int y, int w) {
  int h = 200;
  int ry = panel(x, y, w, h, "FLIGHT");
  textFont(monoBig);
  textAlign(RIGHT, TOP);
  float alt = bestAltM();
  fill(Float.isNaN(alt) ? DIM : TEXT);
  text(fmtOr(alt, "%.1f m"), x + w - 12, y + 4);
  ry += 6;
  fieldRow(x, ry, w, "Kalman altitude", "kf_alt_m", "%.1f m", ACCENT); ry += 20;
  fieldRow(x, ry, w, "Baro altitude", "baro_alt_m", "%.1f m", PURPLE); ry += 20;
  boolean gOk = haveData && fix && haveHome && !Float.isNaN(altM);
  row(x, ry, w, "GNSS above home", gOk ? String.format("%.1f m", altM - homeAltM) : "--", gOk ? TEXT : DIM); ry += 20;
  fieldRow(x, ry, w, "Vertical velocity", "kf_vel_ms", "%+.1f m/s", GOOD); ry += 20;
  fieldRow(x, ry, w, "Accel |a|", "accel_ms2", "%.1f m/s²", WARN); ry += 26;
  row(x, ry, w, "Max altitude", fmtOr(maxAltM, "%.1f m"), Float.isNaN(maxAltM) ? DIM : TEXT); ry += 20;
  row(x, ry, w, "Max velocity", fmtOr(maxVelMs, "%.1f m/s"), Float.isNaN(maxVelMs) ? DIM : TEXT); ry += 20;
  row(x, ry, w, "Max accel", Float.isNaN(maxAccelMs2) ? "--" : String.format("%.1f g", maxAccelMs2 / G), Float.isNaN(maxAccelMs2) ? DIM : TEXT);
  return y + h;
}

int drawGnssPanel(int x, int y, int w) {
  int h = 158;
  int ry = panel(x, y, w, h, "GNSS");
  if (!haveData) { row(x, ry, w, "no data", "", DIM); return y + h; }
  // The logger flags a GNSS receiver that has sent no NMEA for 3 s (unpowered or wiring).
  boolean silent = has("flags") && (((int)v("flags")) & TLM_FLAG_GNSS_SILENT) != 0;
  boolean hOk = has("hdop");
  float hdop = (float)v("hdop");
  String fixText = silent ? "NO DATA" : (fix ? "YES" : "NO") + (hOk ? String.format(" / %.1f", hdop) : " / --");
  color fixColor = silent || !fix ? BAD : (!hOk ? TEXT : (hdop <= 2 ? GOOD : (hdop <= 5 ? WARN : BAD)));
  row(x, ry, w, "Fix / HDOP", fixText, fixColor); ry += 20;
  // Before a fix the logger sends satellites in view; with a fix, satellites in use.
  row(x, ry, w, fix ? "Satellites used" : "Satellites in view", silent ? "--" : str(sats), silent ? DIM : (sats >= 6 ? TEXT : WARN)); ry += 20;
  if (fix) {
    row(x, ry, w, "Lat", String.format("%.7f", lat), TEXT); ry += 20;
    row(x, ry, w, "Lon", String.format("%.7f", lon), TEXT); ry += 20;
    row(x, ry, w, "Altitude AMSL", Float.isNaN(altM) ? "--" : String.format("%.0f m", altM), TEXT); ry += 20;
  } else if (haveLastFix) {
    row(x, ry, w, "Last lat", String.format("%.7f", fixLat), WARN); ry += 20;
    row(x, ry, w, "Last lon", String.format("%.7f", fixLon), WARN); ry += 20;
  } else {
    row(x, ry, w, "Lat", "--", DIM); ry += 20;
    row(x, ry, w, "Lon", "--", DIM); ry += 20;
  }
  if (haveHome && haveLastFix) {
    double d = distanceM(homeLat, homeLon, fixLat, fixLon);
    double b = bearingDeg(homeLat, homeLon, fixLat, fixLon);
    row(x, ry, w, "From home", String.format("%.0f m @ %03.0f°", d, b), ACCENT);
  }
  return y + h;
}

void drawLinkPanel(int x, int y, int w, int h) {
  h = max(h, 60);
  int ry = panel(x, y, w, h, "LINK");
  if (!haveData && lastLnkMillis < 0) { row(x, ry, w, "no data", "", DIM); return; }
  linkRow(x, ry, w, "RSSI", (float)v("rssi")); ry += 20;
  float snr = (float)v("snr");
  row(x, ry, w, "SNR", Float.isNaN(snr) ? "--" : String.format("%.1f dB", snr), Float.isNaN(snr) ? DIM : TEXT);
  if (!Float.isNaN(snr)) bar(x + 90, ry + 3, w - 200, 10, map(snr, -20, 12, 0, 1), snr > 0 ? GOOD : (snr > -10 ? WARN : BAD));
  ry += 20;
  boolean diversity = has("rssi_b") || (!Double.isNaN(gs("radios")) && ((int)gs("radios") & 2) != 0);
  if (diversity) { linkRow(x, ry, w, "RSSI B", (float)v("rssi_b")); ry += 20; }
  if (has("ant")) {
    int ant = (int)v("ant");
    row(x, ry, w, "Decoded by", ant == 3 ? "both radios" : (ant == 2 ? "radio B" : "radio A"), ant == 3 ? GOOD : TEXT);
    ry += 20;
  }
  row(x, ry, w, "Last seq", seq >= 0 ? "#" + seq : "--", TEXT); ry += 20;

  // Ground station's own status line ($LNK), so a silent board is told apart from a silent rocket
  if (ry + 20 > y + h) return;
  boolean lnkFresh = lastLnkMillis >= 0 && millis() - lastLnkMillis < 3000;
  String gsText = lastLnkMillis < 0 ? "no status" : (!lnkFresh ? "silent" : (gs("link") == 1 ? "link up" : "link down"));
  row(x, ry, w, "Ground station", gsText, !lnkFresh ? BAD : (gs("link") == 1 ? GOOD : WARN)); ry += 20;
  if (lastLnkMillis >= 0 && ry + 20 <= y + h) {
    row(x, ry, w, "GS rx ok/lost/bad", String.format("%.0f / %.0f / %.0f", gs("rx_ok"), gs("rx_lost"), gs("rx_bad")), DIM);
  }
}

void linkRow(int x, int y, int w, String label, float rssi) {
  boolean ok = !Float.isNaN(rssi);
  row(x, y, w, label, ok ? String.format("%.0f dBm", rssi) : "--", ok ? TEXT : DIM);
  if (ok) bar(x + 90, y + 3, w - 200, 10, map(rssi, -125, -40, 0, 1), rssi > -100 ? GOOD : (rssi > -115 ? WARN : BAD));
}

void bar(float x, float y, float w, float h, float frac, color c) {
  frac = constrain(frac, 0, 1);
  noStroke();
  fill(EDGE);
  rect(x, y, w, h, 3);
  fill(c);
  rect(x, y, w * frac, h, 3);
}

// Bar centred on zero for signed values, filling left or right.
void centreBar(float x, float y, float w, float h, float value, float range, color c) {
  noStroke();
  fill(EDGE);
  rect(x, y, w, h, 3);
  stroke(DIM);
  line(x + w / 2, y - 1, x + w / 2, y + h + 1);
  noStroke();
  if (Float.isNaN(value)) return;
  float f = constrain(value / range, -1, 1) * w / 2;
  fill(c);
  if (f >= 0) rect(x + w / 2, y, f, h);
  else rect(x + w / 2 + f, y, -f, h);
}

void gaugeRow(int x, int y, int w, String label, String key, float range, String fmt, color c) {
  boolean ok = haveData && has(key);
  float val = ok ? (float)v(key) : Float.NaN;
  textFont(mono);
  textAlign(LEFT, TOP);
  fill(DIM);
  text(label, x + 12, y);
  centreBar(x + 50, y + 4, w - 150, 9, val, range, c);
  textAlign(RIGHT, TOP);
  fill(ok ? TEXT : DIM);
  text(ok ? String.format(fmt, val) : "--", x + w - 12, y);
}

int drawSensorPanel(int x, int y, int w) {
  int h = 300;
  int ry = panel(x, y, w, h, "RAW SENSORS");
  // LSM6DSO32 +-32 g, ADXL375 +-200 g
  gaugeRow(x, ry, w, "ax", "ax", 32 * G, "%+.1f", ACCENT); ry += 20;
  gaugeRow(x, ry, w, "ay", "ay", 32 * G, "%+.1f", ACCENT); ry += 20;
  gaugeRow(x, ry, w, "az", "az", 32 * G, "%+.1f", ACCENT); ry += 20;
  textAlign(RIGHT, TOP); fill(DIM); text("m/s²", x + w - 12, ry); ry += 18;
  gaugeRow(x, ry, w, "gx", "gx", 500, "%+.0f", PURPLE); ry += 20;
  gaugeRow(x, ry, w, "gy", "gy", 500, "%+.0f", PURPLE); ry += 20;
  gaugeRow(x, ry, w, "gz", "gz", 500, "%+.0f", PURPLE); ry += 20;
  textAlign(RIGHT, TOP); fill(DIM); text("°/s", x + w - 12, ry); ry += 18;
  gaugeRow(x, ry, w, "hi-g", "high_g", 200, "%+.1f g", WARN); ry += 24;
  fieldRow(x, ry, w, "Tilt", "tilt_deg", "%.1f°", TEXT); ry += 20;
  fieldRow(x, ry, w, "Pressure", "pressure_pa", "%.0f Pa", TEXT); ry += 20;
  fieldRow(x, ry, w, "Temperature", "temp_c", "%.1f °C", TEXT);
  return y + h;
}

void drawLoggerPanel(int x, int y, int w, int h) {
  h = max(h, 60);
  int ry = panel(x, y, w, h, "LOGGER");
  row(x, ry, w, "Uptime", haveData ? formatUptime(loggerUptimeMs) : "--", haveData ? TEXT : DIM); ry += 20;
  boolean bOk = haveData && has("batt_v");
  float b = (float)v("batt_v");
  row(x, ry, w, "Battery", bOk ? String.format("%.2f V", b) : "--", !bOk ? DIM : (b >= 3.7 ? GOOD : (b >= 3.5 ? WARN : BAD))); ry += 20;
  row(x, ry, w, "Fields", haveData ? (headerFromBoard ? cur.size() + " from board" : cur.size() + " default") : "--", DIM); ry += 26;
  drawBattPlot(x + 12, ry, w - 24, y + h - ry - 10);
}

// Battery voltage since the GUI started (or since C), on the PC clock. The line runs on to
// "now" flat after the last packet, so the point where it goes quiet is visible.
void drawBattPlot(int x, int y, int w, int h) {
  if (h < 40) return;
  textFont(monoSmall);
  fill(DIM);
  textAlign(LEFT, TOP);
  text("battery (V)", x, y);
  int top = y + 16, bot = y + h - 14;
  int px = x + 36, pw = w - 36, ph = bot - top;
  long now = System.currentTimeMillis(), t0 = now - WINDOW_MS, t1 = now;
  int first = 0, n = battHist.size();
  while (first < n && battHist.timeAt(first) < t0) first++;
  if (n - first < 2) {
    textAlign(CENTER, CENTER);
    text(n == 0 ? "collecting..." : "no data in the last 10 min", px + pw / 2, top + ph / 2);
    return;
  }
  float lo = Float.MAX_VALUE, hi = -Float.MAX_VALUE;
  for (int i = first; i < n; i++) { lo = min(lo, battHist.valueAt(i)); hi = max(hi, battHist.valueAt(i)); }
  if (hi - lo < 0.1) { float mid = (hi + lo) / 2; lo = mid - 0.05; hi = mid + 0.05; }

  stroke(EDGE);
  strokeWeight(1);
  line(px, top, px, bot);
  line(px, bot, px + pw, bot);
  noStroke();
  textAlign(RIGHT, CENTER);
  text(String.format("%.2f", hi), px - 4, top);
  text(String.format("%.2f", lo), px - 4, bot);
  textAlign(LEFT, TOP);
  java.text.SimpleDateFormat hm = new java.text.SimpleDateFormat("HH:mm");
  text(hm.format(new java.util.Date(t0)), px, bot + 2);
  textAlign(RIGHT, TOP);
  text(hm.format(new java.util.Date(t1)), px + pw, bot + 2);

  float b = battHist.valueAt(n - 1);
  stroke(b >= 3.7 ? GOOD : (b >= 3.5 ? WARN : BAD));
  strokeWeight(1.5);
  noFill();
  beginShape();
  // Epoch ms (~1.7e12) loses ~2 min of resolution as a float, so map offsets from t0 instead.
  float span = (float)(t1 - t0);
  for (int i = first; i < n; i++)
    vertex(px + pw * (float)(battHist.timeAt(i) - t0) / span, map(battHist.valueAt(i), lo, hi, bot, top));
  vertex(px + pw, map(b, lo, hi, bot, top));   // held flat to now
  endShape();
  noStroke();
  strokeWeight(1);
}

String formatUptime(long ms) {
  long s = ms / 1000;
  return String.format("%02d:%02d:%02d", s / 3600, (s / 60) % 60, s % 60);
}

// Track in metres east/north of home, auto-scaled to fit, north up, over map tiles when available.
void drawTrack(int x, int y, int w, int h) {
  panel(x, y, w, h, "MAP (north up, relative to home - H reset, M tiles, T prefetch)");
  if (!haveHome || track.isEmpty()) {
    fill(DIM);
    textAlign(CENTER, CENTER);
    text("waiting for a GNSS fix", x + w / 2, y + h / 2);
    return;
  }
  float px = x + 12, py = y + 30, pw = w - 24, ph = h - 42;
  float maxR = 50;   // at least +-50 m on screen
  for (double[] p : track) {
    float[] en = toLocal(p[0], p[1]);
    maxR = max(maxR, max(abs(en[0]), abs(en[1])));
  }
  float scale = min(pw, ph) / 2 / (maxR * 1.15);
  float cx = px + pw / 2, cy = py + ph / 2;

  boolean tiles = mapTiles && drawTiles(px, py, pw, ph, cx, cy, scale);

  // Range rings
  float ring = niceStep(maxR);
  noFill();
  stroke(tiles ? color(120, 130, 145) : EDGE);
  for (float r = ring; r <= maxR * 1.15; r += ring) ellipse(cx, cy, 2 * r * scale, 2 * r * scale);
  line(cx - pw / 2, cy, cx + pw / 2, cy);
  line(cx, cy - ph / 2, cx, cy + ph / 2);
  noStroke();
  fill(DIM);
  textAlign(LEFT, BOTTOM);
  text(String.format("ring %.0f m", ring), px, py + ph);
  textAlign(CENTER, TOP);
  text("N", cx, py);
  if (tiles) {
    textAlign(RIGHT, BOTTOM);
    text("© OpenStreetMap contributors", px + pw, py + ph);
  }

  // Breadcrumbs
  stroke(ACCENT, 200);
  strokeWeight(2);
  noFill();
  beginShape();
  for (double[] p : track) {
    float[] en = toLocal(p[0], p[1]);
    vertex(cx + en[0] * scale, cy - en[1] * scale);
  }
  endShape();
  strokeWeight(1);

  // Home and current/last-known position
  noStroke();
  fill(GOOD);
  rect(cx - 4, cy - 4, 8, 8);
  float[] pos = toLocal(fixLat, fixLon);
  float mx = cx + pos[0] * scale, my = cy - pos[1] * scale;
  fill(fix ? BAD : WARN);
  ellipse(mx, my, 12, 12);
  if (!fix) {
    textAlign(LEFT, CENTER);
    text("last fix", mx + 10, my);
  }

  // Recovery readout: where to walk
  double d = distanceM(homeLat, homeLon, fixLat, fixLon);
  double b = bearingDeg(homeLat, homeLon, fixLat, fixLon);
  textFont(monoBig);
  textAlign(RIGHT, TOP);
  fill(fix ? TEXT : WARN);
  text(String.format("%.0f m  %03.0f°", d, b), px + pw, py - 4);
  textFont(mono);
}

float[] toLocal(double la, double lo) {
  double north = (la - homeLat) * 111320.0;
  double east = (lo - homeLon) * 111320.0 * Math.cos(Math.toRadians(homeLat));
  return new float[] { (float)east, (float)north };
}

double distanceM(double la1, double lo1, double la2, double lo2) {
  double R = 6371000, p1 = Math.toRadians(la1), p2 = Math.toRadians(la2);
  double dp = p2 - p1, dl = Math.toRadians(lo2 - lo1);
  double a = Math.sin(dp / 2) * Math.sin(dp / 2) + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) * Math.sin(dl / 2);
  return 2 * R * Math.asin(Math.sqrt(a));
}

double bearingDeg(double la1, double lo1, double la2, double lo2) {
  double p1 = Math.toRadians(la1), p2 = Math.toRadians(la2), dl = Math.toRadians(lo2 - lo1);
  double yy = Math.sin(dl) * Math.cos(p2);
  double xx = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
  return (Math.toDegrees(Math.atan2(yy, xx)) + 360) % 360;
}

float niceStep(float range) {
  float raw = range / 3;
  float mag = pow(10, floor(log(raw) / log(10)));
  float n = raw / mag;
  return (n < 2 ? 1 : (n < 5 ? 2 : 5)) * mag;
}

// Line chart of one or more series sharing a y axis; series without data are left out.
void drawChart(int x, int y, int w, int h, String title, FloatRing[] s, color[] c, String[] names) {
  panel(x, y, w, h, title);
  float px = x + 60, py = y + 30, pw = w - 72, ph = h - 40;
  long now = System.currentTimeMillis();
  int first = histT.firstAtOrAfter(now - WINDOW_MS);
  float lo = Float.MAX_VALUE, hi = -Float.MAX_VALUE;
  boolean any = false;
  boolean[] has = new boolean[s.length];
  for (int k = 0; k < s.length; k++) {
    int cnt = 0;
    for (int i = first; i < s[k].size(); i++) {
      float val = s[k].get(i);
      if (Float.isNaN(val)) continue;
      lo = min(lo, val); hi = max(hi, val); cnt++;
    }
    has[k] = cnt >= 2;
    any |= has[k];
  }
  if (!any) {
    fill(DIM);
    textAlign(CENTER, CENTER);
    text("no data in the last 10 min", x + w / 2, y + h / 2);
    return;
  }
  if (hi - lo < 1) { hi += 0.5; lo -= 0.5; }
  float pad = (hi - lo) * 0.1;
  lo -= pad; hi += pad;

  fill(DIM);
  textAlign(RIGHT, CENTER);
  text(String.format("%.0f", hi), px - 6, py);
  text(String.format("%.0f", lo), px - 6, py + ph);
  stroke(EDGE);
  line(px, py, px, py + ph);
  line(px, py + ph, px + pw, py + ph);
  textFont(monoSmall);
  textAlign(LEFT, TOP);
  text("-10 min", px + 2, py + ph + 1);
  textAlign(RIGHT, TOP);
  text("now", px + pw, py + ph + 1);
  textFont(mono);
  if (lo < 0 && hi > 0) {
    float zy = map(0, lo, hi, py + ph, py);
    line(px, zy, px + pw, zy);
  }

  // Legend, right-aligned in the title row
  float lx = x + w - 12;
  textAlign(RIGHT, TOP);
  for (int i = s.length - 1; i >= 0; i--) {
    if (!has[i]) continue;
    fill(c[i]);
    text(names[i], lx, y + 8);
    lx -= textWidth(names[i]) + 6;
    noStroke();
    rect(lx - 10, y + 15, 10, 3);
    lx -= 22;
  }

  for (int i = 0; i < s.length; i++) if (has[i]) plotSeries(s[i], c[i], first, now, px, py, pw, ph, lo, hi);
  noStroke();
}

// NaN samples break the line.
// x is time: now - WINDOW_MS at the left edge, now at the right. Each pixel column draws the min and
// max of its samples, so a 10 Hz spike (e.g. boost acceleration) still shows. NaN samples break the line.
void plotSeries(FloatRing s, color c, int first, long now, float px, float py, float pw, float ph, float lo, float hi) {
  stroke(c);
  strokeWeight(1.5);
  noFill();
  boolean open = false;
  int n = s.size();
  long t0 = now - WINDOW_MS;
  int col = -1;
  float cMin = 0, cMax = 0;
  long prevT = 0;
  for (int i = first; i <= n; i++) {
    float val = i < n ? s.get(i) : Float.NaN;
    long ti = i < n ? histT.get(i) : 0;
    boolean gap = i < n && i > first && ti - prevT > 2000;   // no packets for 2 s: break the line
    prevT = ti;
    int ci = i < n ? (int)((ti - t0) * (double)pw / WINDOW_MS) : -2;
    if (col >= 0 && (ci != col || Float.isNaN(val) || gap)) {   // flush the finished column
      if (!open) { beginShape(); open = true; }
      float sx = px + col;
      vertex(sx, map(cMin, lo, hi, py + ph, py));
      if (cMax != cMin) vertex(sx, map(cMax, lo, hi, py + ph, py));
      col = -1;
    }
    if (gap && open) { endShape(); open = false; }
    if (Float.isNaN(val)) {
      if (open) { endShape(); open = false; }
      continue;
    }
    if (col < 0) { col = ci; cMin = cMax = val; }
    else { cMin = min(cMin, val); cMax = max(cMax, val); }
  }
  if (open) endShape();
  strokeWeight(1);
}

void console(String s) {
  println(s);
  for (int i = 0; i < consoleLines.length - 1; i++) consoleLines[i] = consoleLines[i + 1];
  consoleLines[consoleLines.length - 1] = s;
}

void drawConsole(int x, int y, int w, int h) {
  stroke(EDGE);
  fill(PANEL);
  rect(x, y, w, h, 6);
  noStroke();
  textFont(mono);
  textAlign(LEFT, TOP);
  fill(DIM);
  for (int i = 0; i < consoleLines.length; i++) text(consoleLines[i], x + 10, y + 4 + i * 15);
  textAlign(RIGHT, TOP);
  text("P port  D demo  H home  L log  C clear  M tiles  T prefetch", x + w - 10, y + 4);
}

int pickerX() { return width / 2 - 260; }
int pickerY() { return height / 2 - 150; }

void drawPortPicker() {
  fill(0, 170);
  noStroke();
  rect(0, 0, width, height);
  int x = pickerX(), y = pickerY(), w = 520, h = 300;
  stroke(ACCENT);
  fill(PANEL);
  rect(x, y, w, h, 8);
  noStroke();
  textFont(mono);
  textAlign(LEFT, TOP);
  fill(TEXT);
  text("Select the ground station's serial port", x + 16, y + 14);
  if (ports.length == 0) {
    fill(DIM);
    text("No serial ports found. Plug in the board and press R.", x + 16, y + 50);
  }
  for (int i = 0; i < min(ports.length, 9); i++) {
    int ry = y + 46 + i * 24;
    boolean hover = pickerRowAt(mouseX, mouseY) == i;
    if (hover) { fill(EDGE); rect(x + 10, ry - 3, w - 20, 22, 4); }
    fill(likelyBoard(ports[i]) ? GOOD : TEXT);
    text((i + 1) + "  " + ports[i], x + 16, ry);
  }
  fill(DIM);
  text("Click or press 1-9.  R rescan   D demo data", x + 16, y + h - 28);
}

int pickerRowAt(int mx, int my) {
  int x = pickerX(), y = pickerY();
  if (mx < x || mx > x + 520) return -1;
  int i = (my - (y + 43)) / 24;
  if (my < y + 43 || i >= min(ports.length, 9)) return -1;
  return i;
}
