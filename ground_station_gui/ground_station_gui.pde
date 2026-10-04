// Ground station GUI (Processing 4)
// Reads the CSV the Heltec V3 ground station prints over USB serial and shows
// position, altitude, logger uptime and link quality.
//   GS,seq,fix,sats,lat,lon,alt_m,logger_uptime_ms,rssi,snr
// Any other line from the board (boot messages, RX errors) goes to the console strip.
//
// Keys: 1-9 pick a serial port   R rescan ports   P change port
//       D demo data (no hardware)  H set home to current fix
//       L toggle CSV logging       C clear track and charts

import processing.serial.*;

static final int BAUD = 115200;
static final int HISTORY = 300;               // samples kept for charts
static final int TRACK_MAX = 5000;            // track points kept
static final int LINK_WARN_MS = 2000;         // packet age turns amber
static final int LINK_LOST_MS = 5000;         // packet age turns red (matches the firmware's LINK_TIMEOUT_MS)

Serial port;
String portName = null;
String[] ports = new String[0];
boolean demo = false;
final ArrayList<String> rxQueue = new ArrayList<String>();   // filled on the serial thread, drained in draw()
String[] consoleLines = new String[4];

// Latest packet
boolean haveData = false;
int seq = -1, sats = 0;
boolean fix = false;
double lat = 0, lon = 0;
float altM = 0, rssi = 0, snr = 0;
long loggerUptimeMs = 0;
int lastRxMillis = 0;

// Session stats
int packets = 0, missed = 0, badLines = 0;
float maxAltM = Float.NaN;

// Home (reference point for the track, distance and bearing)
boolean haveHome = false;
double homeLat = 0, homeLon = 0;
float homeAltM = 0;

// Last-known-good fix, kept when the fix drops
boolean haveLastFix = false;
double fixLat = 0, fixLon = 0;

FloatRing altHist = new FloatRing(HISTORY);
FloatRing rssiHist = new FloatRing(HISTORY);
FloatRing snrHist = new FloatRing(HISTORY);
ArrayList<double[]> track = new ArrayList<double[]>();

PrintWriter csvLog = null;
String logName = "";

PFont mono, monoBig;

color BG = color(18, 20, 24), PANEL = color(30, 33, 40), EDGE = color(55, 60, 70);
color TEXT = color(225), DIM = color(140), ACCENT = color(90, 170, 255);
color GOOD = color(80, 200, 120), WARN = color(240, 180, 60), BAD = color(235, 80, 80);

void setup() {
  size(1100, 720);
  surface.setTitle("Rocket Ground Station");
  surface.setResizable(true);
  mono = createFont("Monospaced", 14);
  monoBig = createFont("Monospaced", 26);
  for (int i = 0; i < consoleLines.length; i++) consoleLines[i] = "";
  scanPorts();
  autoConnect();
}

void draw() {
  drainSerial();
  if (demo) demoTick();

  background(BG);
  drawTopBar();

  int left = 16, top = 64, colW = 330, gap = 14;
  int bottom = height - 96;
  int rightX = left + colW + gap, rightW = width - rightX - 16;

  int y = top;
  y = drawPositionPanel(left, y, colW) + gap;
  y = drawAltitudePanel(left, y, colW) + gap;
  y = drawLinkPanel(left, y, colW) + gap;
  drawLoggerPanel(left, y, colW, bottom - y);

  int trackH = (int)((bottom - top) * 0.55);
  drawTrack(rightX, top, rightW, trackH);
  int chartY = top + trackH + gap;
  int chartH = (bottom - chartY - gap) / 2;
  drawChart(rightX, chartY, rightW, chartH, "ALTITUDE (m)", altHist, null, ACCENT, 0);
  drawChart(rightX, chartY + chartH + gap, rightW, chartH, "RSSI (dBm) / SNR (dB)", rssiHist, snrHist, WARN, GOOD);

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

void handleLine(String line, int nowMs) {
  if (line.length() == 0) return;
  if (!line.startsWith("GS,")) { console(line); return; }

  String[] f = split(line, ',');
  if (f.length != 10) { badLines++; console("Bad line: " + line); return; }
  try {
    int nSeq = Integer.parseInt(f[1]);
    boolean nFix = Integer.parseInt(f[2]) != 0;
    int nSats = Integer.parseInt(f[3]);
    double nLat = Double.parseDouble(f[4]);
    double nLon = Double.parseDouble(f[5]);
    float nAlt = Float.parseFloat(f[6]);
    long nUp = Long.parseLong(f[7]);
    float nRssi = Float.parseFloat(f[8]);
    float nSnr = Float.parseFloat(f[9]);
    applyPacket(nSeq, nFix, nSats, nLat, nLon, nAlt, nUp, nRssi, nSnr, nowMs);
    logLine(line);
  } catch (NumberFormatException e) {
    badLines++;
    console("Bad line: " + line);
  }
}

void applyPacket(int nSeq, boolean nFix, int nSats, double nLat, double nLon, float nAlt,
                 long nUp, float nRssi, float nSnr, int nowMs) {
  // Count gaps in the 16-bit sequence. A logger reboot (uptime goes backwards) restarts counting.
  if (haveData && nUp >= loggerUptimeMs) {
    int gap = (nSeq - seq - 1) & 0xFFFF;
    if (gap < 1000) missed += gap;
  } else if (haveData) {
    console("Logger restarted (uptime went backwards)");
  }

  seq = nSeq; fix = nFix; sats = nSats;
  lat = nLat; lon = nLon; altM = nAlt;
  loggerUptimeMs = nUp; rssi = nRssi; snr = nSnr;
  lastRxMillis = nowMs;
  haveData = true;
  packets++;

  rssiHist.add(rssi);
  snrHist.add(snr);

  if (fix) {
    haveLastFix = true;
    fixLat = lat; fixLon = lon;
    if (!haveHome) setHome();
    altHist.add(altM);
    if (Float.isNaN(maxAltM) || altM > maxAltM) maxAltM = altM;
    track.add(new double[] { lat, lon });
    if (track.size() > TRACK_MAX) track.remove(0);
  }
}

void setHome() {
  if (!haveLastFix) return;
  haveHome = true;
  homeLat = fixLat; homeLon = fixLon; homeAltM = altM;
  console(String.format("Home set to %.6f, %.6f", homeLat, homeLon));
}

// ---------------------------------------------------------------- CSV log

void toggleLog() {
  if (csvLog != null) {
    csvLog.flush(); csvLog.close(); csvLog = null;
    console("Logging stopped: " + logName);
    return;
  }
  logName = String.format("logs/gs_%04d%02d%02d_%02d%02d%02d.csv", year(), month(), day(), hour(), minute(), second());
  csvLog = createWriter(logName);
  csvLog.println("pc_time_ms,tag,seq,fix,sats,lat,lon,alt_m,logger_uptime_ms,rssi,snr");
  console("Logging to " + sketchPath(logName));
}

void logLine(String line) {
  if (csvLog == null) return;
  csvLog.println(System.currentTimeMillis() + "," + line);
  csvLog.flush();
}

void exit() {
  if (csvLog != null) { csvLog.flush(); csvLog.close(); }
  closePort();
  super.exit();
}

// ---------------------------------------------------------------- demo data

float demoT = 0;
int demoSeq = 0, demoNext = 0;

// Fake a 2 Hz stream: pad wait, boost, coast, descent under chute with drift.
void demoTick() {
  if (millis() < demoNext) return;
  demoNext = millis() + 500;
  demoT += 0.5;
  float t = demoT % 110;
  float alt;   // 10 s on the pad, 3 s burn, coast, 20 m/s under chute
  if (t < 10) alt = 0;
  else if (t < 13) alt = 0.5 * 50 * sq(t - 10);
  else { float c = t - 13; alt = 225 + 150 * c - 0.5 * 9.81 * c * c; }
  float tApogee = 13 + 150 / 9.81;
  if (t > tApogee) alt = max(0, 225 + 0.5 * 150 * 150 / 9.81 - 20 * (t - tApogee));
  float drift = max(0, t - tApogee) * 4;
  double la = 52.0 + (drift * 0.6 + random(-1, 1)) / 111320.0;
  double lo = -1.0 + (drift + random(-1, 1)) / (111320.0 * cos(radians(52)));
  boolean dropped = random(1) < 0.05;
  demoSeq = (demoSeq + 1) & 0xFFFF;
  if (dropped) return;
  float r = -60 - alt / 30 + random(-3, 3);
  String line = String.format("GS,%d,%d,%d,%.7f,%.7f,%.1f,%d,%.1f,%.1f",
    demoSeq, 1, 9, la, lo, 120 + alt, (long)(demoT * 1000), r, 10 - alt / 150 + random(-1, 1));
  handleLine(line, millis());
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
    closePort(); demo = true; console("Demo data on");
  } else if (k == 'h') {
    setHome();
  } else if (k == 'l') {
    toggleLog();
  } else if (k == 'c') {
    track.clear(); altHist.clear(); rssiHist.clear(); snrHist.clear();
    maxAltM = Float.NaN;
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
    fill(age < LINK_WARN_MS ? GOOD : (age < LINK_LOST_MS ? WARN : BAD));
    textFont(monoBig);
    text(String.format("%.1f s", age / 1000.0), width - 16, 22);
    textFont(mono);
    text(age < LINK_LOST_MS ? "since last packet" : "LINK LOST", width - 140, 24);
  }
}

String lossText() {
  int total = packets + missed;
  if (total == 0) return "";
  return String.format(" (%.1f%%)", 100.0 * missed / total);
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

int drawPositionPanel(int x, int y, int w) {
  int h = 150;
  int ry = panel(x, y, w, h, "POSITION");
  if (!haveData) { row(x, ry, w, "no data", "", DIM); return y + h; }
  row(x, ry, w, "GNSS fix", fix ? "YES" : "NO", fix ? GOOD : BAD); ry += 20;
  row(x, ry, w, "Satellites", str(sats), sats >= 6 ? TEXT : WARN); ry += 20;
  if (fix) {
    row(x, ry, w, "Lat", String.format("%.7f", lat), TEXT); ry += 20;
    row(x, ry, w, "Lon", String.format("%.7f", lon), TEXT); ry += 20;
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

int drawAltitudePanel(int x, int y, int w) {
  int h = 110;
  int ry = panel(x, y, w, h, "ALTITUDE (GNSS)");
  boolean valid = haveData && fix;
  row(x, ry, w, "MSL", valid ? String.format("%.1f m", altM) : "--", valid ? TEXT : DIM); ry += 20;
  row(x, ry, w, "Above home", valid && haveHome ? String.format("%.1f m", altM - homeAltM) : "--", valid ? ACCENT : DIM); ry += 20;
  boolean haveMax = !Float.isNaN(maxAltM);
  row(x, ry, w, "Max above home", haveMax && haveHome ? String.format("%.1f m", maxAltM - homeAltM) : "--", haveMax ? TEXT : DIM);
  return y + h;
}

int drawLinkPanel(int x, int y, int w) {
  int h = 120;
  int ry = panel(x, y, w, h, "LINK");
  if (!haveData) { row(x, ry, w, "no data", "", DIM); return y + h; }
  row(x, ry, w, "RSSI", String.format("%.0f dBm", rssi), TEXT);
  bar(x + 110, ry + 3, w - 230, 10, map(rssi, -125, -40, 0, 1), rssi > -100 ? GOOD : (rssi > -115 ? WARN : BAD));
  ry += 22;
  row(x, ry, w, "SNR", String.format("%.1f dB", snr), TEXT);
  bar(x + 110, ry + 3, w - 230, 10, map(snr, -20, 12, 0, 1), snr > 0 ? GOOD : (snr > -10 ? WARN : BAD));
  ry += 22;
  row(x, ry, w, "Last seq", "#" + seq, TEXT); ry += 20;
  return y + h;
}

void bar(float x, float y, float w, float h, float frac, color c) {
  frac = constrain(frac, 0, 1);
  noStroke();
  fill(EDGE);
  rect(x, y, w, h, 3);
  fill(c);
  rect(x, y, w * frac, h, 3);
}

void drawLoggerPanel(int x, int y, int w, int h) {
  h = max(h, 60);
  int ry = panel(x, y, w, h, "LOGGER");
  row(x, ry, w, "Uptime", haveData ? formatUptime(loggerUptimeMs) : "--", haveData ? TEXT : DIM);
}

String formatUptime(long ms) {
  long s = ms / 1000;
  return String.format("%02d:%02d:%02d", s / 3600, (s / 60) % 60, s % 60);
}

// Track in metres east/north of home, auto-scaled to fit, north up.
void drawTrack(int x, int y, int w, int h) {
  panel(x, y, w, h, "TRACK (north up, relative to home - H to reset)");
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

  // Range rings
  float ring = niceStep(maxR);
  noFill();
  stroke(EDGE);
  for (float r = ring; r <= maxR * 1.15; r += ring) ellipse(cx, cy, 2 * r * scale, 2 * r * scale);
  line(cx - pw / 2, cy, cx + pw / 2, cy);
  line(cx, cy - ph / 2, cx, cy + ph / 2);
  noStroke();
  fill(DIM);
  textAlign(LEFT, BOTTOM);
  text(String.format("ring %.0f m", ring), px, py + ph);
  textAlign(CENTER, TOP);
  text("N", cx, py);

  // Breadcrumbs
  stroke(ACCENT, 160);
  strokeWeight(2);
  noFill();
  beginShape();
  for (double[] p : track) {
    float[] en = toLocal(p[0], p[1]);
    vertex(cx + en[0] * scale, cy - en[1] * scale);
  }
  endShape();
  strokeWeight(1);

  // Home and current/last position
  noStroke();
  fill(GOOD);
  rect(cx - 4, cy - 4, 8, 8);
  float[] cur = toLocal(fixLat, fixLon);
  fill(fix ? BAD : WARN);
  ellipse(cx + cur[0] * scale, cy - cur[1] * scale, 12, 12);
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

void drawChart(int x, int y, int w, int h, String title, FloatRing a, FloatRing b, color ca, color cb) {
  panel(x, y, w, h, title);
  float px = x + 60, py = y + 30, pw = w - 72, ph = h - 40;
  if (a.size() < 2) {
    fill(DIM);
    textAlign(CENTER, CENTER);
    text("no data", x + w / 2, y + h / 2);
    return;
  }
  float lo = a.min(), hi = a.max();
  if (b != null && b.size() > 0) { lo = min(lo, b.min()); hi = max(hi, b.max()); }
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

  plotSeries(a, ca, px, py, pw, ph, lo, hi);
  if (b != null) plotSeries(b, cb, px, py, pw, ph, lo, hi);
  noStroke();
}

void plotSeries(FloatRing s, color c, float px, float py, float pw, float ph, float lo, float hi) {
  stroke(c);
  strokeWeight(1.5);
  noFill();
  beginShape();
  int n = s.size();
  for (int i = 0; i < n; i++) {
    float sx = px + pw * i / (float)(HISTORY - 1);
    vertex(sx, map(s.get(i), lo, hi, py + ph, py));
  }
  endShape();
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
  text("P port  D demo  H home  L log  C clear", x + w - 10, y + 4);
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

// Fixed-size ring buffer for chart history.
class FloatRing {
  float[] v;
  int start = 0, n = 0;
  FloatRing(int cap) { v = new float[cap]; }
  void add(float x) {
    if (n < v.length) v[(start + n++) % v.length] = x;
    else { v[start] = x; start = (start + 1) % v.length; }
  }
  float get(int i) { return v[(start + i) % v.length]; }
  int size() { return n; }
  void clear() { start = 0; n = 0; }
  float min() { float m = Float.MAX_VALUE; for (int i = 0; i < n; i++) m = Math.min(m, get(i)); return m; }
  float max() { float m = -Float.MAX_VALUE; for (int i = 0; i < n; i++) m = Math.max(m, get(i)); return m; }
}
