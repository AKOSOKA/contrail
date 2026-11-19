// Serial line parsing and the latest-telemetry data model.
//
// The ground station's line format is ground_station/SERIAL_PROTOCOL.md:
//   $TYPE,field,field,...*CCCC   CCCC = CRC16-CCITT (0x1021, init 0xFFFF) of the bytes between $ and *
//   $HDR,TLM,<names>   field names of the $TLM lines that follow (boot and every 5 s)
//   $TLM,<values>      one telemetry packet, mapped to names by the latest $HDR
//   $LNK,<values>      ground station status, once a second
//   $MSG,<text>        boot/diagnostic text, shown in the console strip
// Lines with a bad CRC are dropped and counted. Text before the '$' (bootloader noise) is skipped.
// The original v1 line, GS,seq,fix,sats,lat,lon,alt_m,logger_uptime_ms,rssi,snr, is still accepted.
// Empty values mean "not available" and show as "--".
//
// Field names the GUI displays (others are kept for the CSV log only):
//   ant rssi snr rssi_b snr_b seq fix sats hdop lat lon gnss_alt_m uptime_ms state tilt_deg
//   baro_alt_m kf_alt_m kf_vel_ms accel_ms2 (|a|) ax ay az (m/s^2) gx gy gz (deg/s) high_g (g)
//   pressure_pa temp_c batt_v

// Used for $TLM lines that arrive before the first $HDR (SERIAL_PROTOCOL.md as of v1 packets).
static final String[] DEFAULT_TLM_FIELDS = {
  "ant", "rssi", "snr", "rssi_b", "snr_b", "seq", "fix", "sats", "lat", "lon", "gnss_alt_m", "uptime_ms"
};
static final String[] LNK_FIELDS = { "gs_uptime_ms", "link", "rx_ok", "rx_lost", "rx_bad", "acks_tx", "radios" };
static final String[] LEGACY_FIELDS = {
  "seq", "fix", "sats", "lat", "lon", "gnss_alt_m", "uptime_ms", "rssi", "snr"
};

// FSM states, in the order of the logger's enum (RocketLoggerV2.md section 3.1)
static final String[] STATE_NAMES = {
  "CALIBRATION", "READY", "BOOST", "COAST", "APOGEE", "DROGUE", "MAIN", "TOUCHDOWN"
};
static final int ST_READY = 1, ST_BOOST = 2;

String[] fields = DEFAULT_TLM_FIELDS;
boolean headerFromBoard = false;
boolean warnedNoHeader = false;

// Latest packet: field name -> value (NaN when missing)
HashMap<String, Double> cur = new HashMap<String, Double>();
// Latest $LNK status from the ground station itself
HashMap<String, Double> gsStatus = new HashMap<String, Double>();
int lastLnkMillis = -1;

double v(String k) {
  Double d = cur.get(k);
  return d == null ? Double.NaN : d;
}

boolean has(String k) { return !Double.isNaN(v(k)); }

double gs(String k) {
  Double d = gsStatus.get(k);
  return d == null ? Double.NaN : d;
}

int crc16(String s) {
  int crc = 0xFFFF;
  for (int i = 0; i < s.length(); i++) {
    crc ^= (s.charAt(i) & 0xFF) << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) != 0 ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
  }
  return crc;
}

// "$" + body + "*CCCC", as the ground station sends it (used by demo mode).
String frame(String body) {
  return "$" + body + "*" + hex(crc16(body), 4);
}

// Returns the text between '$' and '*', or null if the CRC is wrong or the frame is malformed.
String unframe(String line) {
  int dollar = line.lastIndexOf('$');
  int star = line.lastIndexOf('*');
  if (dollar < 0 || star < dollar || star + 5 != line.length()) return null;
  String body = line.substring(dollar + 1, star);
  try {
    return Integer.parseInt(line.substring(star + 1), 16) == crc16(body) ? body : null;
  } catch (NumberFormatException e) {
    return null;
  }
}

double parseValue(String s) {
  s = s.trim();
  if (s.length() == 0 || s.equalsIgnoreCase("nan")) return Double.NaN;
  return Double.parseDouble(s);
}

HashMap<String, Double> toMap(String[] names, String[] vals) {
  HashMap<String, Double> p = new HashMap<String, Double>();
  for (int i = 0; i < names.length; i++) p.put(names[i], parseValue(vals[i]));
  return p;
}

void handleLine(String line, int nowMs) {
  if (line.length() == 0) return;
  if (line.startsWith("GS,")) { handleValues(LEGACY_FIELDS, subset(split(line, ','), 1), line, nowMs); return; }
  if (line.indexOf('$') < 0) { console(line); return; }   // not a frame, e.g. ROM bootloader text

  String body = unframe(line);
  if (body == null) { badLines++; console("Bad CRC: " + line); return; }
  int comma = body.indexOf(',');
  String type = comma < 0 ? body : body.substring(0, comma);
  String rest = comma < 0 ? "" : body.substring(comma + 1);

  if (type.equals("MSG")) {
    console("GS: " + rest);
  } else if (type.equals("HDR")) {
    String[] h = split(rest, ',');
    if (h.length < 2 || !h[0].equals("TLM")) return;
    h = subset(h, 1);
    for (int i = 0; i < h.length; i++) h[i] = h[i].trim();
    if (!headerFromBoard || !join(h, ",").equals(join(fields, ","))) console("TLM fields from board: " + join(h, " "));
    fields = h;
    headerFromBoard = true;
    warnedNoHeader = false;
  } else if (type.equals("TLM")) {
    // Extra trailing values (a logger packet newer than the last $HDR) are ignored until the
    // next $HDR names them.
    String[] vals = split(rest, ',');
    if (vals.length > fields.length) {
      if (!warnedNoHeader) console("TLM has " + (vals.length - fields.length) + " unnamed extra fields, waiting for $HDR");
      warnedNoHeader = true;
      vals = subset(vals, 0, fields.length);
    }
    handleValues(fields, vals, line, nowMs);
  } else if (type.equals("LNK")) {
    String[] vals = split(rest, ',');
    if (vals.length != LNK_FIELDS.length) { badLines++; console("Bad LNK line: " + line); return; }
    try {
      gsStatus = toMap(LNK_FIELDS, vals);
      lastLnkMillis = nowMs;
    } catch (NumberFormatException e) {
      badLines++;
      console("Bad LNK line: " + line);
    }
  }
}

void handleValues(String[] names, String[] vals, String line, int nowMs) {
  if (vals.length != names.length) {
    badLines++;
    console("Bad line (" + vals.length + " values, expected " + names.length + "): " + line);
    return;
  }
  HashMap<String, Double> p;
  try {
    p = toMap(names, vals);
  } catch (NumberFormatException e) {
    badLines++;
    console("Bad line: " + line);
    return;
  }
  applyPacket(p, nowMs);
  logRow(names, vals);
}

// ---------------------------------------------------------------- latest values + history

boolean haveData = false;
int lastRxMillis = 0;
long lastRxEpochMs = 0;   // PC wall clock of the last packet

// "17:48:01" today, "19 Nov 17:48:01" on an earlier day
String lastHeardText() {
  if (lastRxEpochMs == 0) return "--";
  java.util.Calendar then = java.util.Calendar.getInstance(), now = java.util.Calendar.getInstance();
  then.setTimeInMillis(lastRxEpochMs);
  boolean sameDay = then.get(java.util.Calendar.YEAR) == now.get(java.util.Calendar.YEAR)
    && then.get(java.util.Calendar.DAY_OF_YEAR) == now.get(java.util.Calendar.DAY_OF_YEAR);
  return new java.text.SimpleDateFormat(sameDay ? "HH:mm:ss" : "d MMM HH:mm:ss").format(new java.util.Date(lastRxEpochMs));
}
int packets = 0, missed = 0, badLines = 0;

// Convenience copies of the most used fields
int seq = -1, sats = 0, state = -1;
boolean fix = false;
double lat = 0, lon = 0;
float altM = 0;   // GNSS altitude AMSL as sent (whole metres); charts use altM - homeAltM
final int TLM_FLAG_GNSS_SILENT = 0x80;   // packet.h: GNSS receiver sent no NMEA for 3 s
long loggerUptimeMs = 0;

// Flight bookkeeping (logger uptime based, so it is immune to radio gaps)
long stateSinceMs = 0;
long launchUptimeMs = -1;
float maxAltM = Float.NaN, maxVelMs = Float.NaN, maxAccelMs2 = Float.NaN;

// Home (reference point for the track, distance and bearing)
boolean haveHome = false;
double homeLat = 0, homeLon = 0;
float homeAltM = 0;

// Last-known-good fix, kept when the fix drops
boolean haveLastFix = false;
double fixLat = 0, fixLon = 0;

LongRing histT = new LongRing(HISTORY);   // PC time of each chart sample, same index as the FloatRings
FloatRing altKfHist = new FloatRing(HISTORY);
FloatRing altBaroHist = new FloatRing(HISTORY);
FloatRing altGnssHist = new FloatRing(HISTORY);
FloatRing velHist = new FloatRing(HISTORY);
FloatRing accelHist = new FloatRing(HISTORY);
FloatRing rssiHist = new FloatRing(HISTORY);
FloatRing snrHist = new FloatRing(HISTORY);
FloatRing rssiBHist = new FloatRing(HISTORY);
ArrayList<double[]> track = new ArrayList<double[]>();

void applyPacket(HashMap<String, Double> p, int nowMs) {
  HashMap<String, Double> prev = cur;
  cur = p;

  long nUp = has("uptime_ms") ? (long)v("uptime_ms") : loggerUptimeMs;
  int nSeq = has("seq") ? (int)v("seq") : seq;

  // Count gaps in the 16-bit sequence. A logger reboot (uptime goes backwards) restarts counting.
  if (haveData && nUp >= loggerUptimeMs) {
    int gap = (nSeq - seq - 1) & 0xFFFF;
    if (gap < 1000) missed += gap;
  } else if (haveData) {
    console("Logger restarted (uptime went backwards)");
    launchUptimeMs = -1;
  }

  seq = nSeq;
  loggerUptimeMs = nUp;
  fix = has("fix") && v("fix") != 0;
  sats = has("sats") ? (int)v("sats") : 0;
  if (has("lat") && has("lon")) { lat = v("lat"); lon = v("lon"); }
  altM = has("gnss_alt_m") ? (float)v("gnss_alt_m") : Float.NaN;
  lastRxMillis = nowMs;
  lastRxEpochMs = System.currentTimeMillis();
  haveData = true;
  packets++;

  // FSM state changes
  int nState = has("state") ? (int)v("state") : -1;
  if (nState != state) {
    if (state >= 0 && nState >= 0) console("State " + stateName(state) + " -> " + stateName(nState) + "  (logger t=" + formatUptime(nUp) + ")");
    stateSinceMs = nUp;
    if (nState == ST_BOOST) {   // peaks from pad handling (knocks register on the 800 Hz high-g sensor) don't count
      launchUptimeMs = nUp;
      resetPeaks();
    }
    if (nState >= 0 && nState <= ST_READY) launchUptimeMs = -1;
    state = nState;
  }

  if (fix) {
    haveLastFix = true;
    fixLat = lat; fixLon = lon;
    if (!haveHome) setHome();
    track.add(new double[] { lat, lon });
    if (track.size() > TRACK_MAX) track.remove(0);
  }

  if (has("batt_v")) battHist.add(System.currentTimeMillis(), (float)v("batt_v"));
  histT.add(System.currentTimeMillis());
  altKfHist.add((float)v("kf_alt_m"));
  altBaroHist.add((float)v("baro_alt_m"));
  altGnssHist.add(fix && haveHome ? altM - homeAltM : Float.NaN);
  velHist.add((float)v("kf_vel_ms"));
  accelHist.add((float)v("accel_ms2"));
  rssiHist.add((float)v("rssi"));
  snrHist.add((float)v("snr"));
  rssiBHist.add((float)v("rssi_b"));

  float alt = bestAltM();
  if (!Float.isNaN(alt) && (Float.isNaN(maxAltM) || alt > maxAltM)) maxAltM = alt;
  if (has("kf_vel_ms") && (Float.isNaN(maxVelMs) || v("kf_vel_ms") > maxVelMs)) maxVelMs = (float)v("kf_vel_ms");
  float acc = Float.NaN;
  if (has("accel_ms2")) acc = abs((float)v("accel_ms2"));
  if (has("high_g")) acc = Float.isNaN(acc) ? abs((float)v("high_g")) * 9.81 : max(acc, abs((float)v("high_g")) * 9.81);
  if (!Float.isNaN(acc) && (Float.isNaN(maxAccelMs2) || acc > maxAccelMs2)) maxAccelMs2 = acc;
}

// Height above the pad: Kalman estimate, else baro, else GNSS relative to home.
float bestAltM() {
  if (has("kf_alt_m")) return (float)v("kf_alt_m");
  if (has("baro_alt_m")) return (float)v("baro_alt_m");
  if (fix && haveHome && !Float.isNaN(altM)) return altM - homeAltM;
  return Float.NaN;
}

String stateName(int s) {
  if (s >= 0 && s < STATE_NAMES.length) return STATE_NAMES[s];
  return s < 0 ? "--" : "STATE " + s;
}

void setHome() {
  if (!haveLastFix) return;
  haveHome = true;
  homeLat = fixLat; homeLon = fixLon; homeAltM = Float.isNaN(altM) ? 0 : altM;
  console(String.format("Home set to %.6f, %.6f", homeLat, homeLon));
}

void clearHistory() {
  track.clear();
  histT.clear();
  altKfHist.clear(); altBaroHist.clear(); altGnssHist.clear();
  battHist.clear();
  velHist.clear(); accelHist.clear();
  rssiHist.clear(); snrHist.clear(); rssiBHist.clear();
  resetPeaks();
}

void resetPeaks() {
  maxAltM = Float.NaN; maxVelMs = Float.NaN; maxAccelMs2 = Float.NaN;
}

// ---------------------------------------------------------------- CSV log

PrintWriter csvLog = null;
String logName = "";
String logHeader = "";

void toggleLog() {
  if (csvLog != null) {
    csvLog.flush(); csvLog.close(); csvLog = null;
    console("Logging stopped: " + logName);
    return;
  }
  logName = String.format("logs/gs_%04d%02d%02d_%02d%02d%02d.csv", year(), month(), day(), hour(), minute(), second());
  csvLog = createWriter(logName);
  logHeader = "";
  console("Logging to " + sketchPath(logName));
}

// One row per packet with the PC's clock in front. A new header row is written whenever the
// field list changes (first packet, or the board sends a different H line).
void logRow(String[] names, String[] vals) {
  if (csvLog == null) return;
  String header = "pc_time_ms," + join(names, ",");
  if (!header.equals(logHeader)) { csvLog.println(header); logHeader = header; }
  csvLog.println(System.currentTimeMillis() + "," + join(vals, ","));
  csvLog.flush();
}

// Fixed-size ring buffer for chart history. NaN marks a missing sample.
// Battery voltage over the whole session, however long. Packets are averaged into buckets
// (5 s to start); when the buffer fills, neighbouring buckets are merged and the bucket
// length doubles, so an overnight run still fits in a few hundred points.
BattHistory battHist = new BattHistory();

class BattHistory {
  static final int CAP = 512;
  long[] t = new long[CAP];   // bucket start, PC epoch ms
  float[] v = new float[CAP]; // mean voltage in the bucket
  int n = 0;
  long stepMs = 5000;
  long curStart = -1;
  double curSum = 0;
  int curN = 0;

  void add(long nowMs, float x) {
    if (Float.isNaN(x) || x <= 0) return;
    if (curStart < 0) curStart = nowMs;
    if (nowMs - curStart >= stepMs && curN > 0) {   // close the current bucket
      if (n == CAP) compact();
      t[n] = curStart; v[n] = (float)(curSum / curN); n++;
      curStart = nowMs; curSum = 0; curN = 0;
    }
    curSum += x; curN++;
  }
  void compact() {
    int m = 0;
    for (int i = 0; i + 1 < n; i += 2) { t[m] = t[i]; v[m] = (v[i] + v[i + 1]) / 2; m++; }
    if (n % 2 == 1) { t[m] = t[n - 1]; v[m] = v[n - 1]; m++; }
    n = m;
    stepMs *= 2;
  }
  // points including the bucket still filling
  int size() { return n + (curN > 0 ? 1 : 0); }
  long timeAt(int i) { return i < n ? t[i] : curStart; }
  float valueAt(int i) { return i < n ? v[i] : (float)(curSum / curN); }
  void clear() { n = 0; stepMs = 5000; curStart = -1; curSum = 0; curN = 0; }
}

class LongRing {
  long[] v;
  int start = 0, n = 0;
  LongRing(int cap) { v = new long[cap]; }
  void add(long x) {
    if (n < v.length) v[(start + n++) % v.length] = x;
    else { v[start] = x; start = (start + 1) % v.length; }
  }
  long get(int i) { return v[(start + i) % v.length]; }
  int size() { return n; }
  void clear() { start = 0; n = 0; }
  // index of the first sample at or after t (values are in time order)
  int firstAtOrAfter(long t) {
    int a = 0, b = n;
    while (a < b) { int m = (a + b) >>> 1; if (get(m) < t) a = m + 1; else b = m; }
    return a;
  }
}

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
  int valid() { int c = 0; for (int i = 0; i < n; i++) if (!Float.isNaN(get(i))) c++; return c; }
  float min() { float m = Float.MAX_VALUE; for (int i = 0; i < n; i++) if (!Float.isNaN(get(i))) m = Math.min(m, get(i)); return m; }
  float max() { float m = -Float.MAX_VALUE; for (int i = 0; i < n; i++) if (!Float.isNaN(get(i))) m = Math.max(m, get(i)); return m; }
}
