// Demo data: a simulated flight at 10 Hz, sent through the same parser as real serial lines
// ($HDR every 5 s, $LNK every second, CRC-framed $TLM lines, ~5% of packets dropped).
// The $TLM fields are what the logger's packet is expected to carry once it grows.
//   calibration 4 s, pad 8 s, 3 s burn at ~5 g, coast to apogee, drogue at 20 m/s,
//   main below 150 m at 6 m/s, touchdown, then the flight repeats.

static final String[] DEMO_FIELDS = {
  "ant", "rssi", "snr", "rssi_b", "snr_b", "seq", "fix", "sats", "hdop", "lat", "lon", "gnss_alt_m", "uptime_ms",
  "state", "baro_alt_m", "kf_alt_m", "kf_vel_ms", "accel_ms2", "ax", "ay", "az", "gx", "gy", "gz",
  "high_g", "pressure_pa", "temp_c", "batt_v"
};

float demoT = 0;
int demoSeq = 0, demoNext = 0, demoHeaderNext = 0, demoLnkNext = 0, demoRxOk = 0, demoLost = 0;
float demoBatt = 4.15;
float demoKfAlt = 0, demoKfVel = 0;

static final float D_BURN = 3, D_ACC = 50, D_PAD_END = 12;
static final float D_DROGUE = 20, D_MAIN = 6, D_MAIN_ALT = 150;

void demoStart() {
  demoT = 0; demoSeq = 0; demoNext = 0; demoHeaderNext = 0; demoLnkNext = 0; demoRxOk = 0; demoLost = 0;
  handleLine(frame("MSG,Ground station starting (demo)"), millis());
  demoKfAlt = 0; demoKfVel = 0;
}

void demoTick() {
  if (millis() < demoNext) return;
  demoNext = millis() + 100;
  if (millis() >= demoHeaderNext) {
    demoHeaderNext = millis() + 5000;
    handleLine(frame("HDR,TLM," + join(DEMO_FIELDS, ",")), millis());
  }
  if (millis() >= demoLnkNext) {
    demoLnkNext = millis() + 1000;
    handleLine(frame("LNK," + millis() + ",1," + demoRxOk + "," + demoLost + ",0," + demoRxOk / 10 + ",3"), millis());
  }
  demoT += 0.1;

  // Truth model
  float vBurn = D_ACC * D_BURN, hBurn = 0.5 * D_ACC * D_BURN * D_BURN;
  float tCoast = vBurn / 9.81, hApogee = hBurn + vBurn * vBurn / (2 * 9.81);
  float tApogee = D_PAD_END + D_BURN + tCoast;
  float tMain = tApogee + (hApogee - D_MAIN_ALT) / D_DROGUE;
  float tLand = tMain + D_MAIN_ALT / D_MAIN;
  float t = demoT % (tLand + 15);

  float alt, vel, acc;
  int st;
  if (t < 4) { st = 0; alt = 0; vel = 0; acc = 0; }
  else if (t < D_PAD_END) { st = 1; alt = 0; vel = 0; acc = 0; }
  else if (t < D_PAD_END + D_BURN) { float b = t - D_PAD_END; st = 2; acc = D_ACC; vel = D_ACC * b; alt = 0.5 * D_ACC * b * b; }
  else if (t < tApogee) { float c = t - D_PAD_END - D_BURN; st = 3; acc = -9.81; vel = vBurn - 9.81 * c; alt = hBurn + vBurn * c - 0.5 * 9.81 * c * c; }
  else if (t < tMain) { st = t < tApogee + 1 ? 4 : 5; vel = -D_DROGUE; acc = 0; alt = hApogee - D_DROGUE * (t - tApogee); }
  else if (t < tLand) { st = 6; vel = -D_MAIN; acc = 0; alt = D_MAIN_ALT - D_MAIN * (t - tMain); }
  else { st = 7; vel = 0; acc = 0; alt = 0; }
  if (t < 0.15) { demoKfAlt = 0; demoKfVel = 0; }

  // Sensors and a crude filter
  float baro = alt + randomGaussian() * (st == 2 || st == 3 ? 3 : 0.6);
  demoKfVel += (vel - demoKfVel) * 0.5;
  demoKfAlt += (alt - demoKfAlt) * 0.5 + randomGaussian() * 0.15;
  float drift = max(0, t - tApogee) * 4;
  double la = 52.0 + (drift * 0.6 + random(-1, 1)) / 111320.0;
  double lo = -1.0 + (drift + random(-1, 1)) / (111320.0 * Math.cos(Math.toRadians(52)));
  float shake = st == 2 ? 6 : (st == 3 ? 2 : 0.15);
  float az = (st == 2 ? acc + 9.81 : (st == 3 ? 0 : 9.81)) + randomGaussian() * shake;
  float ax = randomGaussian() * shake, ay = randomGaussian() * shake;
  float gx = randomGaussian() * (st >= 2 && st <= 6 ? 40 : 0.5), gy = randomGaussian() * (st >= 2 && st <= 6 ? 40 : 0.5);
  float gz = (st == 2 || st == 3 ? 180 : 0) + randomGaussian() * 2;
  float pressure = 101325 * pow(1 - 0.0000225577 * (120 + baro), 5.25588);
  demoBatt = max(3.5, demoBatt - 0.00005);
  float r = -60 - alt / 30 + random(-3, 3);
  float snr = 10 - alt / 150 + random(-1, 1);
  boolean fixOk = st >= 1;

  demoSeq = (demoSeq + 1) & 0xFFFF;
  if (random(1) < 0.05) { demoLost++; return; }   // lost packet
  demoRxOk++;
  int ant = random(1) < 0.15 ? 1 : (random(1) < 0.2 ? 2 : 3);
  float rb = r - 4 + random(-3, 3);

  String[] vals = {
    str(ant), String.format("%.1f", ant == 1 ? r : (ant == 2 ? rb : max(r, rb))), String.format("%.1f", snr),
    (ant & 2) != 0 ? String.format("%.1f", rb) : "", (ant & 2) != 0 ? String.format("%.1f", snr - 1) : "",
    str(demoSeq), fixOk ? "1" : "0", str(fixOk ? 9 : 3), fixOk ? String.format("%.2f", 1.1 + random(0.3)) : "",
    fixOk ? String.format("%.7f", la) : "", fixOk ? String.format("%.7f", lo) : "",
    fixOk ? String.format("%.1f", 120 + alt + randomGaussian() * 2) : "", str((long)(demoT * 1000)),
    str(st), String.format("%.1f", baro), String.format("%.1f", demoKfAlt), String.format("%.2f", demoKfVel), String.format("%.2f", acc),
    String.format("%.2f", ax), String.format("%.2f", ay), String.format("%.2f", az),
    String.format("%.1f", gx), String.format("%.1f", gy), String.format("%.1f", gz),
    String.format("%.2f", (st == 2 ? acc / 9.81 + 1 : 1) + randomGaussian() * 0.2),
    String.format("%.0f", pressure), String.format("%.1f", 18 - baro / 150), String.format("%.2f", demoBatt)
  };
  handleLine(frame("TLM," + join(vals, ",")), millis());
}
