// Ground station GUI (Processing)
// Placeholder: opens a window. Next steps: serial parser, map view, gauges, link-quality chart.
// The Heltec V3 ground station prints CSV lines over USB serial:
//   GS,seq,fix,sats,lat,lon,alt_m,logger_uptime_ms,rssi,snr

void setup() {
  size(1000, 700);
  surface.setTitle("Rocket Ground Station");
}

void draw() {
  background(20);
  fill(230);
  textAlign(CENTER, CENTER);
  textSize(28);
  text("Rocket Ground Station", width / 2, height / 2);
}
