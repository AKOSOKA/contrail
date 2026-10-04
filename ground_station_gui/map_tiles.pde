// OpenStreetMap tiles under the track view.
// Tiles are downloaded one at a time in the background and cached in tiles/z/x/y.png next to the
// sketch, so a field with no internet still shows any area viewed (or prefetched with T) earlier.
// With no tiles the track view falls back to the plain range-ring plot. M turns tiles on/off.

import java.util.concurrent.*;
import java.util.Set;
import java.net.HttpURLConnection;
import java.net.URL;
import java.io.File;
import java.io.InputStream;
import java.io.FileOutputStream;

static final String TILE_URL = "https://tile.openstreetmap.org/%d/%d/%d.png";
static final String TILE_UA = "RocketLoggerGroundStation/2 (hobby rocketry; github.com/AKOSOKA/rocket-logger)";
static final int TILE_QUEUE_MAX = 400;
static final int TILE_RETRY_MS = 60000;

boolean mapTiles = true;
final HashMap<String, PImage> tileImgs = new HashMap<String, PImage>();
final ConcurrentHashMap<String, Long> tileFailedAt = new ConcurrentHashMap<String, Long>();
final Set<String> tileQueued = ConcurrentHashMap.newKeySet();
ExecutorService tileExec = Executors.newSingleThreadExecutor();   // one request at a time, per the OSM tile policy

String tileKey(int z, int x, int y) { return z + "/" + x + "/" + y; }
File tileFile(String key) { return new File(sketchPath("tiles/" + key + ".png")); }

// The tile image if it is loaded, otherwise null (and loading or downloading is started).
PImage tile(int z, int x, int y) {
  int n = 1 << z;
  if (y < 0 || y >= n) return null;
  x = ((x % n) + n) % n;
  String key = tileKey(z, x, y);
  PImage img = tileImgs.get(key);
  if (img != null) {
    if (img.width > 0) return img;
    if (img.width < 0) {   // corrupt file: delete and fetch again later
      tileImgs.remove(key);
      tileFile(key).delete();
      tileFailedAt.put(key, (long)millis());
    }
    return null;
  }
  File f = tileFile(key);
  if (f.exists()) {
    tileImgs.put(key, requestImage(f.getAbsolutePath()));
    return null;
  }
  queueTile(z, x, y);
  return null;
}

void queueTile(final int z, final int x, final int y) {
  final String key = tileKey(z, x, y);
  Long failed = tileFailedAt.get(key);
  if (failed != null && millis() - failed < TILE_RETRY_MS) return;
  if (tileQueued.size() >= TILE_QUEUE_MAX || !tileQueued.add(key)) return;
  tileExec.submit(new Runnable() {
    public void run() {
      try {
        if (mapTiles) downloadTile(z, x, y, tileFile(key));
        tileFailedAt.remove(key);
      } catch (Exception e) {
        tileFailedAt.put(key, (long)millis());
      } finally {
        tileQueued.remove(key);
      }
    }
  });
}

void downloadTile(int z, int x, int y, File dest) throws Exception {
  if (dest.exists()) return;
  HttpURLConnection c = (HttpURLConnection)new URL(String.format(TILE_URL, z, x, y)).openConnection();
  c.setRequestProperty("User-Agent", TILE_UA);
  c.setConnectTimeout(5000);
  c.setReadTimeout(10000);
  if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode());
  dest.getParentFile().mkdirs();
  File tmp = new File(dest.getPath() + ".part");
  InputStream in = c.getInputStream();
  FileOutputStream out = new FileOutputStream(tmp);
  byte[] buf = new byte[8192];
  int r;
  while ((r = in.read(buf)) > 0) out.write(buf, 0, r);
  out.close();
  in.close();
  if (!tmp.renameTo(dest)) tmp.delete();
}

double lonToTileX(double lo, int z) { return (lo + 180) / 360 * (1 << z); }
double latToTileY(double la, int z) {
  double r = Math.toRadians(la);
  return (1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * (1 << z);
}

// Draws tiles so that (homeLat, homeLon) lands on (cx, cy) at `scale` screen pixels per metre.
// Returns false when nothing could be drawn yet.
boolean drawTiles(float px, float py, float pw, float ph, float cx, float cy, float scale) {
  // metres per tile pixel at zoom 0 is 156543 * cos(lat); pick the zoom whose tiles need
  // stretching by a factor k in [1, 2) to reach the wanted scale
  double mpp0 = 156543.03392 * Math.cos(Math.toRadians(homeLat));
  int z = (int)Math.floor(Math.log(scale * mpp0) / Math.log(2));
  z = constrain(z, 2, 19);
  double k = scale * mpp0 / (1 << z);
  double tilePx = 256 * k;
  double hx = lonToTileX(homeLon, z), hy = latToTileY(homeLat, z);   // home in tile units

  int tx0 = (int)Math.floor(hx - (cx - px) / tilePx), tx1 = (int)Math.floor(hx + (px + pw - cx) / tilePx);
  int ty0 = (int)Math.floor(hy - (cy - py) / tilePx), ty1 = (int)Math.floor(hy + (py + ph - cy) / tilePx);
  boolean any = false;
  clip(px, py, pw, ph);
  for (int ty = ty0; ty <= ty1; ty++) {
    for (int tx = tx0; tx <= tx1; tx++) {
      PImage img = tile(z, tx, ty);
      if (img == null) continue;
      float sx = (float)(cx + (tx - hx) * tilePx), sy = (float)(cy + (ty - hy) * tilePx);
      image(img, sx, sy, (float)tilePx + 1, (float)tilePx + 1);
      any = true;
    }
  }
  if (any) {   // dim the map so the track and text stay readable on the dark theme
    noStroke();
    fill(BG, 150);
    rect(px, py, pw, ph);
  }
  noClip();
  return any;
}

// Queue every tile within radiusM of the last fix for zooms 13-17.
void prefetchTiles(float radiusM) {
  if (!haveLastFix) { console("Prefetch needs a GNSS fix (or demo data) first"); return; }
  int n = 0;
  for (int z = 13; z <= 17; z++) {
    double tileM = 256 * 156543.03392 * Math.cos(Math.toRadians(fixLat)) / (1 << z);
    int r = (int)Math.ceil(radiusM / tileM);
    int cx = (int)lonToTileX(fixLon, z), cy = (int)latToTileY(fixLat, z);
    for (int y = cy - r; y <= cy + r; y++)
      for (int x = cx - r; x <= cx + r; x++)
        if (!tileFile(tileKey(z, x, y)).exists()) { queueTile(z, x, y); n++; }
  }
  console("Prefetching " + n + " map tiles around the last fix (cached in " + sketchPath("tiles") + ")");
}
