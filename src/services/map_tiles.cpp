// LittleFS before LovyanGFX (pulled in by display.h) so its FS support sees it.
#include <LittleFS.h>

#include "services/map_tiles.h"

#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>

#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "config.h"
#include "hardware/display.h"
#include "services/radar_location.h"
#include "ui/radar_range.h"
#include "ui/radar_theme.h"

namespace services::map {

namespace {

constexpr char kTileUrlFmt[] = "https://tile.openstreetmap.org/%d/%ld/%ld.png";
/** OSM's tile policy asks for an identifying User-Agent with a contact URL. */
constexpr char kUserAgent[] =
    "PlaneRadar/1.0 (+https://github.com/MatixYo/ESP32-Plane-Radar)";
constexpr char kDir[] = "/map";
constexpr char kTmpPath[] = "/map/build.tmp";
constexpr uint32_t kMagic = 0x314D5250;  // "PRM1"
constexpr int kCenter = kMapSize / 2;
/** Rows decoded at a time (16-bit band sprite: 240 x 40 x 2 = 19 KB). */
constexpr int kBandRows = 40;
constexpr size_t kMaxTileBytes = 128 * 1024;
constexpr int kMaxTilesPerAxis = 4;
constexpr unsigned long kRetryAfterFailMs = 120000;
constexpr double kEarthMetersPerPxZ0 = 156543.03392;  // web-mercator, equator, zoom 0

struct Header {
  uint32_t magic;
  int32_t lat_e6;
  int32_t lon_e6;
  uint32_t outer_m;
  uint16_t size;
  uint16_t reserved;
};

constexpr size_t kPresets = ui::radar::kRangePresetCount;

bool s_fs_ok = false;
volatile bool s_ready[kPresets] = {};
volatile int32_t s_checked_lat = INT32_MIN;
volatile int32_t s_checked_lon = INT32_MIN;
volatile uint32_t s_version = 0;
unsigned long s_failed_at[kPresets] = {};

int32_t toE6(double deg) { return static_cast<int32_t>(lround(deg * 1e6)); }

uint32_t outerMeters(uint8_t preset) {
  return static_cast<uint32_t>(lroundf(ui::radar::kRangePresets[preset].outer_km * 1000.0f));
}

void mapPath(uint8_t preset, char* buf, size_t len) {
  snprintf(buf, len, "%s/r%u.bin", kDir, static_cast<unsigned>(preset));
}

bool locationMatchesCheck() {
  return toE6(services::location::lat()) == s_checked_lat &&
         toE6(services::location::lon()) == s_checked_lon;
}

bool readHeader(File& f, uint8_t preset, int32_t lat_e6, int32_t lon_e6) {
  Header h{};
  if (f.size() != sizeof(Header) + kMapBytes ||
      f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) != sizeof(h)) {
    return false;
  }
  return h.magic == kMagic && h.lat_e6 == lat_e6 && h.lon_e6 == lon_e6 &&
         h.outer_m == outerMeters(preset) && h.size == kMapSize;
}

/** Re-read which stored maps belong to the current location. */
void recheck() {
  const int32_t lat = toE6(services::location::lat());
  const int32_t lon = toE6(services::location::lon());
  for (uint8_t p = 0; p < kPresets; ++p) {
    char path[24];
    mapPath(p, path, sizeof(path));
    bool ok = false;
    File f = LittleFS.open(path, "r");
    if (f) {
      ok = readHeader(f, p, lat, lon);
      f.close();
    }
    s_ready[p] = ok;
    s_failed_at[p] = 0;
  }
  s_checked_lat = lat;
  s_checked_lon = lon;
  ++s_version;
}

// ---- Colours -------------------------------------------------------------------

/** RGB332 byte for a logical colour (R/B swapped on this panel, as for aircraft). */
uint8_t rgb332(uint8_t r, uint8_t g, uint8_t b) {
  if (config::kDisplayRgbOrder) {
    std::swap(r, b);
  }
  return static_cast<uint8_t>((r & 0xE0) | ((g & 0xE0) >> 3) | (b >> 6));
}

/**
 * Reduce the OSM "standard" style to four classes. Land stays black like the
 * plain radar; water is deep blue; roads are dim lines; labels, parks, etc.
 * fall through to land.
 */
uint8_t classify(uint8_t r, uint8_t g, uint8_t b) {
  static const uint8_t kWater = rgb332(0, 0, 85);
  static const uint8_t kLand = rgb332(0, 0, 0);
  static const uint8_t kMinorRoad = rgb332(0, 36, 0);
  static const uint8_t kMajorRoad = rgb332(36, 73, 85);
  if (b > r + 25 && b > 180 && b > g) {
    return kWater;  // #aad3df
  }
  if (r >= 250 && g >= 250 && b >= 245) {
    return kMinorRoad;  // white residential / tertiary
  }
  if (r > 225 && b < 175 && r - b > 60) {
    return kMajorRoad;  // motorway pink .. secondary yellow
  }
  return kLand;
}

// ---- Building ------------------------------------------------------------------

struct TileGrid {
  int zoom;
  double scale;     // tile pixel -> screen pixel
  double cx;        // radar centre in world pixels at `zoom`
  double cy;
  long tx0, ty0;    // first tile
  int nx, ny;       // tiles per axis
};

TileGrid planGrid(double lat, double lon, float outer_km) {
  TileGrid g{};
  const double target_m_per_px = outer_km * 1000.0 / ui::radar::kGridOuterRadius;
  const double cos_lat = cos(lat * M_PI / 180.0);
  g.zoom = static_cast<int>(lround(log2(kEarthMetersPerPxZ0 * cos_lat / target_m_per_px)));
  if (g.zoom < 2) g.zoom = 2;
  if (g.zoom > 17) g.zoom = 17;
  g.scale = kEarthMetersPerPxZ0 * cos_lat / static_cast<double>(1L << g.zoom) / target_m_per_px;

  const double world = 256.0 * static_cast<double>(1L << g.zoom);
  const double lat_r = lat * M_PI / 180.0;
  g.cx = (lon + 180.0) / 360.0 * world;
  g.cy = (1.0 - log(tan(lat_r) + 1.0 / cos(lat_r)) / M_PI) / 2.0 * world;

  const double half = kCenter / g.scale;
  g.tx0 = static_cast<long>(floor((g.cx - half) / 256.0));
  g.ty0 = static_cast<long>(floor((g.cy - half) / 256.0));
  g.nx = static_cast<int>(floor((g.cx + half) / 256.0)) - static_cast<int>(g.tx0) + 1;
  g.ny = static_cast<int>(floor((g.cy + half) / 256.0)) - static_cast<int>(g.ty0) + 1;
  return g;
}

void tilePath(int i, int j, char* buf, size_t len) {
  snprintf(buf, len, "%s/t%d_%d.png", kDir, i, j);
}

bool downloadTile(int zoom, long x, long y, const char* path) {
  const long n = 1L << zoom;
  if (y < 0 || y >= n) {
    return false;
  }
  x = ((x % n) + n) % n;  // wrap across the antimeridian

  char url[80];
  snprintf(url, sizeof(url), kTileUrlFmt, zoom, x, y);

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, url)) {
    Serial.printf("map: cannot start request %s\n", url);
    return false;
  }
  http.setUserAgent(kUserAgent);
  http.setTimeout(10000);
  const int code = http.GET();
  if (code != HTTP_CODE_OK) {
    Serial.printf("map: tile %s -> HTTP %d\n", url, code);
    http.end();
    return false;
  }
  File f = LittleFS.open(path, "w");
  if (!f) {
    Serial.printf("map: cannot create %s\n", path);
    http.end();
    return false;
  }
  // writeToStream de-chunks the body if needed.
  const int written = http.writeToStream(&f);
  f.close();
  http.end();
  if (written <= 0 || static_cast<size_t>(written) > kMaxTileBytes) {
    Serial.printf("map: tile %s -> %d bytes\n", url, written);
    return false;
  }
  return true;
}

void removeTiles(const TileGrid& g) {
  for (int j = 0; j < g.ny; ++j) {
    for (int i = 0; i < g.nx; ++i) {
      char path[24];
      tilePath(i, j, path, sizeof(path));
      LittleFS.remove(path);
    }
  }
}

bool build(uint8_t preset) {
  const double lat = services::location::lat();
  const double lon = services::location::lon();
  const float outer_km = ui::radar::kRangePresets[preset].outer_km;
  const TileGrid g = planGrid(lat, lon, outer_km);
  if (g.nx > kMaxTilesPerAxis || g.ny > kMaxTilesPerAxis) {
    return false;
  }
  Serial.printf("map: building %.0f km map (zoom %d, %dx%d tiles)\n", outer_km, g.zoom,
                g.nx, g.ny);

  // 1) Download (network only — the TLS session is gone before decoding).
  for (int j = 0; j < g.ny; ++j) {
    for (int i = 0; i < g.nx; ++i) {
      char path[24];
      tilePath(i, j, path, sizeof(path));
      if (!downloadTile(g.zoom, g.tx0 + i, g.ty0 + j, path)) {
        removeTiles(g);
        return false;
      }
    }
  }

  // 2) Decode band by band into a small 16-bit sprite, classify, append.
  LGFX_Sprite band;
  band.setColorDepth(lgfx::color_depth_t::rgb565_2Byte);
  uint8_t* out = static_cast<uint8_t*>(malloc(static_cast<size_t>(kMapSize) * kBandRows));
  if (out == nullptr || !band.createSprite(kMapSize, kBandRows)) {
    free(out);
    removeTiles(g);
    Serial.println("map: not enough memory to decode");
    return false;
  }
  File dst = LittleFS.open(kTmpPath, "w");
  const Header header{kMagic, toE6(lat), toE6(lon), outerMeters(preset), kMapSize, 0};
  bool ok = dst && dst.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header)) ==
                       sizeof(header);
  if (!ok) {
    Serial.println("map: cannot write to flash");
  }

  const double tile_px = 256.0 * g.scale;
  for (int band_y = 0; ok && band_y < kMapSize; band_y += kBandRows) {
    band.fillScreen(band.color565(242, 239, 233));  // OSM land: gaps read as land
    for (int j = 0; ok && j < g.ny; ++j) {
      const double sy = kCenter + ((g.ty0 + j) * 256.0 - g.cy) * g.scale - band_y;
      if (sy + tile_px < 0.0 || sy >= kBandRows) {
        continue;
      }
      for (int i = 0; ok && i < g.nx; ++i) {
        const double sx = kCenter + ((g.tx0 + i) * 256.0 - g.cx) * g.scale;
        if (sx + tile_px < 0.0 || sx >= kMapSize) {
          continue;
        }
        char path[24];
        tilePath(i, j, path, sizeof(path));
        // Stream the PNG from flash: a busy city tile can be ~100 KB, more
        // than a single free block of heap.
        if (!band.drawPngFile(LittleFS, path, static_cast<int32_t>(lround(sx)),
                              static_cast<int32_t>(lround(sy)), 0, 0, 0, 0,
                              static_cast<float>(g.scale),
                              static_cast<float>(g.scale))) {
          Serial.printf("map: decode failed for %s (free heap %u)\n", path,
                        static_cast<unsigned>(ESP.getMaxAllocHeap()));
          ok = false;
          break;
        }
      }
    }
    if (!ok) {
      break;
    }
    for (int y = 0; y < kBandRows; ++y) {
      for (int x = 0; x < kMapSize; ++x) {
        const auto c = band.readPixelRGB(x, y);
        out[y * kMapSize + x] = classify(c.R8(), c.G8(), c.B8());
      }
    }
    ok = dst.write(out, static_cast<size_t>(kMapSize) * kBandRows) ==
         static_cast<size_t>(kMapSize) * kBandRows;
    delay(1);  // let the idle task / Wi-Fi breathe
  }

  if (dst) {
    dst.close();
  }
  band.deleteSprite();
  free(out);
  removeTiles(g);

  char path[24];
  mapPath(preset, path, sizeof(path));
  if (ok) {
    if (LittleFS.exists(path)) {
      LittleFS.remove(path);
    }
    ok = LittleFS.rename(kTmpPath, path);
    if (!ok) {
      Serial.println("map: rename failed");
    }
  }
  if (!ok) {
    LittleFS.remove(kTmpPath);
  }
  return ok;
}

}  // namespace

void init() {
  // The "spiffs" data partition (partitions/plane_radar.csv) holds LittleFS.
  s_fs_ok = LittleFS.begin(true);
  if (!s_fs_ok) {
    Serial.println("map: flash filesystem unavailable — no background map");
    return;
  }
  if (!LittleFS.exists(kDir)) {
    LittleFS.mkdir(kDir);
  }
  recheck();
}

void update() {
  if (!s_fs_ok || !ui::radar::showMap() || WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (!locationMatchesCheck()) {
    recheck();
  }

  // Current range first, then the rest.
  const uint8_t current = ui::radar::rangeIndex();
  for (uint8_t k = 0; k < kPresets; ++k) {
    const uint8_t p = static_cast<uint8_t>((current + k) % kPresets);
    if (s_ready[p]) {
      continue;
    }
    if (s_failed_at[p] != 0 && millis() - s_failed_at[p] < kRetryAfterFailMs) {
      continue;
    }
    const unsigned long t0 = millis();
    if (build(p)) {
      s_ready[p] = true;
      s_failed_at[p] = 0;
      ++s_version;
      Serial.printf("map: range %u ready (%lu ms)\n", static_cast<unsigned>(p),
                    millis() - t0);
    } else {
      s_failed_at[p] = millis() | 1;
      Serial.printf("map: range %u failed, retry later\n", static_cast<unsigned>(p));
    }
    return;  // one build per call
  }
}

bool ready(uint8_t preset) {
  return s_fs_ok && preset < kPresets && s_ready[preset] && locationMatchesCheck();
}

bool load(uint8_t preset, uint8_t* dst) {
  if (!ready(preset)) {
    return false;
  }
  char path[24];
  mapPath(preset, path, sizeof(path));
  File f = LittleFS.open(path, "r");
  if (!f) {
    return false;
  }
  const bool ok = readHeader(f, preset, s_checked_lat, s_checked_lon) &&
                  f.read(dst, kMapBytes) == kMapBytes;
  f.close();
  return ok;
}

uint32_t version() { return s_version; }

}  // namespace services::map
