#include "ui/aircraft_view.h"

#include <Arduino.h>
#include <lgfx/v1/lgfx_fonts.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

#include "config.h"
#include "hardware/display.h"
#include "hardware/display_font.h"
#include "services/adsb_client.h"
#include "services/radar_location.h"
#include "ui/aircraft_models.h"
#include "ui/radar_range.h"

namespace ui::aircraft_view {

namespace {

using models::Family;
using models::Part;
using models::Vec3;
using services::adsb::Aircraft;

// ---- Layout & camera ----------------------------------------------------------

constexpr int kSize = 240;
constexpr int kCx = kSize / 2;
/** Screen y of the model's origin (a little below centre: the text above is taller). */
constexpr int kModelCy = 110;

constexpr float kDegToRad = 0.01745329252f;
/** Camera looks down on the model from this elevation. */
constexpr float kCamElevDeg = 20.0f;
/** Camera distance, in model bounding-sphere radii. */
constexpr float kCamDist = 3.6f;
/** Focal length (px): the bounding sphere spans ~±90 px at its nearest. */
constexpr float kFocalPx = 232.0f;
/** Height of the "floor" the shadow falls on, in bounding-sphere radii. */
constexpr float kGroundZ = -0.62f;
/** Turntable speed. */
constexpr float kTurnDegPerSec = 24.0f;
/** Exaggerate the real flight-path angle so a normal climb is visible. */
constexpr float kPitchGain = 1.8f;
constexpr float kMaxPitchDeg = 22.0f;
constexpr float kMaxRollDeg = 40.0f;
/** Keep showing a vanished aircraft this long before switching to the nearest. */
constexpr unsigned long kLostTimeoutMs = 10000;

constexpr size_t kMaxBladeVerts = models::kMaxSpinners * 4 * 4;
constexpr size_t kMaxBladeTris = models::kMaxSpinners * 4 * 2;
constexpr size_t kVertCap = models::kMaxVerts + kMaxBladeVerts;
constexpr size_t kTriCap = models::kMaxTris + kMaxBladeTris;

struct Proj {
  int16_t x;
  int16_t y;
  float depth;
};

/** Everything the view needs while open; heap-allocated so it costs nothing on the radar. */
struct ViewState {
  models::Mesh mesh;
  Vec3 world[kVertCap];
  Proj proj[kVertCap];
  Proj shadow[kVertCap];
  models::Tri tris[kTriCap];
  float depth[kTriCap];
  uint16_t color[kTriCap];
  uint16_t order[kTriCap];
  Aircraft planes[services::adsb::kMaxAircraft];
  Aircraft current;
  bool has_current = false;
  char selected_hex[7] = "";
  unsigned long lost_since_ms = 0;
  Family family = Family::kCount;
  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  unsigned long start_ms = 0;
  /** Position of the current aircraft in the distance-ordered list (1-based). */
  size_t rank = 0;
  size_t total = 0;
  /** Triangles prepared for the current frame (mesh + blades). */
  size_t frame_tris = 0;
};

ViewState* s_state = nullptr;
LGFX_Sprite s_frame(&tft);
bool s_frame_ready = false;
/**
 * The frame is drawn in horizontal bands when a full 16-bit 240×240 buffer
 * (115 KB) doesn't fit: each band is rendered into the sprite and pushed at
 * s_band_y. Drawing code subtracts s_band_y from every screen y.
 */
int s_band_h = kSize;
int s_band_y = 0;

// ---- Colours -----------------------------------------------------------------

struct Rgb {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

/**
 * Same convention as the radar's aircraft colour: on this BGR-ordered GC9A01
 * setup R and B are swapped in color565 so logical colours show as intended.
 */
uint16_t panelColor(uint8_t r, uint8_t g, uint8_t b) {
  return config::kDisplayRgbOrder ? tft.color565(b, g, r)
                                  : tft.color565(r, g, b);
}

uint16_t panelColor(const Rgb& c) { return panelColor(c.r, c.g, c.b); }

constexpr Rgb kAccentPalette[] = {
    {200, 30, 45},  {25, 80, 175},  {12, 42, 100}, {235, 120, 20},
    {0, 140, 115},  {115, 45, 155}, {205, 165, 25}, {40, 150, 65},
};

Rgb accentFor(const Aircraft& ac) {
  // Airline ICAO prefix (first 3 letters of the callsign) keeps a carrier's
  // aircraft the same colour; otherwise fall back to the hex address.
  const char* key = ac.callsign;
  size_t len = 3;
  if (!(isalpha(static_cast<unsigned char>(key[0])) &&
        isalpha(static_cast<unsigned char>(key[1])) &&
        isalpha(static_cast<unsigned char>(key[2])))) {
    key = ac.hex;
    len = strlen(key);
  }
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < len && key[i] != '\0'; ++i) {
    h = (h ^ static_cast<uint8_t>(key[i])) * 16777619u;
  }
  return kAccentPalette[h % (sizeof(kAccentPalette) / sizeof(kAccentPalette[0]))];
}

Rgb baseColor(Part part, const Rgb& accent) {
  switch (part) {
    case Part::kFuselage:
      return {236, 238, 242};
    case Part::kWing:
    case Part::kTail:
      return {182, 190, 202};
    case Part::kFin:
      return accent;
    case Part::kEngine:
      return {150, 158, 172};
    case Part::kCockpit:
      return {26, 36, 56};
    case Part::kRotor:
      return {52, 54, 60};
    case Part::kGear:
    default:
      return {74, 76, 84};
  }
}

// ---- Geometry helpers ---------------------------------------------------------

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 normalize(const Vec3& v) {
  const float len = sqrtf(dot(v, v));
  return len > 1e-6f ? Vec3{v.x / len, v.y / len, v.z / len} : Vec3{0, 0, 1};
}

/** Body (x fwd, y right, z up) -> world: bank, then pitch, then heading. */
struct Attitude {
  float cr, sr, cp, sp, cy, sy;

  Attitude(float roll_deg, float pitch_deg, float yaw_deg)
      : cr(cosf(roll_deg * kDegToRad)),
        sr(sinf(roll_deg * kDegToRad)),
        cp(cosf(pitch_deg * kDegToRad)),
        sp(sinf(pitch_deg * kDegToRad)),
        cy(cosf(yaw_deg * kDegToRad)),
        sy(sinf(yaw_deg * kDegToRad)) {}

  Vec3 apply(const Vec3& v) const {
    // Roll about x: right wing down for positive bank.
    const float y1 = v.y * cr + v.z * sr;
    const float z1 = v.z * cr - v.y * sr;
    // Pitch about y: nose up for positive pitch.
    const float x2 = v.x * cp - z1 * sp;
    const float z2 = v.x * sp + z1 * cp;
    // Heading about z: nose turns toward the right wing for positive yaw.
    return {x2 * cy - y1 * sy, x2 * sy + y1 * cy, z2};
  }
};

const float kCamSin = sinf(kCamElevDeg * kDegToRad);
const float kCamCos = cosf(kCamElevDeg * kDegToRad);
const Vec3 kCamPos = {kCamDist * kCamCos, 0.0f, kCamDist * kCamSin};
/** Direction toward the light: above, and from the viewer's upper left. */
const Vec3 kLight = normalize({0.55f, 0.55f, 0.8f});

Proj project(const Vec3& p) {
  // Camera at kCamPos looking at the origin. Model y is the right wing, so it
  // maps to screen-left when the nose faces the viewer.
  const float vx = -p.y;
  const float vy = -p.x * kCamSin + p.z * kCamCos;
  const float depth = kCamDist - p.x * kCamCos - p.z * kCamSin;
  const float inv = depth > 0.05f ? 1.0f / depth : 20.0f;
  return {static_cast<int16_t>(lroundf(kCx + kFocalPx * vx * inv)),
          static_cast<int16_t>(lroundf(kModelCy - kFocalPx * vy * inv)), depth};
}

// ---- Aircraft data --------------------------------------------------------------

struct Placement {
  float dist_km;
  float bearing_deg;
};

Placement placementOf(const Aircraft& ac, unsigned long base_ms) {
  // Dead-reckon from the fix along the track, as the radar does.
  float lat = ac.lat;
  float lon = ac.lon;
  if (base_ms != 0 && ac.gs_knots > 0.0f) {
    const unsigned long elapsed_ms = (millis() - base_ms) + ac.pos_age_ms;
    const float km = ac.gs_knots * 1.852f * static_cast<float>(elapsed_ms) / 3600000.0f;
    lat += km * cosf(ac.track_deg * kDegToRad) / 111.0f;
    lon += km * sinf(ac.track_deg * kDegToRad) / 111.0f;
  }
  const float lat0 = static_cast<float>(services::location::lat());
  const float dx = (lon - static_cast<float>(services::location::lon())) * 111.0f *
                   cosf(lat0 * kDegToRad);
  const float dy = (lat - lat0) * 111.0f;
  float bearing = atan2f(dx, dy) / kDegToRad;
  if (bearing < 0.0f) {
    bearing += 360.0f;
  }
  return {sqrtf(dx * dx + dy * dy), bearing};
}

/** Snapshot the feed and sort indices by distance (nearest first). */
size_t sortedByDistance(ViewState& st, uint8_t* order, unsigned long* base_ms) {
  const size_t n = services::adsb::snapshotAircraft(
      st.planes, services::adsb::kMaxAircraft, base_ms);
  float dist[services::adsb::kMaxAircraft];
  for (size_t i = 0; i < n; ++i) {
    order[i] = static_cast<uint8_t>(i);
    dist[i] = placementOf(st.planes[i], *base_ms).dist_km;
  }
  std::sort(order, order + n, [&](uint8_t a, uint8_t b) { return dist[a] < dist[b]; });
  return n;
}

void select(ViewState& st, const Aircraft& ac) {
  strncpy(st.selected_hex, ac.hex, sizeof(st.selected_hex) - 1);
  st.selected_hex[sizeof(st.selected_hex) - 1] = '\0';
  st.current = ac;
  st.has_current = true;
  st.lost_since_ms = 0;
  Serial.printf("3D view: %s (%s %s)\n", ac.callsign, ac.type, ac.hex);
}

/** Select the aircraft `step` places after the current one in distance order. */
void selectRelative(ViewState& st, int step) {
  uint8_t order[services::adsb::kMaxAircraft];
  unsigned long base_ms = 0;
  const size_t n = sortedByDistance(st, order, &base_ms);
  if (n == 0) {
    st.has_current = false;
    st.selected_hex[0] = '\0';
    return;
  }
  size_t pos = 0;
  bool found = false;
  if (step != 0 && st.selected_hex[0] != '\0') {
    for (size_t i = 0; i < n; ++i) {
      if (strcmp(st.planes[order[i]].hex, st.selected_hex) == 0) {
        pos = i;
        found = true;
        break;
      }
    }
  }
  const size_t target = found ? (pos + static_cast<size_t>(step)) % n : 0;
  select(st, st.planes[order[target]]);
}

/** Refresh the current aircraft from the latest feed; returns its placement. */
Placement refreshCurrent(ViewState& st) {
  uint8_t order[services::adsb::kMaxAircraft];
  unsigned long base_ms = 0;
  const size_t n = sortedByDistance(st, order, &base_ms);
  st.total = n;

  for (size_t i = 0; i < n; ++i) {
    const Aircraft& ac = st.planes[order[i]];
    if (st.selected_hex[0] != '\0' && strcmp(ac.hex, st.selected_hex) == 0) {
      st.current = ac;
      st.has_current = true;
      st.lost_since_ms = 0;
      st.rank = i + 1;
      return placementOf(ac, base_ms);
    }
  }

  // Not in this fetch: hold the last picture for a while, then move on.
  st.rank = 0;
  if (st.lost_since_ms == 0) {
    st.lost_since_ms = millis();
  }
  if (!st.has_current || millis() - st.lost_since_ms >= kLostTimeoutMs) {
    if (n > 0) {
      select(st, st.planes[order[0]]);
      st.rank = 1;
      return placementOf(st.current, base_ms);
    }
    st.has_current = false;
  }
  return placementOf(st.current, base_ms);
}

// ---- Drawing ----------------------------------------------------------------------

lgfx::LovyanGFX& canvas() {
  return s_frame_ready ? static_cast<lgfx::LovyanGFX&>(s_frame)
                       : static_cast<lgfx::LovyanGFX&>(tft);
}

void setTextStyle(lgfx::LovyanGFX& g, float vlw_size) {
  if (displayFontIsSmooth()) {
    displayFontEnsureLoaded(g);
    displayFontSetSmoothSize(g, vlw_size);
  } else {
    displayFontSetBitmap(g, vlw_size >= 1.2f ? &lgfx::v1::fonts::FreeSansBold12pt7b
                                             : &lgfx::v1::fonts::FreeSansBold9pt7b);
  }
}

/** Centered text, trimmed with "..." until it fits max_w. */
void drawCentered(lgfx::LovyanGFX& g, const char* text, int y, float size,
                  uint16_t color, int max_w) {
  setTextStyle(g, size);
  char buf[40];
  strncpy(buf, text, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  size_t len = strlen(buf);
  while (len > 3 && g.textWidth(buf) > max_w) {
    --len;
    buf[len] = '\0';
    if (len > 3) {
      buf[len - 1] = '.';
      buf[len - 2] = '.';
    }
  }
  g.setTextDatum(textdatum_t::top_center);
  g.setTextColor(color);
  g.drawString(buf, kCx, y - s_band_y);
}

void drawBackground(lgfx::LovyanGFX& g) {
  // Night-sky gradient (only the rows of the current band).
  for (int y = s_band_y; y < s_band_y + s_band_h; y += 4) {
    const float t = static_cast<float>(y) / kSize;
    g.fillRect(0, y - s_band_y, kSize, 4,
               panelColor(static_cast<uint8_t>(10 - 7 * t),
                          static_cast<uint8_t>(22 - 15 * t),
                          static_cast<uint8_t>(52 - 36 * t)));
  }
  // Floor disc under the model, with two rings for depth.
  Proj c = project({0.0f, 0.0f, kGroundZ});
  c.y = static_cast<int16_t>(c.y - s_band_y);
  const float rx = kFocalPx * 1.25f / c.depth;
  const float ry = rx * kCamSin * 1.1f;
  g.fillEllipse(c.x, c.y, static_cast<int>(rx), static_cast<int>(ry),
                panelColor(16, 30, 58));
  g.drawEllipse(c.x, c.y, static_cast<int>(rx), static_cast<int>(ry),
                panelColor(40, 70, 115));
  g.drawEllipse(c.x, c.y, static_cast<int>(rx * 0.6f), static_cast<int>(ry * 0.6f),
                panelColor(30, 54, 92));
}

/** Append this frame's propeller / rotor blades after the static mesh. */
size_t addBlades(ViewState& st, float scale, size_t vert_base, size_t tri_base) {
  const float t = static_cast<float>(millis() - st.start_ms) / 1000.0f;
  size_t vc = vert_base;
  size_t tc = tri_base;
  for (size_t i = 0; i < st.mesh.spinner_count; ++i) {
    const models::Spinner& sp = st.mesh.spinners[i];
    for (uint8_t b = 0; b < sp.blades; ++b) {
      if (vc + 4 > kVertCap || tc + 2 > kTriCap) {
        return tc;
      }
      const float a = t * sp.rps * 6.2831853f + b * 6.2831853f / sp.blades;
      const float ca = cosf(a);
      const float sa = sinf(a);
      Vec3 d;  // blade direction
      Vec3 w;  // blade width direction
      if (sp.axis == 0) {
        d = {0.0f, ca, sa};
        w = {0.0f, -sa, ca};
      } else if (sp.axis == 1) {
        d = {ca, 0.0f, sa};
        w = {-sa, 0.0f, ca};
      } else {
        d = {ca, sa, 0.0f};
        w = {-sa, ca, 0.0f};
      }
      const float r0 = sp.radius * 0.12f;
      const float r1 = sp.radius;
      const float hw = sp.chord * 0.5f;
      const Vec3 pts[4] = {
          {sp.hub.x + d.x * r0 + w.x * hw, sp.hub.y + d.y * r0 + w.y * hw,
           sp.hub.z + d.z * r0 + w.z * hw},
          {sp.hub.x + d.x * r1 + w.x * hw * 0.6f, sp.hub.y + d.y * r1 + w.y * hw * 0.6f,
           sp.hub.z + d.z * r1 + w.z * hw * 0.6f},
          {sp.hub.x + d.x * r1 - w.x * hw * 0.6f, sp.hub.y + d.y * r1 - w.y * hw * 0.6f,
           sp.hub.z + d.z * r1 - w.z * hw * 0.6f},
          {sp.hub.x + d.x * r0 - w.x * hw, sp.hub.y + d.y * r0 - w.y * hw,
           sp.hub.z + d.z * r0 - w.z * hw},
      };
      for (int k = 0; k < 4; ++k) {
        st.world[vc + k] = {pts[k].x * scale, pts[k].y * scale, pts[k].z * scale};
      }
      const uint16_t v0 = static_cast<uint16_t>(vc);
      st.tris[tc++] = {v0, static_cast<uint16_t>(v0 + 1), static_cast<uint16_t>(v0 + 2),
                       Part::kRotor};
      st.tris[tc++] = {v0, static_cast<uint16_t>(v0 + 2), static_cast<uint16_t>(v0 + 3),
                       Part::kRotor};
      vc += 4;
    }
  }
  return tc;
}

#ifdef PLANE_RADAR_DEBUG_SERIAL
/** Development aid: force a model family (kCount = follow the aircraft). */
Family s_debug_family = Family::kCount;
#endif

/** Pose, project, shade and depth-sort the model for this frame. */
void prepareModel(ViewState& st) {
  const Aircraft& ac = st.current;

  models::Family family = models::familyFor(ac.type, ac.category);
#ifdef PLANE_RADAR_DEBUG_SERIAL
  if (s_debug_family != Family::kCount) {
    family = s_debug_family;
  }
#endif
  if (family != st.family) {
    models::buildMesh(family, &st.mesh);
    st.family = family;
  }

  // Ease toward the reported attitude so fetch updates don't snap the model.
  float target_pitch = 0.0f;
  float target_roll = 0.0f;
  if (!ac.on_ground) {
    const float vs_ms = ac.vrate_fpm * 0.00508f;
    const float gs_ms = fmaxf(ac.gs_knots * 0.5144f, 40.0f);
    target_pitch = clampf(atan2f(vs_ms, gs_ms) / kDegToRad * kPitchGain,
                              -kMaxPitchDeg, kMaxPitchDeg);
    target_roll = clampf(ac.roll_deg, -kMaxRollDeg, kMaxRollDeg);
  }
  st.pitch_deg += (target_pitch - st.pitch_deg) * 0.12f;
  st.roll_deg += (target_roll - st.roll_deg) * 0.12f;

  const float yaw = static_cast<float>(millis() - st.start_ms) / 1000.0f * kTurnDegPerSec;
  const Attitude att(st.roll_deg, st.pitch_deg, fmodf(yaw, 360.0f));
  const float scale = 1.0f / st.mesh.bound_radius;

  // Static mesh vertices -> world.
  const size_t mesh_verts = st.mesh.vert_count;
  for (size_t i = 0; i < mesh_verts; ++i) {
    const Vec3& v = st.mesh.verts[i];
    st.world[i] = {v.x * scale, v.y * scale, v.z * scale};
  }
  memcpy(st.tris, st.mesh.tris, st.mesh.tri_count * sizeof(models::Tri));
  const size_t tri_count = addBlades(st, scale, mesh_verts, st.mesh.tri_count);
  const size_t vert_count = mesh_verts + (tri_count - st.mesh.tri_count) * 2;
  st.frame_tris = tri_count;

  // Pose, then project the model and its shadow (cast along the light).
  for (size_t i = 0; i < vert_count; ++i) {
    st.world[i] = att.apply(st.world[i]);
    st.proj[i] = project(st.world[i]);
    const float h = st.world[i].z - kGroundZ;
    st.shadow[i] = project({st.world[i].x - kLight.x / kLight.z * h,
                            st.world[i].y - kLight.y / kLight.z * h, kGroundZ});
  }

  // Flat shading; every face is lit on the side facing the camera, so thin
  // surfaces (wings, fin) look right from both sides without back-face rules.
  const Rgb accent = accentFor(ac);
  for (size_t t = 0; t < tri_count; ++t) {
    const models::Tri& tri = st.tris[t];
    const Vec3& a = st.world[tri.a];
    const Vec3& b = st.world[tri.b];
    const Vec3& c = st.world[tri.c];
    Vec3 n = normalize(cross(sub(b, a), sub(c, a)));
    const Vec3 centroid = {(a.x + b.x + c.x) / 3.0f, (a.y + b.y + c.y) / 3.0f,
                           (a.z + b.z + c.z) / 3.0f};
    if (dot(n, sub(kCamPos, centroid)) < 0.0f) {
      n = {-n.x, -n.y, -n.z};
    }
    const float light = 0.36f + 0.64f * fmaxf(0.0f, dot(n, kLight));
    const Rgb base = baseColor(tri.part, accent);
    st.color[t] = panelColor(static_cast<uint8_t>(fminf(255.0f, base.r * light)),
                             static_cast<uint8_t>(fminf(255.0f, base.g * light)),
                             static_cast<uint8_t>(fminf(255.0f, base.b * light)));
    st.depth[t] = st.proj[tri.a].depth + st.proj[tri.b].depth + st.proj[tri.c].depth;
    st.order[t] = static_cast<uint16_t>(t);
  }

  // Painter's algorithm: far triangles first.
  std::sort(st.order, st.order + tri_count,
            [&](uint16_t x, uint16_t y) { return st.depth[x] > st.depth[y]; });
}

/** Paint the prepared shadow and model into the current band. */
void paintModel(lgfx::LovyanGFX& g, const ViewState& st) {
  const int oy = s_band_y;
  const uint16_t shadow_color = panelColor(6, 12, 26);
  for (size_t t = 0; t < st.frame_tris; ++t) {
    const models::Tri& tri = st.tris[t];
    g.fillTriangle(st.shadow[tri.a].x, st.shadow[tri.a].y - oy, st.shadow[tri.b].x,
                   st.shadow[tri.b].y - oy, st.shadow[tri.c].x, st.shadow[tri.c].y - oy,
                   shadow_color);
  }
  for (size_t k = 0; k < st.frame_tris; ++k) {
    const size_t t = st.order[k];
    const models::Tri& tri = st.tris[t];
    g.fillTriangle(st.proj[tri.a].x, st.proj[tri.a].y - oy, st.proj[tri.b].x,
                   st.proj[tri.b].y - oy, st.proj[tri.c].x, st.proj[tri.c].y - oy,
                   st.color[t]);
  }
}

void formatThousands(int value, char* out, size_t len) {
  const bool neg = value < 0;
  unsigned v = static_cast<unsigned>(neg ? -value : value);
  char tmp[16];
  int pos = 0;
  int digits = 0;
  do {
    if (digits > 0 && digits % 3 == 0) {
      tmp[pos++] = ',';
    }
    tmp[pos++] = static_cast<char>('0' + v % 10);
    v /= 10;
    ++digits;
  } while (v > 0 && pos < 14);
  size_t o = 0;
  if (neg && o + 1 < len) {
    out[o++] = '-';
  }
  while (pos > 0 && o + 1 < len) {
    out[o++] = tmp[--pos];
  }
  out[o] = '\0';
}

const char* compassPoint(float bearing_deg) {
  static const char* kPoints[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  const int i = static_cast<int>(lroundf(bearing_deg / 45.0f)) % 8;
  return kPoints[i];
}

void drawInfo(lgfx::LovyanGFX& g, const ViewState& st, const Placement& where) {
  const Aircraft& ac = st.current;

  // Top: callsign, then the long type name (or the model family).
  drawCentered(g, ac.callsign[0] != '\0' ? ac.callsign : ac.hex, 18, 1.35f,
               panelColor(255, 255, 255), 150);
  const char* name = ac.desc[0] != '\0' ? ac.desc
                     : ac.type[0] != '\0' ? ac.type
                                          : models::familyLabel(st.family);
  drawCentered(g, name, 44, 0.8f, panelColor(150, 195, 255), 176);

  // Bottom: altitude + speed, vertical rate, registration + distance.
  char alt[16];
  if (ac.on_ground) {
    snprintf(alt, sizeof(alt), "GROUND");
  } else if (ac.alt_ft == services::adsb::kAltitudeUnknown) {
    snprintf(alt, sizeof(alt), "--- ft");
  } else {
    char num[12];
    formatThousands(ac.alt_ft, num, sizeof(num));
    snprintf(alt, sizeof(alt), "%s ft", num);
  }
  char line[40];
  snprintf(line, sizeof(line), "%s  %d kt", alt, static_cast<int>(lroundf(ac.gs_knots)));
  drawCentered(g, line, 166, 1.0f, panelColor(255, 214, 90), 196);

  const int vr = static_cast<int>(lroundf(ac.vrate_fpm / 50.0f)) * 50;
  uint16_t vr_color = panelColor(200, 205, 215);
  if (ac.on_ground) {
    snprintf(line, sizeof(line), "on ground");
  } else if (vr >= 150) {
    char num[12];
    formatThousands(vr, num, sizeof(num));
    snprintf(line, sizeof(line), "climbing +%s fpm", num);
    vr_color = panelColor(90, 220, 120);
  } else if (vr <= -150) {
    char num[12];
    formatThousands(-vr, num, sizeof(num));
    snprintf(line, sizeof(line), "descending -%s fpm", num);
    vr_color = panelColor(255, 150, 60);
  } else {
    snprintf(line, sizeof(line), "level");
  }
  drawCentered(g, line, 187, 0.85f, vr_color, 184);

  char dist[16];
  if (ui::radar::useMiles()) {
    snprintf(dist, sizeof(dist), "%.1f mi", where.dist_km / 1.609344f);
  } else {
    snprintf(dist, sizeof(dist), "%.1f km", where.dist_km);
  }
  if (ac.reg[0] != '\0') {
    snprintf(line, sizeof(line), "%s  %s %s", ac.reg, dist, compassPoint(where.bearing_deg));
  } else {
    snprintf(line, sizeof(line), "%s %s", dist, compassPoint(where.bearing_deg));
  }
  drawCentered(g, line, 205, 0.8f, panelColor(170, 178, 192), 150);

  if (st.rank > 0 && st.total > 1) {
    snprintf(line, sizeof(line), "%u/%u", static_cast<unsigned>(st.rank),
             static_cast<unsigned>(st.total));
    drawCentered(g, line, 222, 0.65f, panelColor(110, 120, 140), 60);
  }
}

void drawEmpty(lgfx::LovyanGFX& g) {
  drawCentered(g, "No aircraft", 100, 1.2f, panelColor(255, 255, 255), 200);
  drawCentered(g, "double-tap BOOT for radar", 128, 0.75f, panelColor(150, 160, 180),
               200);
}

bool ensureFrame() {
  if (s_frame_ready) {
    return true;
  }
  // Shading needs 16-bit colour. A whole 240x240 frame (115 KB) leaves too
  // little heap for the HTTPS fetch, so draw in half-height bands (the same
  // 57 KB as the radar's 8-bit frame), or thirds if even that won't fit.
  s_frame.setColorDepth(lgfx::color_depth_t::rgb565_2Byte);
  for (int bands : {2, 3}) {
    const int h = kSize / bands;
    if (s_frame.createSprite(kSize, h)) {
      s_band_h = h;
      s_frame_ready = true;
      Serial.printf("3D view: %dx%d 16-bit frame (%d band%s), free heap %u\n", kSize, h,
                    bands, bands > 1 ? "s" : "", static_cast<unsigned>(ESP.getFreeHeap()));
      return true;
    }
  }
  Serial.println("3D view: frame sprite alloc failed, drawing direct");
  s_band_h = kSize;
  return false;
}

#ifdef PLANE_RADAR_DEBUG_SERIAL
bool s_dump_request = false;
#endif

}  // namespace

bool enter() {
  // Frame buffer first: it needs the largest contiguous block.
  ensureFrame();
  if (s_state == nullptr) {
    s_state = new (std::nothrow) ViewState();
    if (s_state == nullptr) {
      Serial.println("3D view: not enough memory");
      exit();
      return false;
    }
  }
  s_state->start_ms = millis();
  s_state->family = Family::kCount;
  s_state->pitch_deg = 0.0f;
  s_state->roll_deg = 0.0f;
  selectRelative(*s_state, 0);
  return true;
}

void next() {
  if (s_state != nullptr) {
    selectRelative(*s_state, 1);
    // Re-ease the pose for the new aircraft.
    s_state->pitch_deg = 0.0f;
    s_state->roll_deg = 0.0f;
  }
}

void exit() {
  if (s_frame_ready) {
    s_frame.deleteSprite();
    s_frame_ready = false;
  }
  delete s_state;
  s_state = nullptr;
}

void render() {
  if (s_state == nullptr) {
    return;
  }
  ViewState& st = *s_state;
  lgfx::LovyanGFX& g = canvas();

  const Placement where = refreshCurrent(st);
  if (st.has_current) {
    prepareModel(st);
  }

#ifdef PLANE_RADAR_DEBUG_SERIAL
  const bool dump = s_dump_request && s_frame_ready;
  s_dump_request = false;
  if (dump) {
    Serial.printf("FRAME %d %d 16\n", kSize, kSize);
  }
#endif

  const int band_h = s_frame_ready ? s_band_h : kSize;
  for (s_band_y = 0; s_band_y < kSize; s_band_y += band_h) {
    drawBackground(g);
    if (st.has_current) {
      paintModel(g, st);
      drawInfo(g, st, where);
    } else {
      drawEmpty(g);
    }
    if (s_frame_ready) {
      s_frame.pushSprite(0, s_band_y);
#ifdef PLANE_RADAR_DEBUG_SERIAL
      if (dump) {
        Serial.write(static_cast<const uint8_t*>(s_frame.getBuffer()),
                     static_cast<size_t>(kSize) * band_h * 2);
      }
#endif
    }
  }
  s_band_y = 0;
#ifdef PLANE_RADAR_DEBUG_SERIAL
  if (dump) {
    Serial.flush();
    Serial.println();
    Serial.println("FRAME end");
  }
#endif
  g.setTextDatum(textdatum_t::top_left);
}

#ifdef PLANE_RADAR_DEBUG_SERIAL
void debugCycleFamily() {
  s_debug_family = static_cast<Family>((static_cast<int>(s_debug_family) + 1) %
                                       (static_cast<int>(Family::kCount) + 1));
  Serial.printf("3D view: forced family %d (%s)\n", static_cast<int>(s_debug_family),
                models::familyLabel(s_debug_family));
}

void debugDumpFrame() {
  if (!s_frame_ready) {
    Serial.println("FRAME none");
    return;
  }
  s_dump_request = true;  // written band by band during the next render()
}
#endif

}  // namespace ui::aircraft_view
