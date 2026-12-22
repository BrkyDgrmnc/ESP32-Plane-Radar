#include "ui/aircraft_models.h"

#include <cmath>
#include <cstring>

namespace ui::models {

namespace {

enum class EngineMount : uint8_t {
  kNone,        // nose propeller only (or helicopter)
  kUnderWing,   // jets / turboprops hung on the wing
  kRearFuselage,
};

/**
 * Parametric description of one airframe family. All lengths in metres,
 * roughly matching a representative type (named in the table below), so the
 * proportions between families come out right.
 */
struct ShapeSpec {
  // Fuselage
  float length;
  float radius;
  float nose_len;
  float tail_len;
  float tail_end_ratio;  // radius at the very tail / radius
  float tail_up;         // tail upsweep, as a fraction of radius
  uint8_t canopy_segments;  // 3 = airliner windscreen, 5 = bubble canopy
  // Main wing (span 0 = none)
  float wing_span;
  float wing_root_chord;
  float wing_tip_chord;
  float wing_sweep;     // how far the tip leading edge sits behind the root's
  float wing_dihedral;  // tip rise
  float wing_pos;       // root leading edge, as a fraction of length from nose
  float wing_z;         // root height, as a fraction of radius (-low, +high)
  // Horizontal stabiliser
  float hs_span;
  float hs_root;
  float hs_tip;
  float hs_sweep;
  bool t_tail;
  // Vertical fin
  float fin_height;
  float fin_root;
  float fin_tip;
  float fin_sweep;
  // Engines
  EngineMount mount;
  uint8_t engines;  // 2 or 4 when mounted on wing/fuselage
  float eng_len;
  float eng_radius;
  float eng_span_frac[2];  // spanwise stations (fraction of half-span)
  float prop_radius;       // 0 = jet
  bool nose_prop;
  bool helicopter;
};

// clang-format off
constexpr ShapeSpec kSpecs[static_cast<size_t>(Family::kCount)] = {
  // Narrowbody — A320 / 737
  {37.6f, 1.98f, 6.0f, 11.0f, 0.22f, 0.60f, 3,
   35.8f, 6.5f, 1.6f, 7.5f, 1.6f, 0.36f, -0.55f,
   12.4f, 4.0f, 1.5f, 3.4f, false,
   6.3f, 5.8f, 2.2f, 4.8f,
   EngineMount::kUnderWing, 2, 4.3f, 1.05f, {0.34f, 0.0f}, 0.0f, false, false},
  // Widebody twin — 777 / A350 / 787
  {66.0f, 3.10f, 8.5f, 17.0f, 0.18f, 0.60f, 3,
   63.0f, 12.0f, 2.6f, 15.0f, 3.0f, 0.36f, -0.55f,
   21.5f, 7.0f, 2.4f, 6.5f, false,
   10.5f, 10.0f, 3.3f, 8.0f,
   EngineMount::kUnderWing, 2, 7.3f, 1.90f, {0.32f, 0.0f}, 0.0f, false, false},
  // Quad jet — 747 / A380 / A340
  {70.7f, 3.25f, 9.0f, 18.0f, 0.18f, 0.60f, 3,
   68.4f, 15.0f, 3.5f, 17.0f, 3.0f, 0.33f, -0.55f,
   22.0f, 8.0f, 2.6f, 7.0f, false,
   11.5f, 11.0f, 3.5f, 9.0f,
   EngineMount::kUnderWing, 4, 5.8f, 1.35f, {0.27f, 0.47f}, 0.0f, false, false},
  // Regional rear-engine jet, T-tail — CRJ / ERJ / MD-80
  {36.2f, 1.35f, 4.5f, 8.5f, 0.25f, 0.50f, 3,
   24.9f, 4.6f, 1.3f, 5.0f, 1.0f, 0.44f, -0.60f,
   8.5f, 2.4f, 1.2f, 2.2f, true,
   4.2f, 5.0f, 3.2f, 4.0f,
   EngineMount::kRearFuselage, 2, 4.5f, 0.75f, {0.0f, 0.0f}, 0.0f, false, false},
  // Business jet, T-tail — Citation / Challenger / Gulfstream
  {20.9f, 1.15f, 3.6f, 6.0f, 0.25f, 0.55f, 3,
   19.6f, 3.6f, 1.2f, 3.0f, 0.9f, 0.42f, -0.65f,
   6.2f, 1.9f, 1.0f, 1.8f, true,
   3.2f, 3.8f, 2.4f, 3.0f,
   EngineMount::kRearFuselage, 2, 3.4f, 0.60f, {0.0f, 0.0f}, 0.0f, false, false},
  // Turboprop, high wing, T-tail — ATR 72 / Dash 8
  {27.2f, 1.40f, 3.4f, 7.5f, 0.25f, 0.75f, 3,
   27.1f, 2.6f, 1.4f, 0.4f, 0.4f, 0.40f, 0.95f,
   7.3f, 2.0f, 1.2f, 1.0f, true,
   4.2f, 4.8f, 2.4f, 3.0f,
   EngineMount::kUnderWing, 2, 4.2f, 0.65f, {0.30f, 0.0f}, 1.95f, false, false},
  // Light twin, low wing — DA42 / Baron
  {9.5f, 0.65f, 1.6f, 3.6f, 0.25f, 0.30f, 5,
   13.0f, 1.7f, 1.1f, 0.1f, 0.6f, 0.37f, -0.60f,
   4.2f, 1.0f, 0.7f, 0.3f, false,
   1.6f, 1.4f, 0.8f, 0.8f,
   EngineMount::kUnderWing, 2, 2.2f, 0.35f, {0.28f, 0.0f}, 0.95f, false, false},
  // Light single, high wing — Cessna 172 / Caravan
  {8.3f, 0.62f, 1.4f, 3.4f, 0.20f, 0.35f, 5,
   11.0f, 1.6f, 1.4f, 0.0f, 0.3f, 0.34f, 1.00f,
   3.4f, 1.1f, 0.8f, 0.3f, false,
   1.6f, 1.5f, 0.8f, 1.0f,
   EngineMount::kNone, 0, 0.0f, 0.0f, {0.0f, 0.0f}, 0.95f, true, false},
  // Light single, low wing — SR22 / PA-28 / PC-12
  {8.0f, 0.65f, 1.6f, 3.2f, 0.20f, 0.30f, 5,
   11.7f, 1.7f, 0.9f, 0.2f, 0.5f, 0.33f, -0.65f,
   3.8f, 1.0f, 0.7f, 0.3f, false,
   1.5f, 1.4f, 0.8f, 0.9f,
   EngineMount::kNone, 0, 0.0f, 0.0f, {0.0f, 0.0f}, 0.95f, true, false},
  // Helicopter — H135 / AW139
  {10.2f, 1.10f, 1.6f, 5.8f, 0.12f, 0.25f, 5,
   0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
   2.2f, 0.6f, 0.4f, 0.2f, false,
   1.3f, 1.0f, 0.6f, 0.6f,
   EngineMount::kNone, 0, 0.0f, 0.0f, {0.0f, 0.0f}, 0.0f, false, true},
};
// clang-format on

constexpr const char* kFamilyLabels[static_cast<size_t>(Family::kCount)] = {
    "Narrowbody jet", "Widebody jet",   "Four-engine jet", "Regional jet",
    "Business jet",   "Turboprop",      "Light twin",      "Light aircraft",
    "Light aircraft", "Helicopter",
};

// ---- Type designator -> family -------------------------------------------

struct TypeRule {
  const char* pattern;  // exact ICAO designator, or prefix ending in '*'
  Family family;
};

// First match wins, so specific codes go before broad prefixes.
constexpr TypeRule kTypeRules[] = {
    // Helicopters that would otherwise hit airliner prefixes.
    {"A109", Family::kHelicopter}, {"A119", Family::kHelicopter},
    {"A139", Family::kHelicopter}, {"A169", Family::kHelicopter},
    {"A189", Family::kHelicopter}, {"AS3*", Family::kHelicopter},
    {"AS5*", Family::kHelicopter}, {"AS6*", Family::kHelicopter},
    {"EC*", Family::kHelicopter},  {"H1*", Family::kHelicopter},
    {"H60", Family::kHelicopter},  {"R22", Family::kHelicopter},
    {"R44", Family::kHelicopter},  {"R66", Family::kHelicopter},
    {"B06", Family::kHelicopter},  {"B407", Family::kHelicopter},
    {"B412", Family::kHelicopter}, {"B429", Family::kHelicopter},
    {"S76", Family::kHelicopter},  {"S92", Family::kHelicopter},
    {"NH90", Family::kHelicopter}, {"MI8", Family::kHelicopter},
    {"UH1", Family::kHelicopter},  {"BK17", Family::kHelicopter},

    // Four engines.
    {"A388", Family::kQuadJet}, {"A34*", Family::kQuadJet},
    {"B74*", Family::kQuadJet}, {"IL96", Family::kQuadJet},
    {"A124", Family::kQuadJet}, {"C17", Family::kQuadJet},
    {"B52", Family::kQuadJet},  {"A400", Family::kTurboprop},
    {"C130", Family::kTurboprop}, {"C30J", Family::kTurboprop},

    // Widebody twins.
    {"A30*", Family::kWidebody}, {"A31*", Family::kNarrowbody},
    {"A33*", Family::kWidebody}, {"A35*", Family::kWidebody},
    {"B76*", Family::kWidebody}, {"B77*", Family::kWidebody},
    {"B78*", Family::kWidebody}, {"K35*", Family::kQuadJet},

    // Narrowbodies (underwing engines).
    {"A2*", Family::kNarrowbody},  {"A32*", Family::kNarrowbody},
    {"B73*", Family::kNarrowbody}, {"B3*", Family::kNarrowbody},
    {"B75*", Family::kNarrowbody}, {"BCS*", Family::kNarrowbody},
    {"E17*", Family::kNarrowbody}, {"E19*", Family::kNarrowbody},
    {"E29*", Family::kNarrowbody}, {"E75*", Family::kNarrowbody},
    {"E2*", Family::kNarrowbody},  {"SU95", Family::kNarrowbody},
    {"C919", Family::kNarrowbody}, {"B46*", Family::kNarrowbody},

    // Rear-engine regional jets.
    {"CRJ*", Family::kRegionalRearJet}, {"E135", Family::kRegionalRearJet},
    {"E145", Family::kRegionalRearJet}, {"E35L", Family::kBizJet},
    {"MD8*", Family::kRegionalRearJet}, {"MD9*", Family::kRegionalRearJet},
    {"B712", Family::kRegionalRearJet}, {"F100", Family::kRegionalRearJet},
    {"F70", Family::kRegionalRearJet},  {"DC9*", Family::kRegionalRearJet},

    // Business jets.
    {"C25*", Family::kBizJet}, {"C5*", Family::kBizJet},
    {"C6*", Family::kBizJet},  {"C68A", Family::kBizJet},
    {"C7*", Family::kBizJet},  {"CL*", Family::kBizJet},
    {"GL*", Family::kBizJet},  {"G28*", Family::kBizJet},
    {"FA*", Family::kBizJet},  {"F2TH", Family::kBizJet},
    {"F900", Family::kBizJet}, {"LJ*", Family::kBizJet},
    {"E50P", Family::kBizJet}, {"E55P", Family::kBizJet},
    {"E545", Family::kBizJet}, {"E550", Family::kBizJet},
    {"PC24", Family::kBizJet}, {"H25*", Family::kBizJet},
    {"HDJT", Family::kBizJet}, {"SF50", Family::kBizJet},
    {"PRM1", Family::kBizJet}, {"BE40", Family::kBizJet},

    // Turboprop airliners.
    {"AT4*", Family::kTurboprop}, {"AT7*", Family::kTurboprop},
    {"DH8*", Family::kTurboprop}, {"SF34", Family::kTurboprop},
    {"D328", Family::kTurboprop}, {"JS4*", Family::kTurboprop},
    {"B190", Family::kTurboprop}, {"DHC6", Family::kTurboprop},
    {"D228", Family::kTurboprop}, {"L410", Family::kTurboprop},
    {"BE20", Family::kTurboprop}, {"BE9L", Family::kTurboprop},
    {"BE35", Family::kLightLowWing},

    // Light twins.
    {"DA42", Family::kLightTwin}, {"DA62", Family::kLightTwin},
    {"BE58", Family::kLightTwin}, {"BE55", Family::kLightTwin},
    {"PA34", Family::kLightTwin}, {"PA44", Family::kLightTwin},
    {"P68", Family::kLightTwin},  {"C310", Family::kLightTwin},
    {"C340", Family::kLightTwin}, {"P06T", Family::kLightTwin},

    // Light singles.
    {"C15*", Family::kLightHighWing}, {"C17*", Family::kLightHighWing},
    {"C18*", Family::kLightHighWing}, {"C20*", Family::kLightHighWing},
    {"C208", Family::kLightHighWing}, {"PC6*", Family::kLightHighWing},
    {"P28*", Family::kLightLowWing},  {"PA*", Family::kLightLowWing},
    {"SR2*", Family::kLightLowWing},  {"DA4*", Family::kLightLowWing},
    {"DA2*", Family::kLightLowWing},  {"PC12", Family::kLightLowWing},
    {"TBM*", Family::kLightLowWing},  {"BE3*", Family::kLightLowWing},
    {"M20*", Family::kLightLowWing},  {"RV*", Family::kLightLowWing},
};

bool matches(const char* pattern, const char* type) {
  const size_t n = strlen(pattern);
  if (n > 0 && pattern[n - 1] == '*') {
    return strncmp(pattern, type, n - 1) == 0;
  }
  return strcmp(pattern, type) == 0;
}

Family familyForCategory(const char* category) {
  if (category == nullptr || category[0] != 'A') {
    return Family::kNarrowbody;
  }
  switch (category[1]) {
    case '1':
      return Family::kLightLowWing;
    case '2':
      return Family::kBizJet;
    case '5':
      return Family::kWidebody;
    case '7':
      return Family::kHelicopter;
    default:
      return Family::kNarrowbody;
  }
}

// ---- Mesh building ----------------------------------------------------------

class Builder {
 public:
  explicit Builder(Mesh* mesh) : m_(mesh) {
    m_->vert_count = 0;
    m_->tri_count = 0;
    m_->spinner_count = 0;
  }

  uint16_t vert(float x, float y, float z) {
    if (m_->vert_count >= kMaxVerts) {
      return static_cast<uint16_t>(m_->vert_count - 1);
    }
    m_->verts[m_->vert_count] = {x, y, z};
    return static_cast<uint16_t>(m_->vert_count++);
  }

  void tri(uint16_t a, uint16_t b, uint16_t c, Part part) {
    if (m_->tri_count >= kMaxTris) {
      return;
    }
    m_->tris[m_->tri_count++] = {a, b, c, part};
  }

  void quad(uint16_t a, uint16_t b, uint16_t c, uint16_t d, Part part) {
    tri(a, b, c, part);
    tri(a, c, d, part);
  }

  void spinner(const Spinner& s) {
    if (m_->spinner_count < kMaxSpinners) {
      m_->spinners[m_->spinner_count++] = s;
    }
  }

  /** Box-section lifting surface pair (wing or tailplane), mirrored left/right. */
  void surfacePair(float x_le_root, float y_root, float z_root, float root_chord,
                   float tip_chord, float half_span, float sweep,
                   float dihedral, float thickness, Part part) {
    for (int side = -1; side <= 1; side += 2) {
      const float s = static_cast<float>(side);
      const float x_le_tip = x_le_root - sweep;
      const float z_tip = z_root + dihedral;
      const float hr = root_chord * thickness * 0.5f;
      const float ht = tip_chord * thickness * 0.5f;
      // Top: root LE, root TE, tip TE, tip LE; then the same underneath.
      const uint16_t rlt = vert(x_le_root, s * y_root, z_root + hr);
      const uint16_t rtt = vert(x_le_root - root_chord, s * y_root, z_root + hr * 0.3f);
      const uint16_t ttt = vert(x_le_tip - tip_chord, s * half_span, z_tip + ht * 0.3f);
      const uint16_t tlt = vert(x_le_tip, s * half_span, z_tip + ht);
      const uint16_t rlb = vert(x_le_root, s * y_root, z_root - hr);
      const uint16_t rtb = vert(x_le_root - root_chord, s * y_root, z_root - hr * 0.3f);
      const uint16_t ttb = vert(x_le_tip - tip_chord, s * half_span, z_tip - ht * 0.3f);
      const uint16_t tlb = vert(x_le_tip, s * half_span, z_tip - ht);
      quad(rlt, rtt, ttt, tlt, part);  // top
      quad(rlb, rtb, ttb, tlb, part);  // bottom
      quad(rlt, tlt, tlb, rlb, part);  // leading edge
      quad(rtt, ttt, ttb, rtb, part);  // trailing edge
      quad(tlt, ttt, ttb, tlb, part);  // tip
    }
  }

  /** Vertical fin rising from (x_le_root, z_root). */
  void fin(float x_le_root, float z_root, float root_chord, float tip_chord,
           float height, float sweep, float thickness, Part part) {
    const float x_le_tip = x_le_root - sweep;
    const float z_tip = z_root + height;
    const float tr = root_chord * thickness * 0.5f;
    const float tt = tip_chord * thickness * 0.5f;
    const uint16_t rl_r = vert(x_le_root, tr, z_root);
    const uint16_t rt_r = vert(x_le_root - root_chord, tr * 0.3f, z_root);
    const uint16_t tt_r = vert(x_le_tip - tip_chord, tt * 0.3f, z_tip);
    const uint16_t tl_r = vert(x_le_tip, tt, z_tip);
    const uint16_t rl_l = vert(x_le_root, -tr, z_root);
    const uint16_t rt_l = vert(x_le_root - root_chord, -tr * 0.3f, z_root);
    const uint16_t tt_l = vert(x_le_tip - tip_chord, -tt * 0.3f, z_tip);
    const uint16_t tl_l = vert(x_le_tip, -tt, z_tip);
    quad(rl_r, rt_r, tt_r, tl_r, part);
    quad(rl_l, rt_l, tt_l, tl_l, part);
    quad(rl_r, tl_r, tl_l, rl_l, part);
    quad(rt_r, tt_r, tt_l, rt_l, part);
    quad(tl_r, tt_r, tt_l, tl_l, part);
  }

  /** Hexagonal nacelle; front face is the dark intake. */
  void nacelle(float x_front, float y, float z, float length, float radius) {
    constexpr int kSeg = 6;
    const uint16_t front_c = vert(x_front, y, z);
    const uint16_t rear_c = vert(x_front - length, y, z);
    uint16_t front[kSeg];
    uint16_t rear[kSeg];
    for (int k = 0; k < kSeg; ++k) {
      const float a = (static_cast<float>(k) + 0.5f) * 6.2831853f / kSeg;
      front[k] = vert(x_front, y + radius * cosf(a), z + radius * sinf(a));
      rear[k] = vert(x_front - length, y + radius * 0.7f * cosf(a),
                     z + radius * 0.7f * sinf(a));
    }
    for (int k = 0; k < kSeg; ++k) {
      const int n = (k + 1) % kSeg;
      quad(front[k], front[n], rear[n], rear[k], Part::kEngine);
      tri(front_c, front[k], front[n], Part::kCockpit);
      tri(rear_c, rear[n], rear[k], Part::kEngine);
    }
  }

  /** Axis-aligned box (helicopter skids). */
  void box(float cx, float cy, float cz, float sx, float sy, float sz, Part part) {
    uint16_t v[8];
    for (int i = 0; i < 8; ++i) {
      v[i] = vert(cx + ((i & 1) ? sx : -sx) * 0.5f, cy + ((i & 2) ? sy : -sy) * 0.5f,
                  cz + ((i & 4) ? sz : -sz) * 0.5f);
    }
    quad(v[0], v[1], v[3], v[2], part);
    quad(v[4], v[5], v[7], v[6], part);
    quad(v[0], v[1], v[5], v[4], part);
    quad(v[2], v[3], v[7], v[6], part);
    quad(v[0], v[2], v[6], v[4], part);
    quad(v[1], v[3], v[7], v[5], part);
  }

 private:
  Mesh* m_;
};

/** Fuselage centre-line height and radius at a fraction t (0 = nose, 1 = tail). */
void fuselageProfile(const ShapeSpec& s, float t, float* zc, float* r) {
  const float tn = s.nose_len / s.length;
  const float tt = s.tail_len / s.length;
  *zc = 0.0f;
  if (t < tn) {
    const float u = 1.0f - t / tn;
    *r = s.radius * sqrtf(fmaxf(0.0f, 1.0f - u * u));
    *zc = -0.12f * s.radius * u;  // nose sits a little low
  } else if (t > 1.0f - tt) {
    const float u = (t - (1.0f - tt)) / tt;
    *r = s.radius * (1.0f - u * (1.0f - s.tail_end_ratio));
    *zc = s.radius * s.tail_up * u * sqrtf(u);
  } else {
    *r = s.radius;
  }
}

float xAt(const ShapeSpec& s, float t) { return s.length * (0.5f - t); }

void buildFuselage(const ShapeSpec& s, Builder& b) {
  constexpr int kRing = 8;
  const float tn = s.nose_len / s.length;
  const float tt = s.tail_len / s.length;
  const float stations[] = {
      tn * 0.12f, tn * 0.32f, tn * 0.55f, tn * 0.78f, tn,
      0.5f,
      1.0f - tt,  1.0f - tt * 0.6f, 1.0f - tt * 0.25f, 1.0f,
  };
  constexpr int kStations = sizeof(stations) / sizeof(stations[0]);
  // Windscreen between these station indices (nose stations 1..3).
  const int canopy_from = s.helicopter ? 0 : 1;
  const int canopy_to = 3;

  uint16_t rings[kStations][kRing];
  for (int i = 0; i < kStations; ++i) {
    float zc = 0.0f;
    float r = 0.0f;
    fuselageProfile(s, stations[i], &zc, &r);
    const float x = xAt(s, stations[i]);
    for (int k = 0; k < kRing; ++k) {
      const float a = (static_cast<float>(k) + 0.5f) * 6.2831853f / kRing;
      rings[i][k] = b.vert(x, r * cosf(a), zc + r * 1.05f * sinf(a));
    }
  }

  float zc0 = 0.0f;
  float r0 = 0.0f;
  fuselageProfile(s, 0.0f, &zc0, &r0);
  const uint16_t nose = b.vert(s.length * 0.5f, 0.0f, zc0);
  for (int k = 0; k < kRing; ++k) {
    b.tri(nose, rings[0][k], rings[0][(k + 1) % kRing], Part::kFuselage);
  }

  auto isCanopy = [&](int station, int seg) {
    if (station < canopy_from || station >= canopy_to) {
      return false;
    }
    // Segments 0..2 are the upper three; a bubble canopy adds the sides.
    if (s.canopy_segments >= 5) {
      return seg <= 3 || seg == 7;
    }
    return seg <= 2;
  };

  for (int i = 0; i + 1 < kStations; ++i) {
    for (int k = 0; k < kRing; ++k) {
      const int n = (k + 1) % kRing;
      const Part part = isCanopy(i, k) ? Part::kCockpit : Part::kFuselage;
      b.quad(rings[i][k], rings[i][n], rings[i + 1][n], rings[i + 1][k], part);
    }
  }

  float zc_end = 0.0f;
  float r_end = 0.0f;
  fuselageProfile(s, 1.0f, &zc_end, &r_end);
  const uint16_t tail = b.vert(-s.length * 0.5f, 0.0f, zc_end);
  for (int k = 0; k < kRing; ++k) {
    b.tri(tail, rings[kStations - 1][(k + 1) % kRing], rings[kStations - 1][k],
          Part::kFuselage);
  }
}

/** Leading-edge x and height of the wing at spanwise distance y from the centre line. */
void wingStation(const ShapeSpec& s, float wing_root_y, float y, float* x_le,
                 float* z) {
  const float half = s.wing_span * 0.5f;
  const float u = (y - wing_root_y) / (half - wing_root_y);
  const float x_root = xAt(s, s.wing_pos);
  *x_le = x_root - s.wing_sweep * u;
  *z = s.wing_z * s.radius + s.wing_dihedral * u;
}

}  // namespace

const char* familyLabel(Family family) {
  const size_t i = static_cast<size_t>(family);
  return i < static_cast<size_t>(Family::kCount) ? kFamilyLabels[i] : "Aircraft";
}

Family familyFor(const char* icao_type, const char* category) {
  if (icao_type != nullptr && icao_type[0] != '\0') {
    for (const TypeRule& rule : kTypeRules) {
      if (matches(rule.pattern, icao_type)) {
        return rule.family;
      }
    }
  }
  return familyForCategory(category);
}

void buildMesh(Family family, Mesh* out) {
  const ShapeSpec& s = kSpecs[static_cast<size_t>(family)];
  Builder b(out);

  buildFuselage(s, b);

  // Main wing: root sits inside the fuselage at ~80% radius so no gap shows.
  const float wing_root_y = s.radius * 0.8f;
  if (s.wing_span > 0.0f) {
    b.surfacePair(xAt(s, s.wing_pos), wing_root_y, s.wing_z * s.radius,
                  s.wing_root_chord, s.wing_tip_chord, s.wing_span * 0.5f,
                  s.wing_sweep, s.wing_dihedral, 0.12f, Part::kWing);
  }

  // Vertical fin, its root trailing edge at the tail.
  const float fin_le_x = -s.length * 0.5f + s.fin_root * 1.05f;
  float fin_zc = 0.0f;
  float fin_r = 0.0f;
  fuselageProfile(s, 0.5f - (fin_le_x - s.fin_root * 0.5f) / s.length, &fin_zc,
                  &fin_r);
  const float fin_z = fin_zc + fin_r * 0.7f;
  b.fin(fin_le_x, fin_z, s.fin_root, s.fin_tip, s.fin_height, s.fin_sweep, 0.14f,
        Part::kFin);

  // Horizontal stabiliser: on top of the fin (T-tail) or on the tail cone.
  if (s.hs_span > 0.0f) {
    if (s.t_tail) {
      const float x = fin_le_x - s.fin_sweep + s.hs_root * 0.15f;
      b.surfacePair(x, 0.0f, fin_z + s.fin_height, s.hs_root, s.hs_tip,
                    s.hs_span * 0.5f, s.hs_sweep, 0.0f, 0.1f, Part::kTail);
    } else {
      const float x = -s.length * 0.5f + s.hs_root * 1.15f;
      float zc = 0.0f;
      float r = 0.0f;
      fuselageProfile(s, 0.5f - (x - s.hs_root * 0.5f) / s.length, &zc, &r);
      b.surfacePair(x, r * 0.6f, zc, s.hs_root, s.hs_tip, s.hs_span * 0.5f,
                    s.hs_sweep, s.hs_span * 0.03f, 0.1f, Part::kTail);
    }
  }

  // Engines.
  if (s.mount == EngineMount::kUnderWing) {
    const int per_side = s.engines >= 4 ? 2 : 1;
    for (int side = -1; side <= 1; side += 2) {
      for (int e = 0; e < per_side; ++e) {
        const float y = s.eng_span_frac[e] * s.wing_span * 0.5f;
        float x_le = 0.0f;
        float z_wing = 0.0f;
        wingStation(s, wing_root_y, y, &x_le, &z_wing);
        const bool prop = s.prop_radius > 0.0f;
        // Jets hang forward and below; turboprop nacelles sit on the wing.
        const float x_front = x_le + s.eng_len * (prop ? 0.35f : 0.55f);
        const float z = z_wing - s.eng_radius * (prop ? 0.35f : 1.15f);
        b.nacelle(x_front, side * y, z, s.eng_len, s.eng_radius);
        if (prop) {
          b.spinner({{x_front + 0.15f, side * y, z}, 0, 4, s.prop_radius,
                     s.prop_radius * 0.16f, side > 0 ? 3.0f : -3.0f});
        }
      }
    }
  } else if (s.mount == EngineMount::kRearFuselage) {
    const float x_front = -s.length * 0.5f + s.tail_len * 0.95f + s.eng_len * 0.2f;
    float zc = 0.0f;
    float r = 0.0f;
    fuselageProfile(s, 0.5f - (x_front - s.eng_len * 0.5f) / s.length, &zc, &r);
    for (int side = -1; side <= 1; side += 2) {
      b.nacelle(x_front, side * (r + s.eng_radius * 1.25f), zc + r * 0.35f,
                s.eng_len, s.eng_radius);
    }
  }

  if (s.nose_prop) {
    b.spinner({{s.length * 0.5f + 0.1f, 0.0f, 0.0f}, 0, 2, s.prop_radius,
               s.prop_radius * 0.14f, 3.0f});
  }

  if (s.helicopter) {
    // Mast + main rotor, tail rotor, skids.
    const float mast_z = s.radius * 1.15f + 0.35f;
    b.box(s.length * 0.08f, 0.0f, s.radius * 1.1f, 0.5f, 0.35f, 0.6f, Part::kEngine);
    b.spinner({{s.length * 0.08f, 0.0f, mast_z}, 2, 4, s.length * 0.5f, 0.32f, 0.9f});
    float zc = 0.0f;
    float r = 0.0f;
    fuselageProfile(s, 0.97f, &zc, &r);
    b.spinner({{-s.length * 0.5f + 0.4f, 0.35f, zc + 0.5f}, 1, 2, 0.85f, 0.18f, 4.0f});
    for (int side = -1; side <= 1; side += 2) {
      b.box(s.length * 0.05f, side * s.radius * 0.95f, -s.radius * 1.35f,
            s.length * 0.48f, 0.12f, 0.12f, Part::kGear);
      b.box(s.length * 0.16f, side * s.radius * 0.8f, -s.radius * 1.05f, 0.12f,
            0.12f, s.radius * 0.6f, Part::kGear);
      b.box(-s.length * 0.06f, side * s.radius * 0.8f, -s.radius * 1.05f, 0.12f,
            0.12f, s.radius * 0.6f, Part::kGear);
    }
  }

  float r2 = 0.0f;
  for (size_t i = 0; i < out->vert_count; ++i) {
    const Vec3& v = out->verts[i];
    r2 = fmaxf(r2, v.x * v.x + v.y * v.y + v.z * v.z);
  }
  float bound = sqrtf(r2);
  for (size_t i = 0; i < out->spinner_count; ++i) {
    const Spinner& sp = out->spinners[i];
    const float hub = sqrtf(sp.hub.x * sp.hub.x + sp.hub.y * sp.hub.y +
                            sp.hub.z * sp.hub.z);
    bound = fmaxf(bound, hub + sp.radius);
  }
  out->bound_radius = bound > 0.0f ? bound : 1.0f;
}

}  // namespace ui::models
