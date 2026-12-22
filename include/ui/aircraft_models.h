#pragma once

#include <cstddef>
#include <cstdint>

namespace ui::models {

/** Model space: x = forward (nose), y = right wing, z = up. Units: metres. */
struct Vec3 {
  float x;
  float y;
  float z;
};

/** Surface groups; each gets its own base colour when rendered. */
enum class Part : uint8_t {
  kFuselage,
  kWing,
  kTail,
  kFin,      // vertical fin — painted in an accent ("livery") colour
  kEngine,
  kCockpit,  // windscreen / intake: dark
  kRotor,    // propeller or rotor blades (spun by the renderer)
  kGear,     // helicopter skids
};

struct Tri {
  uint16_t a;
  uint16_t b;
  uint16_t c;
  Part part;
};

constexpr size_t kMaxVerts = 420;
constexpr size_t kMaxTris = 720;

/** A spinning disc of blades (propeller or rotor), rebuilt every frame. */
struct Spinner {
  Vec3 hub;
  /** Spin axis: 0 = x (propeller), 2 = z (helicopter main rotor), 1 = y (tail rotor). */
  uint8_t axis;
  uint8_t blades;
  float radius;
  float chord;
  /** Revolutions per second shown on screen (kept low so blades read as blades). */
  float rps;
};

constexpr size_t kMaxSpinners = 4;

struct Mesh {
  Vec3 verts[kMaxVerts];
  Tri tris[kMaxTris];
  size_t vert_count = 0;
  size_t tri_count = 0;
  Spinner spinners[kMaxSpinners];
  size_t spinner_count = 0;
  /** Radius of a sphere around the origin enclosing the static mesh. */
  float bound_radius = 1.0f;
};

enum class Family : uint8_t {
  kNarrowbody,
  kWidebody,
  kQuadJet,
  kRegionalRearJet,
  kBizJet,
  kTurboprop,
  kLightTwin,
  kLightHighWing,
  kLightLowWing,
  kHelicopter,
  kCount,
};

/** Short human-readable label, e.g. "Narrowbody jet". */
const char* familyLabel(Family family);

/**
 * Pick a model family from the ICAO type designator (e.g. "A20N", "B77W") and
 * fall back to the ADS-B emitter category ("A1".."A7") when the type is unknown.
 */
Family familyFor(const char* icao_type, const char* category);

/** Build the low-poly mesh for a family into `out` (static parts only). */
void buildMesh(Family family, Mesh* out);

}  // namespace ui::models
