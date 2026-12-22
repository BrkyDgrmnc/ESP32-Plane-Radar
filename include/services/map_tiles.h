#pragma once

#include <cstddef>
#include <cstdint>

namespace services::map {

/**
 * Background map for the radar, built from OpenStreetMap raster tiles.
 *
 * The radar centre is fixed, so each range preset needs one 240x240 picture.
 * It is built once — tiles downloaded, decoded, reduced to a few radar-theme
 * colours (water, roads) — and stored in flash as RGB332, the radar frame's
 * own pixel format, so drawing it is a plain copy. A stored map is reused until
 * the location changes.
 */

constexpr int kMapSize = 240;
constexpr size_t kMapBytes = static_cast<size_t>(kMapSize) * kMapSize;

/** Mount the flash filesystem. Call once from setup(). */
void init();

/**
 * Build at most one missing map (current range first). Blocking (a few
 * seconds while building); call from the background network task.
 */
void update();

/** True when the map for this range preset is stored for the current location. */
bool ready(uint8_t preset);

/** Copy the stored RGB332 map for `preset` into dst (kMapBytes). */
bool load(uint8_t preset, uint8_t* dst);

/** Changes whenever a map is added or the stored set is invalidated. */
uint32_t version();

}  // namespace services::map
