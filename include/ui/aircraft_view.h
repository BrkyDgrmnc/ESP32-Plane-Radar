#pragma once

namespace ui::aircraft_view {

/**
 * Close-up 3D view of one aircraft: a low-poly model of its type, slowly
 * turning and posed with the aircraft's real climb/descent and bank, plus
 * callsign, type, altitude, speed, vertical rate and distance.
 */

/**
 * Open the view on the aircraft nearest to the radar centre. Returns false
 * (and stays closed) if its working memory can't be allocated.
 */
bool enter();

/** Move to the next aircraft, ordered by distance (wraps around). */
void next();

/** Leave the view and release its frame buffer. */
void exit();

/** Draw one frame; call continuously while the view is open. */
void render();

#ifdef PLANE_RADAR_DEBUG_SERIAL
/** Development aid: write the last frame to Serial as raw pixels. */
void debugDumpFrame();
/** Development aid: cycle a forced model family (then back to automatic). */
void debugCycleFamily();
#endif

}  // namespace ui::aircraft_view
