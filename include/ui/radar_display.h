#pragma once

namespace ui {

/** Draw the static sonar/radar grid (black disc, green overlay, labels). */
void radarDisplayDraw();

/** Redraw aircraft only (blits cached grid; no full-screen clear). */
void radarDisplayRefreshAircraft();

/** Free the radar frame buffer (re-created on the next draw). */
void radarDisplayReleaseFrame();

#ifdef PLANE_RADAR_DEBUG_SERIAL
/** Development aid: write the radar frame to Serial as raw pixels. */
void radarDisplayDebugDump();
#endif

}  // namespace ui
