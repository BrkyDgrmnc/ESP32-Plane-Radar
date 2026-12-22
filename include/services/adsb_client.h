#pragma once

#include <cstddef>
#include <climits>
#include <cstdint>

namespace services::adsb {

struct Aircraft {
  float lat;
  float lon;
  float nose_deg;
  float track_deg;
  float gs_knots;
  /** Age of the position fix at fetch time (ms), from the feed's seen_pos.
   *  Added to the elapsed time when dead-reckoning so the drawn position
   *  reflects the estimated current location, not the already-stale fix. */
  uint32_t pos_age_ms;
  char callsign[9];
  char type[5];
  char alt[12];
  /** ICAO 24-bit address (stable id across fetches), e.g. "a52736". */
  char hex[7];
  /** Registration, e.g. "N431DX". */
  char reg[9];
  /** Long type name from the feed, e.g. "AIRBUS A-330-900" (truncated). */
  char desc[25];
  /** ADS-B emitter category, e.g. "A3" (empty if unknown). */
  char category[3];
  /** Barometric altitude in feet; kAltitudeUnknown if not reported. */
  int32_t alt_ft;
  bool on_ground;
  /** Vertical rate in ft/min (0 if not reported). */
  float vrate_fpm;
  /** Bank angle in degrees (right wing down positive); 0 if not reported. */
  float roll_deg;
};

constexpr int32_t kAltitudeUnknown = INT32_MIN;

constexpr size_t kMaxAircraft = 64;

/** Create the internal lock. Call once before any fetch/snapshot. */
void init();

/**
 * Copy the current aircraft into `out` (up to `max_out`) and report the fetch
 * timestamp, all under a lock — safe to call from a different thread than the
 * one running fetchUpdate(). Returns the number copied.
 */
size_t snapshotAircraft(Aircraft* out, size_t max_out,
                        unsigned long* out_last_update_ms);

size_t aircraftCount();
const Aircraft* aircraftList();

/**
 * millis() timestamp of the last successful fetch (0 before the first). The
 * stored lat/lon are the values as of this time; callers can dead-reckon
 * newer positions from track_deg/gs_knots and the elapsed time.
 */
unsigned long lastUpdateMs();

/** Hook invoked during long HTTP I/O (e.g. wifiLoop). Optional. */
using PollFn = void (*)();
void setPollFn(PollFn fn);

/** Fetch aircraft within fetch_radius_km of center_lat/lon from adsb.fi. */
bool fetchUpdate(double center_lat, double center_lon, float fetch_radius_km);

}  // namespace services::adsb
