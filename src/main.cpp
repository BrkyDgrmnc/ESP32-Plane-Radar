/**
 * Plane Radar — WiFi setup, then radar UI on the round GC9A01 display.
 *
 * BOOT button: tap = next range (radar) / next aircraft (3D view);
 * double tap = 3D view of the nearest aircraft / back to the radar;
 * hold 3 s = reset WiFi.
 */

#include <Arduino.h>
#include <WiFi.h>

#include "config.h"
#include "hardware/display.h"
#include "services/adsb_client.h"
#include "services/map_tiles.h"
#include "services/radar_location.h"
#include "services/wifi_setup.h"
#include "ui/aircraft_view.h"
#include "ui/radar_display.h"
#include "ui/radar_range.h"
#include "ui/status_screens.h"

namespace {

enum class Screen { kRadar, kAircraft3d };

Screen g_screen = Screen::kRadar;
bool g_radar_visible = false;
unsigned long g_wifi_down_since = 0;
unsigned long g_last_reconnect_ms = 0;
unsigned long g_last_redraw_ms = 0;
uint8_t g_taps_pending = 0;
unsigned long g_last_tap_ms = 0;

void showRadarIfConnected() {
  if (WiFi.status() != WL_CONNECTED) {
    g_radar_visible = false;
    return;
  }
  ui::radarDisplayDraw();
  g_radar_visible = true;
}

void onRangeTap() {
  ui::radar::rangeNext();
  char range_label[12];
  ui::radar::formatCurrentRing3Label(range_label, sizeof(range_label));
  Serial.printf("Range: %s (outer ~%.0f km)\n", range_label,
                ui::radar::rangeCurrent().outer_km);

  if (g_radar_visible && WiFi.status() == WL_CONNECTED) {
    ui::radarDisplayDraw();
  }
}

void enterAircraftView() {
  if (!g_radar_visible || WiFi.status() != WL_CONNECTED) {
    return;
  }
  // Hand the radar's frame buffer back to the heap; the radar re-creates it
  // when it draws again.
  ui::radarDisplayReleaseFrame();
  if (ui::aircraft_view::enter()) {
    g_screen = Screen::kAircraft3d;
    g_last_redraw_ms = 0;
  } else {
    showRadarIfConnected();
  }
}

void leaveAircraftView() {
  ui::aircraft_view::exit();
  g_screen = Screen::kRadar;
  showRadarIfConnected();
}

void onSingleTap() {
  if (g_screen == Screen::kAircraft3d) {
    ui::aircraft_view::next();
  } else {
    onRangeTap();
  }
}

void onDoubleTap() {
  if (g_screen == Screen::kAircraft3d) {
    leaveAircraftView();
  } else {
    enterAircraftView();
  }
}

#ifdef PLANE_RADAR_DEBUG_SERIAL
/** Development aid: 't' = tap, 'd' = double tap, 'p' = dump the 3D frame. */
void handleDebugSerial() {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == 't') {
      onSingleTap();
    } else if (c == 'd') {
      onDoubleTap();
    } else if (c == 'p' && g_screen == Screen::kAircraft3d) {
      ui::aircraft_view::debugDumpFrame();
    } else if (c == 'f') {
      ui::aircraft_view::debugCycleFamily();
    } else if (c == 'r' && g_screen == Screen::kRadar) {
      ui::radarDisplayDebugDump();
    }
  }
}
#endif

void handleBootButton() {
  bootButtonPollLongPress();
#ifdef PLANE_RADAR_DEBUG_SERIAL
  handleDebugSerial();
#endif

  const uint8_t taps = bootButtonConsumeTaps();
  if (taps > 0) {
    g_taps_pending += taps;
    g_last_tap_ms = millis();
  }

  // Wait out the double-tap window (and any press in progress) before acting.
  if (g_taps_pending > 0 && !wifiBootButtonPressed() &&
      millis() - g_last_tap_ms >= config::kBootDoubleTapWindowMs) {
    const uint8_t n = g_taps_pending;
    g_taps_pending = 0;
    if (n >= 2) {
      onDoubleTap();
    } else {
      onSingleTap();
    }
  }
}

// ADS-B fetch runs on its own task: the HTTPS request blocks for ~1-2 s, and
// keeping it off the main loop lets the radar keep redrawing (dead-reckoned) at
// 4 Hz throughout. The task publishes into the shared aircraft buffer under a
// lock; the render loop reads a snapshot.
void adsbFetchTask(void*) {
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      services::adsb::fetchUpdate(services::location::lat(),
                                  services::location::lon(),
                                  ui::radar::fetchRadiusKm());
      // Build any missing background map (one per pass; blocks a few seconds
      // the first time, then it's a no-op).
      services::map::update();
    }
    vTaskDelay(pdMS_TO_TICKS(config::kAdsbFetchIntervalMs));
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("Plane Radar");

  bootButtonInit();
  displayInit();
  if (wifiShowsSetupScreenOnBoot()) {
    statusScreenPortal();
  }
  services::location::init();
  ui::radar::rangeInit();
  services::adsb::init();
  services::map::init();

  if (wifiSetupConnect()) {
    showRadarIfConnected();
  }

  // Start the background ADS-B fetch (pinned to core 0, away from the render
  // loop on core 1). It checks Wi-Fi state each cycle.
  xTaskCreatePinnedToCore(adsbFetchTask, "adsb", 16384, nullptr, 1, nullptr, 0);
}

void loop() {
  handleBootButton();
  wifiLoop();

  if (WiFi.status() != WL_CONNECTED) {
    if (g_screen == Screen::kAircraft3d) {
      ui::aircraft_view::exit();
      g_screen = Screen::kRadar;
    }
    if (g_radar_visible) {
      Serial.println("WiFi lost — will reconnect");
      g_radar_visible = false;
    }

    if (g_wifi_down_since == 0) {
      g_wifi_down_since = millis();
    }

    const unsigned long down_ms = millis() - g_wifi_down_since;
    if (down_ms >= config::kWifiDownGraceMs &&
        millis() - g_last_reconnect_ms >= config::kWifiReconnectIntervalMs) {
      g_last_reconnect_ms = millis();
      if (wifiReconnect()) {
        g_wifi_down_since = 0;
        showRadarIfConnected();
      }
    }
  } else {
    g_wifi_down_since = 0;
    if (g_screen == Screen::kAircraft3d) {
      if (millis() - g_last_redraw_ms >= config::kAircraftViewFrameMs) {
        g_last_redraw_ms = millis();
        ui::aircraft_view::render();
      }
    } else if (!g_radar_visible) {
      showRadarIfConnected();
    } else if (millis() - g_last_redraw_ms >= config::kRadarRedrawIntervalMs) {
      // Redraw at 4 Hz with dead-reckoned positions; the ADS-B fetch runs on
      // its own task (adsbFetchTask).
      g_last_redraw_ms = millis();
      ui::radarDisplayRefreshAircraft();
    }
  }

  delay(g_screen == Screen::kAircraft3d ? 1 : 10);
}
