#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — HTTP/WS front end (DESIGN.md §4.4–§4.5).
// ESPAsyncWebServer (approved dependency) for REST + WebSocket; all handlers
// are non-blocking with respect to the camera pipeline (they read FrameHub /
// stores, never touch the sensor).

#include <Arduino.h>
#include "camera/backend_i.h"
#include "config/config_store.h"
#include "core/framehub.h"
#include "core/history.h"
#include "core/rules.h"
#include "core/webhooks.h"
#include "net/wifi_manager.h"

class WebServer {
public:
  void begin(ConfigStore& cfg, FrameHub& hub, HistoryRing& hist, RulesStore& rules,
             WebhookEngine& hooks, ThermalBackend* cam, WifiManager& wifi);

  uint32_t wsDrops() const { return ws_drops_; } // slow-client frame drops (DESIGN.md §4.4)

private:
  static void broadcasterTask(void* arg);

  ConfigStore* cfg_ = nullptr;
  FrameHub* hub_ = nullptr;
  HistoryRing* hist_ = nullptr;
  RulesStore* rules_ = nullptr;
  WebhookEngine* hooks_ = nullptr;
  ThermalBackend* cam_ = nullptr;
  WifiManager* wifi_ = nullptr;

  // 32-bit aligned: hardware-atomic on ESP32 (incremented by ws_bcast task only)
  uint32_t ws_drops_ = 0;
};
