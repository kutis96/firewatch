// SPDX-License-Identifier: MIT
// FireWatch — application entry point and pipeline tasks (DESIGN.md §3.2).
//
// Task map:
//   capture_task  [core 1, prio 3] sensor readout -> FrameHub publish
//   rules_task    [core 0, prio 2] cadence-driven rule evaluation + history
//   ws_bcast      [core 1, prio 2] WebSocket broadcaster (WebServer)
//   webhooks      [core 0, prio 2] webhook delivery worker (WebhookEngine)
//   netctl        [core 0, prio 3] WiFi mode management (WifiManager)
//   device_ui     [core 1, prio 1] status LED + reset button (DeviceUi)
//   lwIP/async    [core 0]         ESPAsyncWebServer request handling

#include <Arduino.h>

#include "camera/backend_i.h"
#include "config/config_store.h"
#include "core/framehub.h"
#include "core/history.h"
#include "core/rules.h"
#include "core/webhooks.h"
#include "net/device_ui.h"
#include "net/wifi_manager.h"
#include "web/server.h"

namespace {
ConfigStore g_cfg;
FrameHub g_hub;
HistoryRing g_hist;
RulesStore g_rules;
WebhookEngine g_hooks;
WifiManager g_wifi;
DeviceUi g_ui;
WebServer g_web;
ThermalBackend* g_cam = nullptr;

void captureTask(void*) {
  static uint16_t px[MAX_PIXELS]; // ~10 KB, core-1 local by convention
  const auto& caps = g_cam->caps();
  for (;;) {
    if (g_cam->readFrame(px, 250)) {
      g_hub.publish(px, caps.width, caps.height);
    } else {
      delay(10); // D_READY timeout / sensor error: back off briefly and retry.
                 // The capture task's recovery state machine is v1.1 (DESIGN.md §3.4).
    }
  }
}

void rulesTask(void*) {
  static uint16_t px[MAX_PIXELS];
  for (;;) {
    const uint32_t interval = g_cfg.system().check_interval_ms; // re-read: API can change it
    vTaskDelay(interval);

    FrameHub::Stats st{};
    uint16_t w = 0, h = 0;
    if (!g_hub.acquire(px, w, h, st)) continue; // no frame yet

    EvalContext ctx{px, w, h, millis(), g_hub.generation()};
    for (size_t i = 0; i < g_rules.count(); i++) {
      Rule& r = g_rules.at(i);
      const Rule::State prev_state = r.state; // evaluate() may transition r.state
      const auto ev = RulesStore::evaluate(r, ctx);
      if (ev == RuleEvent::NONE) continue;
      HookEvent he{};
      he.rule_id = r.id;
      he.rule_name = r.name;
      he.state = (r.state == Rule::State::ALARM) ? "ALARM" : "NORMAL";
      he.prev_state = (prev_state == Rule::State::ALARM) ? "ALARM" : "NORMAL";
      he.roi_x = r.roi_x; he.roi_y = r.roi_y; he.roi_w = r.roi_w; he.roi_h = r.roi_h;
      he.event_type = (ev == RuleEvent::ALARM) ? "alarm" : "resolve";
      he.metric = r.metric;
      // ROI metric value is recomputed here for the payload (full-frame stats as fallback).
      he.value_canon = st.max_raw;
      he.thr_hi = r.thr_hi_canon;
      he.thr_lo = r.thr_lo_canon;
      he.max_raw = st.max_raw;
      he.min_raw = st.min_raw;
      he.mean_raw = st.mean_raw;
      he.frame_index = ctx.frame_index;
      he.ts_uptime_ms = millis();
      he.wh = r.webhook;
      g_hooks.enqueue(he);
    }
    g_hist.push(st.max_raw, st.mean_raw); // one sample per evaluation tick
  }
}
} // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.printf("FireWatch v%s boot (ESP32-WROOM-32)\n", FW_VERSION);

  g_cfg.load();
  g_hub.begin();
  g_hist.begin();
  g_rules.begin();
  g_hooks.begin(); // starts webhook worker task

  // Camera backend (DESIGN.md §3.3): the pipeline runs even if the sensor is
  // absent/failed so the UI and API stay reachable for diagnostics.
  BackendCfg bc{};
  const auto& sys = g_cfg.system();
  bc.fps_target = sys.fps_target;
  bc.emissivity = sys.emissivity;
  bc.offset_corr_c = sys.offset_corr_c;
  bc.header_mode = sys.mi48_header_mode;

  g_cam = createBackend();
  if (g_cam->begin(bc)) {
    Serial.printf("[cam] %s up: %ux%u @ ~%.1f fps\n", g_cam->caps().name,
                  g_cam->caps().width, g_cam->caps().height, g_cam->actualFps());
    xTaskCreatePinnedToCore(captureTask, "capture", 8192, nullptr, 3, nullptr, 1);
  } else {
    Serial.println(F("[cam] backend init FAILED - running without camera (check wiring)"));
  }

  g_wifi.begin(g_cfg); // explicit mode selection per DESIGN.md §8.1
  g_ui.begin(g_cfg, g_wifi); // LED + button task
  xTaskCreatePinnedToCore(rulesTask, "rules", 8192, nullptr, 2, nullptr, 0);

  g_web.begin(g_cfg, g_hub, g_hist, g_rules, g_hooks, g_cam, g_wifi);
  Serial.println(F("[web] server up"));
}

void loop() {
  delay(1000); // all work happens in tasks; keep the Arduino loop inert
}
