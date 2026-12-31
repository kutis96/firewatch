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
#include <Preferences.h>
#include <esp_ota_ops.h> // IDF: boot-partition query/set (available via the core's SDK includes)

#include "camera/backend_i.h"
#include "config/config_store.h"
#include "fw_log.h"
#include "build_info.h" // generated: git provenance (scripts/build_info.py)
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

// ---- M3: app-level OTA rollback (DESIGN.md §10) ----
// Arduino/PlatformIO builds ship without IDF's bootloader rollback
// (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE), so we do it ourselves: every boot
// counts as "unconfirmed"; setup() confirms it once the services are up.
// kOtaBootTriesMax consecutive unconfirmed boots => the current OTA slot is
// bad: flip the boot target to the other slot and reboot. Limitation (by
// design): a firmware that crashes only AFTER setup() completes is confirmed
// and never rolled back — that's a rules/webhook problem, not a boot problem.
#if FW_ENABLE_OTA
constexpr uint32_t kOtaBootTriesMax = 3;

void otaBootGuardEnter() {
  Preferences p;
  if (!p.begin("otaboot", false)) {
    FW_LOG(FW_L_WARN, "boot", "OTA boot guard: NVS open failed — guard disabled");
    return;
  }
  const uint32_t tries = p.getUInt("tries", 0) + 1;
  p.putUInt("tries", tries);
  p.end();

  const esp_partition_t* boot = esp_ota_get_boot_partition();
  const bool booting_ota = boot &&
      (boot->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_0 ||
       boot->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_1);
  FW_LOG(FW_L_INFO, "boot", "OTA boot guard: unconfirmed boot %lu/%lu (booting '%s')",
         (unsigned long)tries, (unsigned long)kOtaBootTriesMax, boot ? boot->label : "?");
  if (tries < kOtaBootTriesMax || !booting_ota) return; // esptool/flashed factory boot: nothing to roll back

  const esp_partition_t* other = esp_ota_get_next_update_partition(boot);
  if (!other || other->type != ESP_PARTITION_TYPE_APP) {
    FW_LOG(FW_L_ERROR, "boot", "OTA boot guard: no rollback target — stuck on '%s'", boot->label);
    return;
  }
  // esp_ota_set_boot_partition() VALIDATES the target image and refuses to
  // point at garbage — respect that: if the other slot is invalid, rolling
  // back would brick the device, so stay put (the counter keeps climbing and
  // we retry on every boot until the other slot holds a good image).
  const esp_err_t err = esp_ota_set_boot_partition(other);
  if (err != ESP_OK) {
    FW_LOG(FW_L_ERROR, "boot", "OTA boot guard: rollback '%s' -> '%s' FAILED (%s) — staying put",
           boot->label, other->label, esp_err_to_name(err));
    return;
  }
  FW_LOG(FW_L_WARN, "boot", "OTA boot guard: rolled back '%s' -> '%s', rebooting",
         boot->label, other->label);
  p.begin("otaboot", false);
  p.putUInt("tries", 0); // the slot we roll back TO starts with a clean slate
  p.end();
  delay(100); // let the log flush
  esp_restart();
}

void otaBootGuardConfirm() {
  Preferences p;
  if (!p.begin("otaboot", false)) return;
  p.putUInt("tries", 0);
  p.end();
}
#else
// OTA disabled in this build (fw.h FW_ENABLE_OTA): the guard is a no-op.
static inline void otaBootGuardEnter() {}
static inline void otaBootGuardConfirm() {}
#endif

void captureTask(void*) {
  static uint16_t px[MAX_PIXELS]; // ~10 KB, core-1 local by convention
  const auto& caps = g_cam->caps();
  for (;;) {
    if (g_cam->readFrame(px, 250)) {
      g_hub.publish(px, caps.width, caps.height);
    } else {
      FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "readFrame failed (frame-ready timeout / sensor error); backing off");
      delay(10); // back off briefly and retry.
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
    bool any_alarm = false;
    for (size_t i = 0; i < g_rules.count(); i++) {
      Rule& r = g_rules.at(i);
      const Rule::State prev_state = r.rt.state; // evaluate() may transition it
      const auto ev = RulesStore::evaluate(r, ctx);
      if (r.rt.state == Rule::State::ALARM) any_alarm = true; // feeds the LED pattern
      if (ev == RuleEvent::NONE) continue;
      FW_LOG(FW_L_WARN, "rule", "'%s' -> %s (max=%d.%u K, thr_hi=%d.%u K)",
             r.name.c_str(), (ev == RuleEvent::ALARM) ? "ALARM" : "NORMAL",
             st.max_raw / 10, st.max_raw % 10, r.thr.hi / 10, r.thr.hi % 10);
      HookEvent he{};
      he.rule_id = r.id;
      he.rule_name = r.name;
      he.state = (r.rt.state == Rule::State::ALARM) ? "ALARM" : "NORMAL";
      he.prev_state = (prev_state == Rule::State::ALARM) ? "ALARM" : "NORMAL";
      he.roi_x = r.roi_x; he.roi_y = r.roi_y; he.roi_w = r.roi_w; he.roi_h = r.roi_h;
      he.event_type = (ev == RuleEvent::ALARM) ? "alarm" : "resolve";
      he.metric = r.metric;
      // ROI metric value is recomputed here for the payload (full-frame stats as fallback).
      he.value_canon = st.max_raw;
      he.thr_hi = r.thr.hi;
      he.thr_lo = r.thr.lo;
      he.max_raw = st.max_raw;
      he.min_raw = st.min_raw;
      he.mean_raw = st.mean_raw;
      he.frame_index = ctx.frame_index;
      he.ts_uptime_ms = millis();
      he.wh = r.webhook;
      g_hooks.enqueue(he);
    }
    g_rules.noteAlarmState(any_alarm); // status LED: alarm doublet while any rule is hot
    g_hist.push(st.max_raw, st.mean_raw); // one sample per evaluation tick
  }
}
} // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  FW_LOG(FW_L_INFO, "boot", "FireWatch v%s starting — build %s%s%s branch '%s' built %s (ESP32-WROOM-32, log level %d, OTA %s)",
         FW_VERSION, FW_BUILD_TAG, FW_BUILD_TAG[0] ? " @ " : "", FW_BUILD_COMMIT,
         FW_BUILD_BRANCH, FW_BUILD_TIME, FW_LOG_LEVEL, FW_ENABLE_OTA ? "on" : "off");

  otaBootGuardEnter(); // M3: may esp_restart() back to the other slot
#ifdef FW_CRASHTEST
  { FW_LOG(FW_L_ERROR, "boot", "CRASHTEST: forced panic after guard"); abort(); }
#endif

  const auto& sys0 = g_cfg.system();
  FW_LOG(FW_L_INFO, "boot", "pins: CLK=%d MISO=%d MOSI=%d CS=%d READY=%d RST=%d SDA=%d SCL=%d BTN=%d LED=%d",
         PIN_CAM_CLK, PIN_CAM_MISO, PIN_CAM_MOSI, PIN_CAM_CS, PIN_CAM_READY, PIN_CAM_RESET,
         PIN_I2C_SDA, PIN_I2C_SCL, PIN_BTN, sys0.led_gpio);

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
  bc.spi_hz = sys.mi48_spi_hz;
  bc.ready_poll = sys.mi48_ready_poll;
  bc.mlx_read_pattern = sys.mlx_read_pattern;
  bc.mlx_dpc_enabled = sys.mlx_dpc_enabled;
  bc.mlx_tr_offset_c = sys.mlx_tr_offset_c;
  bc.filters = sys.filters;

  g_cam = createBackend();
  if (g_cam->begin(bc)) {
    FW_LOG(FW_L_INFO, "cam", "%s up: %ux%u @ ~%.1f fps", g_cam->caps().name,
           g_cam->caps().width, g_cam->caps().height, g_cam->actualFps());
    xTaskCreatePinnedToCore(captureTask, "capture", 8192, nullptr, 3, nullptr, 1);
  } else {
    FW_LOG(FW_L_ERROR, "cam", "backend init FAILED - running without camera (see [cam] logs above for the failing step)");
  }

  g_wifi.begin(g_cfg); // explicit mode selection per DESIGN.md §8.1
  g_ui.begin(g_cfg, g_wifi, g_rules); // LED + button task
  xTaskCreatePinnedToCore(rulesTask, "rules", 8192, nullptr, 2, nullptr, 0);

  g_web.begin(g_cfg, g_hub, g_hist, g_rules, g_hooks, g_cam, g_wifi);
  FW_LOG(FW_L_INFO, "web", "server up");

  otaBootGuardConfirm(); // M3: this boot reached a working state
}

void loop() {
  delay(1000); // all work happens in tasks; keep the Arduino loop inert

  // Heartbeat: one line every 10 s — the cheapest possible "is it alive and
  // healthy" probe during bring-up and in the field.
  static uint32_t last_beat = 0;
  static uint32_t last_frames = 0;
  static uint32_t last_edges = 0;
  const uint32_t now = millis();
  if (now - last_beat < 10000) return;
  const uint32_t frames = g_hub.framesPublished();
  const uint32_t edges = g_cam->sourceEdges();
  const uint32_t fps_x10 = (frames - last_frames) / ((now - last_beat) / 1000) * 10;
  const uint32_t edge_delta = edges - last_edges; // u32 wraparound-safe
  last_frames = frames;
  last_edges = edges;
  last_beat = now;

  FW_LOG(FW_L_INFO, "stat", "heap=%u min_heap=%u frames=%u (%u.%u fps) edges=%u wifi=%s rssi=%d rules=%u hooks_q=%u",
         (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
         (unsigned)frames, fps_x10 / 10, fps_x10 % 10,
         (unsigned)edge_delta,
         WifiManager::stateName(g_wifi.state()), WiFi.RSSI(),
         (unsigned)g_rules.count(), (unsigned)g_hooks.queueDepth());
}
