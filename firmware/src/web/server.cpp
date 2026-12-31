// SPDX-License-Identifier: MIT
#include "web/server.h"
#include "fw_log.h"
#include "build_info.h" // generated: git provenance (scripts/build_info.py)

#include <ESPAsyncWebServer.h> // approved dependency (ESP32Async fork, v3 API)
#include <ArduinoJson.h>       // approved dependency
#include <LittleFS.h>          // arduino-esp32 core
#include <Update.h>            // arduino-esp32 core: A/B OTA writes the idle slot
#include <memory>              // shared_ptr for the WS broadcast buffer
#include <new>                 // std::bad_alloc (broadcaster OOM guard)
#include <vector>
#include <time.h>

namespace {
AsyncWebSocket* g_wsLive = nullptr; // broadcaster task handle (set in begin())

// Request body accumulation. Single-user LAN appliance: one in-flight write
// request at a time is the operating assumption (documented); the handler
// reads and clears this immediately.
String g_body;
// v3 body callback signature: (request, chunk, len, index, total).
void onBody(AsyncWebServerRequest* /*req*/, uint8_t* data, size_t len, size_t index, size_t /*total*/) {
  if (index == 0) g_body = ""; // a new request body starts
  // The core String class has no append(); += with a sized ctor is equivalent.
  if (g_body.length() < 8192) g_body += String(reinterpret_cast<const char*>(data), len);
}

bool authorized(const AsyncWebServerRequest* req, const SystemConfig& sys) {
  if (!sys.auth_enabled || sys.token[0] == '\0') return true;
  String auth = req->header("Authorization");
  if (auth.startsWith("Bearer ")) auth = auth.substring(7);
  if (auth.length() && auth == sys.token) return true;
  const auto p = req->getParam("token"); // WS + fallback path (browsers can't set headers on WS)
  return p != nullptr && p->value().length() > 0 && p->value() == sys.token;
}

const char* netStateName(NetState s) {
  switch (s) {
    case NetState::BOOTING:        return "booting";
    case NetState::STA_CONNECTING: return "sta_connecting";
    case NetState::STA_OK:         return "sta_ok";
    case NetState::AP_MODE:        return "ap_mode";
  }
  return "?";
}

// Frame envelope (DESIGN.md §4.2), little-endian, 24 bytes + payload.
void buildEnvelope(uint8_t* hdr, uint16_t w, uint16_t h, uint32_t frame_index,
                   const FrameHub::Stats& st) {
  auto u16 = [&](size_t off, uint16_t v) { hdr[off] = v & 0xFF; hdr[off + 1] = (v >> 8) & 0xFF; };
  auto u32 = [&](size_t off, uint32_t v) {
    for (int i = 0; i < 4; i++) hdr[off + i] = (v >> (8 * i)) & 0xFF;
  };
  u16(0, FW_MAGIC);
  u16(2, FW_PROTO_VERSION);
  u16(4, w);
  u16(6, h);
  u16(8, static_cast<uint16_t>(frame_index & 0xFFFF)); // circular (DESIGN.md §4.3)
  u32(10, millis());                                    // uptime ms, circular
  u16(14, st.max_raw);
  u16(16, st.min_raw);
  u16(18, st.mean_raw);
  hdr[20] = 0; // flags: bit0 crc_error (per-frame tracking is v1.1)
  hdr[21] = 0;
  u16(22, 0); // reserved
}

HookEvent makeEvent(const Rule& r, const char* type, const EvalContext& ctx,
                    const FrameHub::Stats& st) {
  HookEvent ev{};
  ev.rule_id = r.id;
  ev.rule_name = r.name;
  const char* st_name = (r.rt.state == Rule::State::ALARM) ? "ALARM" : "NORMAL";
  ev.state = st_name;      // test events don't transition the state machine
  ev.prev_state = st_name;
  ev.roi_x = r.roi_x; ev.roi_y = r.roi_y; ev.roi_w = r.roi_w; ev.roi_h = r.roi_h;
  ev.event_type = type;
  ev.metric = r.metric;
  ev.value_canon = (r.metric == "mean") ? st.mean_raw : st.max_raw; // full-frame proxy for the payload
  ev.thr_hi = r.thr.hi;
  ev.thr_lo = r.thr.lo;
  ev.max_raw = st.max_raw;
  ev.min_raw = st.min_raw;
  ev.mean_raw = st.mean_raw;
  ev.frame_index = ctx.frame_index;
  ev.ts_uptime_ms = millis();
  ev.wh = r.webhook;
  return ev;
}

// v3 has no ":id" wildcard routes: rule identity travels as ?id= (query params
// are parsed by the server and stripped from the matched URL).
String queryId(const AsyncWebServerRequest* req) {
  const auto p = req->getParam("id");
  return (p && p->value().length()) ? p->value() : String();
}
} // namespace

void WebServer::begin(ConfigStore& cfg, FrameHub& hub, HistoryRing& hist, RulesStore& rules,
                      WebhookEngine& hooks, ThermalBackend* cam, WifiManager& wifi) {
  cfg_ = &cfg;
  hub_ = &hub;
  hist_ = &hist;
  rules_ = &rules;
  hooks_ = &hooks;
  cam_ = cam;
  wifi_ = &wifi;

  static AsyncWebServer httpd(80);
  auto& server = httpd;

  // ---- captive portal probes (DESIGN.md §8.1, roadmap M4) ----
  // These deliberately FAIL the OS connectivity check: answering the probes
  // "successfully" (e.g. a real 204) would make the OS consider the network
  // validated and never pop the portal prompt. A redirect makes every OS
  // (Android/iOS/Windows) treat the network as captive and open a browser —
  // and the AP-mode DNS responder (net/captive_dns.cpp) points whatever URL
  // it opens back at us, landing on the setup page.
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* req) { req->redirect("/"); });
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* req) { req->redirect("/"); });
  server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* req) { req->redirect("/"); });

  // ---- static UI from LittleFS (data/) ----
  const bool fs_ok = LittleFS.begin(true);
  if (!fs_ok) FW_LOG(FW_L_ERROR, "web", "LittleFS mount FAILED - UI/API assets unavailable");
  server.serveStatic("/", LittleFS, "").setDefaultFile("index.html");
  server.onNotFound([fs_ok](AsyncWebServerRequest* req) {
    if (req->url().startsWith("/api/")) { req->send(404, "application/json", "{\"error\":\"not found\"}"); return; }
    // SPA fallback — but never for "/" itself: if the filesystem is empty or
    // unmounted, redirecting there would loop forever (ERR_TOO_MANY_REDIRECTS).
    if (req->url() == "/") {
      req->send(fs_ok ? 500 : 503, "text/plain",
                 "FireWatch: UI assets not flashed - run: pio run -t uploadfs\r\n");
      return;
    }
    req->redirect("/");
  });

  const auto guard = [this](AsyncWebServerRequest* req) -> bool {
    return authorized(req, cfg_->system());
  };

  // ---- /api/snapshot (DESIGN.md §4.5) ----
  server.on(AsyncURIMatcher::exact("/api/snapshot"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    uint16_t w = 0, h = 0;
    FrameHub::Stats st{};
    uint16_t* px = static_cast<uint16_t*>(malloc(MAX_PIXELS * sizeof(uint16_t)));
    if (!px || !hub_->acquire(px, w, h, st)) {
      free(px);
      req->send(404, "application/json", "{\"error\":\"no frame yet\"}");
      return;
    }

    JsonDocument doc;
    doc["width"] = w;
    doc["height"] = h;
    doc["frame_index"] = hub_->generation() & 0xFFFF; // circular (DESIGN.md §4.3)
    doc["ts_uptime_ms"] = millis();
    JsonObject stats = doc["stats"].to<JsonObject>();
    stats["max"] = st.max_raw;   // canonical u16 K x 10 — display conversion is client-side
    stats["min"] = st.min_raw;
    stats["mean"] = st.mean_raw;

    const auto fullP = req->getParam("full");
    const auto gridP = req->getParam("grid");
    if (fullP && fullP->value() == "1") {
      JsonArray vals = doc["values"].to<JsonArray>();
      for (size_t i = 0; i < static_cast<size_t>(w) * h; i++) vals.add(px[i]);
    } else if (gridP && gridP->value().length() > 0) {
      // ?grid=WxH downsampled mean matrix
      int gw = 0, gh = 0;
      sscanf(gridP->value().c_str(), "%dx%d", &gw, &gh);
      if (gw >= 2 && gw <= 64 && gh >= 2 && gh <= 64) {
        JsonArray grid = doc["grid"].to<JsonArray>();
        for (int gy = 0; gy < gh; gy++) {
          JsonArray row = grid.add<JsonArray>();
          for (int gx = 0; gx < gw; gx++) {
            const int x0 = gx * w / gw, x1 = (gx + 1) * w / gw;
            const int y0 = gy * h / gh, y1 = (gy + 1) * h / gh;
            uint32_t sum = 0; size_t n = 0;
            for (int y = y0; y < y1; y++)
              for (int x = x0; x < x1; x++) { sum += px[y * w + x]; n++; }
            row.add(n ? static_cast<int>(sum / n) : 0);
          }
        }
      }
    }

    String out;
    serializeJson(doc, out);
    free(px);
    req->send(200, "application/json", out);
  });

  // ---- /api/status ----
  server.on(AsyncURIMatcher::exact("/api/status"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    JsonDocument doc;
    doc["fw_version"] = FW_VERSION;
    JsonObject build = doc["build"].to<JsonObject>();
    build["commit"] = FW_BUILD_COMMIT;
    build["branch"] = FW_BUILD_BRANCH;
    build["tag"] = FW_BUILD_TAG;
    build["time"] = FW_BUILD_TIME;
    doc["uptime_ms"] = millis();
    doc["free_heap"] = ESP.getFreeHeap();
    JsonObject net = doc["net"].to<JsonObject>();
    net["state"] = netStateName(wifi_->state());
    net["rssi"] = wifi_->rssi();
    net["last_error"] = wifi_->lastError().c_str();
    if (cam_) {
      const auto& c = cam_->caps();
      JsonObject camj = doc["camera"].to<JsonObject>();
      camj["name"] = c.name;
      camj["width"] = c.width;
      camj["height"] = c.height;
      camj["max_fps"] = c.max_fps;
      camj["actual_fps"] = cam_->actualFps();
    }
    JsonObject perf = doc["perf"].to<JsonObject>();
    perf["frames_published"] = hub_->framesPublished();
    perf["ws_drops"] = ws_drops_;
    perf["webhook_overflow"] = hooks_->overflowCount();
    doc["rules"] = rules_->count();
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // ---- /api/history ----
  server.on(AsyncURIMatcher::exact("/api/history"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    size_t limit = 300;
    const auto p = req->getParam("limit");
    if (p && p->value().toInt() > 0) limit = min((size_t)p->value().toInt(), HistoryRing::CAPACITY);
    static HistoryRing::Sample samples[HistoryRing::CAPACITY]; // single-user assumption
    const size_t n = hist_->recent(samples, limit);
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (size_t i = 0; i < n; i++) {
      JsonObject s = arr.add<JsonObject>();
      s["ts_uptime_ms"] = samples[i].ts_uptime_ms;
      s["max"] = samples[i].max_raw;   // canonical K x 10
      s["mean"] = samples[i].mean_raw;
    }
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // ---- /api/rules (DESIGN.md §5) ----
  // v3 has no ":id" wildcard routes: identity travels as ?id=.
  //   GET    /api/rules            -> list; with ?id= -> single rule
  //   POST   /api/rules            -> create (JSON body)
  //   PUT    /api/rules?id=...     -> update (JSON body, id immutable)
  //   DELETE /api/rules?id=...     -> remove
  //   POST   /api/rules/test?id=.. -> fire a test webhook through the engine

  server.on(AsyncURIMatcher::exact("/api/rules"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    const String id = queryId(req);
    if (id.length()) {
      Rule* r = rules_->find(id);
      if (!r) { req->send(404, "application/json", "{\"error\":\"no such rule\"}"); return; }
      JsonDocument doc;
      JsonObject v = doc.to<JsonObject>();
      v["id"] = r->id.c_str();
      v["name"] = r->name.c_str();
      v["enabled"] = r->enabled;
      v["metric"] = r->metric.c_str();
      JsonObject roi = v["roi"].to<JsonObject>();
      roi["x"] = r->roi_x; roi["y"] = r->roi_y; roi["w"] = r->roi_w; roi["h"] = r->roi_h;
      v["threshold_hi"] = r->thr.hi;
      v["threshold_lo"] = r->thr.lo;
      v["dwell_ms"] = r->thr.dwell_ms;
      v["cooldown_ms"] = r->thr.cooldown_ms;
      v["fire_on_resolve"] = r->thr.fire_on_resolve;
      v["state"] = (r->rt.state == Rule::State::ALARM) ? "alarm" : "normal";
      JsonObject wh = v["webhook"].to<JsonObject>();
      wh["url"] = r->webhook.url.c_str();
      wh["method"] = r->webhook.method.c_str();
      wh["body_template"] = r->webhook.body_template.c_str();
      JsonArray hs = wh["headers"].to<JsonArray>();
      for (const auto& h : r->webhook.headers) {
        if (!h.name[0]) continue;
        JsonObject ho = hs.add<JsonObject>();
        ho["name"] = h.name; ho["value"] = h.value;
      }
      String out;
      serializeJson(doc, out);
      req->send(200, "application/json", out);
      return;
    }

    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (size_t i = 0; i < rules_->count(); i++) {
      const auto& r = rules_->at(i);
      JsonObject v = arr.add<JsonObject>();
      v["id"] = r.id.c_str();
      v["name"] = r.name.c_str();
      v["enabled"] = r.enabled;
      v["metric"] = r.metric.c_str();
      JsonObject roi = v["roi"].to<JsonObject>();
      roi["x"] = r.roi_x; roi["y"] = r.roi_y; roi["w"] = r.roi_w; roi["h"] = r.roi_h;
      v["threshold_hi"] = r.thr.hi;
      v["threshold_lo"] = r.thr.lo;
      v["dwell_ms"] = r.thr.dwell_ms;
      v["cooldown_ms"] = r.thr.cooldown_ms;
      v["fire_on_resolve"] = r.thr.fire_on_resolve;
      v["state"] = (r.rt.state == Rule::State::ALARM) ? "alarm" : "normal";
      JsonObject wh = v["webhook"].to<JsonObject>();
      wh["url"] = r.webhook.url.c_str();
      wh["method"] = r.webhook.method.c_str();
      wh["body_template"] = r.webhook.body_template.c_str();
    }
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  server.on(AsyncURIMatcher::exact("/api/rules"), HTTP_POST, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    JsonDocument doc;
    const auto err = deserializeJson(doc, g_body);
    g_body = ""; // consume before responding
    if (err || !doc.is<JsonObject>()) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
    Rule r{};
    if (!ruleFromJson(doc.as<JsonObject>(), r)) { req->send(422, "application/json", "{\"error\":\"invalid rule\"}"); return; }
    if (rules_->find(r.id) || !rules_->create(r.id, r.name)) {
      req->send(409, "application/json", "{\"error\":\"id exists or limit reached\"}");
      return;
    }
    // copy parsed fields into the created rule (create() only sets id/name)
    Rule* nr = rules_->find(r.id);
    if (nr) { *nr = r; rules_->save(); }
    req->send(201, "application/json", "{\"ok\":true}");
  }, nullptr, onBody);

  server.on(AsyncURIMatcher::exact("/api/rules"), HTTP_PUT, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    const String id = queryId(req);
    Rule* r = (id.length()) ? rules_->find(id) : nullptr;
    if (!r) { req->send(404, "application/json", "{\"error\":\"no such rule\"}"); return; }
    JsonDocument doc;
    const auto err = deserializeJson(doc, g_body);
    g_body = ""; // consume before responding
    if (err || !doc.is<JsonObject>()) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
    Rule nr{};
    nr.id = r->id; // id is immutable
    if (!ruleFromJson(doc.as<JsonObject>(), nr)) { req->send(422, "application/json", "{\"error\":\"invalid rule\"}"); return; }
    *r = nr;
    r->rt = fw::RuleRuntime{}; // config change: restart the state machine cleanly
    if (rules_->save()) req->send(200, "application/json", "{\"ok\":true}");
    else req->send(500, "application/json", "{\"error\":\"nvs save failed\"}");
  }, nullptr, onBody);

  server.on(AsyncURIMatcher::exact("/api/rules"), HTTP_DELETE, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    const String id = queryId(req);
    if (id.length() && rules_->remove(id)) req->send(200, "application/json", "{\"ok\":true}");
    else req->send(404, "application/json", "{\"error\":\"no such rule\"}");
  });

  server.on(AsyncURIMatcher::exact("/api/rules/test"), HTTP_POST, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    const String id = queryId(req);
    Rule* r = (id.length()) ? rules_->find(id) : nullptr;
    if (!r) { req->send(404, "application/json", "{\"error\":\"no such rule\"}"); return; }
    FrameHub::Stats st{};
    uint16_t w = 0, h = 0;
    bool haveFrame = hub_->acquire(nullptr, w, h, st); // stats only (dst null -> see below)
    EvalContext ctx{nullptr, w, h, millis(), hub_->generation()};
    hooks_->enqueue(makeEvent(*r, "test", ctx, st));
    req->send(202, "application/json", "{\"ok\":true,\"queued\":" + String(haveFrame ? "true" : "false") + "}");
  });

  // ---- /api/config (DESIGN.md §8) ----
  server.on(AsyncURIMatcher::exact("/api/config"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    const auto& s = cfg_->system();
    JsonDocument doc;
    JsonObject sys = doc["system"].to<JsonObject>();
    sys["hostname"] = s.hostname;
    sys["led_gpio"] = s.led_gpio;
    sys["led_active_low"] = s.led_active_low;
    sys["auth_enabled"] = s.auth_enabled;
    sys["token_set"] = (s.token[0] != '\0'); // never echo the token itself
    sys["fps_target"] = s.fps_target;
    sys["check_interval_ms"] = s.check_interval_ms;
    sys["emissivity"] = s.emissivity;
    sys["offset_corr_c"] = s.offset_corr_c;
    sys["mi48_spi_hz"] = s.mi48_spi_hz;
    sys["mi48_ready_poll"] = s.mi48_ready_poll;
    sys["mlx_read_pattern"] = s.mlx_read_pattern;   // MLX90640 tuning (UI shows it for that backend only)
    sys["mlx_dpc_enabled"] = s.mlx_dpc_enabled;
    sys["mlx_tr_offset_c"] = s.mlx_tr_offset_c;
    JsonObject fl = doc["filters"].to<JsonObject>();
    fl["temporal_enable"] = s.filters.temporal_enable;
    fl["temporal_strength"] = s.filters.temporal_strength;
    fl["rollavg_enable"] = s.filters.rollavg_enable;
    fl["rollavg_frames"] = s.filters.rollavg_frames;
    fl["median_enable"] = s.filters.median_enable;
    fl["median_kernel"] = s.filters.median_kernel;
    JsonObject wf = doc["wifi"].to<JsonObject>();
    wf["ssid"] = cfg_->wifi().ssid;
    wf["pass_set"] = cfg_->wifi().pass[0] != '\0'; // lets the UI render open-network state
    wf["ap_mode"] = cfg_->wifi().ap_mode;
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  server.on(AsyncURIMatcher::exact("/api/config"), HTTP_PUT, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    JsonDocument doc;
    const auto err = deserializeJson(doc, g_body);
    g_body = ""; // consume before responding
    if (err || !doc.is<JsonObject>()) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }

    bool changed = false;
    const JsonVariant sysj = doc["system"];
    if (sysj && sysj.is<JsonObject>()) {
      auto s = cfg_->system();
      bool fps_changed = false, emis_changed = false, offc_changed = false, tuning_changed = false;
      if (const char* v = sysj["hostname"].as<const char*>()) snprintf(s.hostname, sizeof(s.hostname), "%s", v);
      s.led_gpio = static_cast<uint8_t>(sysj["led_gpio"] | s.led_gpio);
      s.led_active_low = sysj["led_active_low"] | s.led_active_low;
      s.auth_enabled = sysj["auth_enabled"] | s.auth_enabled;
      if (const char* v = sysj["token"].as<const char*>()) snprintf(s.token, sizeof(s.token), "%s", v);
      // Read-then-compare: `|` falls back to the current value when a field is
      // absent, so this also detects "did this request actually change it?"
      { const float v = static_cast<float>(sysj["fps_target"] | s.fps_target); if (v != s.fps_target) { s.fps_target = v; fps_changed = true; } }
      s.check_interval_ms = static_cast<uint32_t>(sysj["check_interval_ms"] | s.check_interval_ms);
      { const float v = static_cast<float>(sysj["emissivity"] | s.emissivity); if (v != s.emissivity) { s.emissivity = v; emis_changed = true; } }
      { const float v = static_cast<float>(sysj["offset_corr_c"] | s.offset_corr_c); if (v != s.offset_corr_c) { s.offset_corr_c = v; offc_changed = true; } }
      // MI48 knobs that only take effect at boot (SPI init / frame gating):
      s.mi48_spi_hz = static_cast<uint32_t>(sysj["mi48_spi_hz"] | s.mi48_spi_hz);
      s.mi48_ready_poll = static_cast<int>(sysj["mi48_ready_poll"] | s.mi48_ready_poll);
      { const int v = static_cast<int>(sysj["mlx_read_pattern"] | s.mlx_read_pattern); if (v != s.mlx_read_pattern) { s.mlx_read_pattern = v; tuning_changed = true; } }
      { const bool v = sysj["mlx_dpc_enabled"] | s.mlx_dpc_enabled; if (v != s.mlx_dpc_enabled) { s.mlx_dpc_enabled = v; tuning_changed = true; } }
      { const float v = static_cast<float>(sysj["mlx_tr_offset_c"] | s.mlx_tr_offset_c); if (v != s.mlx_tr_offset_c) { s.mlx_tr_offset_c = v; tuning_changed = true; } }
      const bool saved = cfg_->saveSystem(s);
      if (saved) changed = true;

      // Live-apply what the running backend supports (no reboot). Backends
      // without a knob keep the interface default no-op and report false.
      if (cam_ && saved) {
        if (fps_changed) {
          const bool ok = cam_->setFps(s.fps_target);
          FW_LOG(ok ? FW_L_INFO : FW_L_WARN, "web", "live apply: fps=%.1f -> %s", s.fps_target, ok ? "ok" : "unsupported/failed");
        }
        if (emis_changed) {
          const bool ok = cam_->setEmissivity(s.emissivity);
          FW_LOG(ok ? FW_L_INFO : FW_L_WARN, "web", "live apply: emissivity=%.2f -> %s", s.emissivity, ok ? "ok" : "unsupported/failed");
        }
        if (offc_changed) {
          const bool ok = cam_->setOffsetC(s.offset_corr_c);
          FW_LOG(ok ? FW_L_INFO : FW_L_WARN, "web", "live apply: offset=%+.1f C -> %s", s.offset_corr_c, ok ? "ok" : "unsupported/failed");
        }
        if (tuning_changed) {
          BackendCfg bc{}; // carrier for the sensor-specific knobs only
          bc.mlx_read_pattern = s.mlx_read_pattern;
          bc.mlx_dpc_enabled = s.mlx_dpc_enabled;
          bc.mlx_tr_offset_c = s.mlx_tr_offset_c;
          const bool ok = cam_->setTuning(bc);
          FW_LOG(ok ? FW_L_INFO : FW_L_WARN, "web", "live apply: tuning pattern=%d dpc=%d tr_off=%.1f C -> %s",
                 s.mlx_read_pattern, (int)s.mlx_dpc_enabled, s.mlx_tr_offset_c, ok ? "ok" : "unsupported/failed");
        }
      }
    }

    // Sensor filtering: merge into current config, persist, and apply LIVE to
    // the running backend (no reboot). Backends without support ignore it.
    const JsonVariant flj = doc["filters"];
    if (flj && flj.is<JsonObject>()) {
      auto s = cfg_->system();
      FilterCfg f = s.filters;
      if (flj["temporal_enable"].is<bool>()) f.temporal_enable = flj["temporal_enable"].as<bool>();
      f.temporal_strength = static_cast<uint16_t>(flj["temporal_strength"] | f.temporal_strength);
      if (flj["rollavg_enable"].is<bool>()) f.rollavg_enable = flj["rollavg_enable"].as<bool>();
      f.rollavg_frames = static_cast<uint8_t>(flj["rollavg_frames"] | f.rollavg_frames);
      if (flj["median_enable"].is<bool>()) f.median_enable = flj["median_enable"].as<bool>();
      f.median_kernel = static_cast<uint8_t>(flj["median_kernel"] | f.median_kernel);
      s.filters = f;
      const bool save_ok = cfg_->saveSystem(s);
      FW_LOG(FW_L_INFO, "web", "PUT /api/config: filters temporal=%d strength=%u rollavg=%d n=%u median=%d kernel=%u saved=%d",
             (int) f.temporal_enable, (unsigned) f.temporal_strength, (int) f.rollavg_enable,
             (unsigned) f.rollavg_frames, (int) f.median_enable, (unsigned) f.median_kernel, (int) save_ok);
      if (cam_) {
        const bool applied = cam_->setFilters(cfg_->system().filters);
        FW_LOG(applied ? FW_L_INFO : FW_L_WARN, "web", "filters applied to backend: %s", applied ? "ok" : "backend rejected/unsupported");
      }
      changed = true;
    }

    const JsonVariant wfj = doc["wifi"];
    if (wfj && wfj.is<JsonObject>()) {
      const String ssid = wfj["ssid"] | "";
      const bool open_net = wfj["open"] | false;
      String pass = wfj["pass"] | "";
      // Three-way password semantics (DESIGN.md §8.1):
      //   open:true      -> open network, no password (explicit, always wins)
      //   pass non-empty -> use the given password and store it
      //   pass empty     -> keep the stored credential when the SSID matches
      //                      it; otherwise treat the network as open.
      if (open_net) {
        pass = "";
        FW_LOG(FW_L_INFO, "web", "wifi apply: open network requested (explicit flag)");
      } else if (pass.length() == 0 && ssid.length() && ssid == cfg_->wifi().ssid) {
        pass = cfg_->wifi().pass;
        FW_LOG(FW_L_INFO, "web", "wifi apply: empty pass + ssid matches stored -> keeping stored pass (len %u)",
               (unsigned)pass.length());
      } else if (pass.length() == 0 && ssid.length() && ssid != cfg_->wifi().ssid) {
        FW_LOG(FW_L_WARN, "web", "wifi apply: empty pass for NEW ssid -> treating as open network");
      }
      if (ssid.length()) {
        FW_LOG(FW_L_INFO, "web", "PUT /api/config: wifi apply requested ssid='%s' pass_set=%d",
               ssid.c_str(), (int)(pass.length() > 0));
        // SYNCHRONOUS: blocks this handler until the attempt resolves (<= ~10 s).
        // The phone's connection to the AP will drop while mode=WIFI_STA; that is expected.
        wifi_->applySync(ssid, pass); // apply-with-revert (§8.1)
        FW_LOG(FW_L_INFO, "web", "PUT /api/config: wifi apply returned; state=%s last_err='%s'",
               WifiManager::stateName(wifi_->state()), wifi_->lastError().c_str());
      } else {
        FW_LOG(FW_L_WARN, "web", "PUT /api/config: wifi block without ssid - ignored");
      }
      const bool ap = wfj["ap_mode"] | cfg_->wifi().ap_mode;
      if (ap != cfg_->wifi().ap_mode) wifi_->setMode(ap);
    }

    req->send(200, "application/json", changed ? "{\"ok\":true}" : "{\"ok\":true,\"note\":\"no changes\"}");
  }, nullptr, onBody);

  // ---- /api/cameras (drives UI canvas sizing; DESIGN.md §3.3) ----
  server.on(AsyncURIMatcher::exact("/api/cameras"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    JsonDocument doc;
    JsonObject c = doc.to<JsonObject>();
    if (cam_) {
      const auto& caps = cam_->caps();
      c["name"] = caps.name;
      c["width"] = caps.width;
      c["height"] = caps.height;
      c["max_fps"] = caps.max_fps;
      c["push_source"] = caps.push_source;
      c["actual_fps"] = cam_->actualFps();
    } else {
      c["error"] = "no camera backend";
    }
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // ---- /api/ota (roadmap M3): A/B firmware upload ----
  // BUILD OPTION: compiled in only when FW_ENABLE_OTA=1 (platformio env
  // esp32dev_ota); disabled builds answer 501. POST the raw firmware.bin
  // (Content-Type: application/octet-stream). With the A/B partition table
  // in play, Update.begin(U_FLASH) writes the slot that is NOT currently
  // booting (otadata picks it); Update.end(true) verifies the image and
  // flips the boot target. Rollback after a bad flash is app-level:
  // main.cpp otaBootGuard(). Same bearer-token guard as the rest of the API
  // — set a token before trusting an untrusted LAN.
  server.on(AsyncURIMatcher::exact("/api/ota"), HTTP_POST,
            [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
#if FW_ENABLE_OTA
    if (Update.end(true)) {
      FW_LOG(FW_L_WARN, "ota", "firmware update committed - rebooting into the new slot");
      req->send(200, "application/json", "{\"ok\":true,\"rebooting\":true}");
      delay(1500); // let the response flush before the reboot
      esp_restart();
    } else {
      const String err = Update.errorString();
      FW_LOG(FW_L_ERROR, "ota", "firmware update FAILED: %s", err.c_str());
      req->send(500, "application/json", "{\"error\":\"update failed\"}");
    }
#else
    req->send(501, "text/plain", "OTA not enabled in this build (FW_ENABLE_OTA=1)\r\n");
#endif
  },
            nullptr,
            [this, guard](AsyncWebServerRequest* req, uint8_t* data, size_t len,
                          size_t index, size_t total) {
#if FW_ENABLE_OTA
    if (!guard(req)) {
      if (index == 0) Update.abort();
      return;
    }
    if (index == 0) {
      FW_LOG(FW_L_INFO, "ota", "firmware upload starting: %u bytes", (unsigned)total);
      if (!Update.begin(total ? total : UPDATE_SIZE_UNKNOWN, U_FLASH)) {
        FW_LOG(FW_L_ERROR, "ota", "Update.begin failed: %s", Update.errorString());
        Update.abort();
      }
    }
    if (len && !Update.write(data, len)) {
      FW_LOG(FW_L_ERROR, "ota", "Update.write failed: %s", Update.errorString());
      Update.abort();
    }
#else
    (void)data; (void)len; (void)index; (void)total; (void)req;
#endif
  });

  // ---- /api/events (webhook log ring) ----
  server.on(AsyncURIMatcher::exact("/api/events"), HTTP_GET, [this, guard](AsyncWebServerRequest* req) {
    if (!guard(req)) { req->send(401); return; }
    size_t limit = 64;
    const auto p = req->getParam("limit");
    if (p && p->value().toInt() > 0) limit = min((size_t)p->value().toInt(), WebhookEngine::LOG_CAP);
    static LogEntry entries[WebhookEngine::LOG_CAP]; // single-user assumption
    const size_t n = hooks_->recentLog(entries, limit);
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (size_t i = 0; i < n; i++) {
      JsonObject e = arr.add<JsonObject>();
      e["ts_uptime_ms"] = entries[i].ts_uptime_ms;
      e["rule_id"] = entries[i].rule_id.c_str();
      e["event"] = entries[i].event.c_str();
      e["ok"] = entries[i].ok;
      e["detail"] = entries[i].detail.c_str();
    }
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // ---- WebSocket live stream (DESIGN.md §4.4) ----
  static AsyncWebSocket wsLive("/ws/live");
  g_wsLive = &wsLive;
  // v3: authentication happens at the HTTP handshake stage. Returning false
  // yields a plain 401 before any socket is opened — cleaner than connecting
  // and then closing with 1008 (v2 style). Browsers can't set headers on WS
  // handshakes, so ?token=... is accepted as well.
  wsLive.handleHandshake([this](AsyncWebServerRequest* req) -> bool {
    const auto& sys = cfg_->system();
    if (!sys.auth_enabled || sys.token[0] == '\0') return true;
    String tok;
    const auto p = req->getParam("token");
    if (p && p->value().length()) tok = p->value();
    else {
      const String h = req->header("Authorization");
      if (h.startsWith("Bearer ")) tok = h.substring(7);
    }
    return tok.length() > 0 && tok == sys.token;
  });
  server.addHandler(&wsLive);

  xTaskCreatePinnedToCore(broadcasterTask, "ws_bcast", 6144, this, 2, nullptr, 1);
  httpd.begin();
}

void WebServer::broadcasterTask(void* arg) {
  auto* self = static_cast<WebServer*>(arg);
  static uint8_t outbuf[FW_ENVELOPE_SIZE + MAX_PIXELS * sizeof(uint16_t)];
  uint32_t lastGen = 0; // hub generation already sent (0 = nothing yet)

  for (;;) {
    vTaskDelay(20); // delivery-latency cap: a new frame reaches clients within ~20 ms
    if (!g_wsLive || g_wsLive->count() == 0) continue; // no listeners: skip the copy entirely

    // Never re-broadcast a stale frame: send only when a NEW frame has been
    // published since the last broadcast. A fixed-timer resend inflated the
    // client's "recv fps" (~45/s) above the sensor's real capture rate (~30/s)
    // with duplicate frames — the UI must not see more than we can capture.
    const uint32_t gen = self->hub_->generation();
    if (gen == lastGen) continue;

    // Drop, don't OOM: each in-flight frame pins a ~10 KB heap buffer until
    // every client has sent it. If the heap is tight (stalled clients,
    // fragmentation), dropping this frame is far better than a bad_alloc ->
    // std::terminate() -> abort of the whole device.
    if (ESP.getFreeHeap() < 24 * 1024) { self->ws_drops_++; continue; }

    uint16_t w = 0, h = 0;
    FrameHub::Stats st{};
    if (!self->hub_->acquire(reinterpret_cast<uint16_t*>(outbuf + FW_ENVELOPE_SIZE), w, h, st)) continue;
    const size_t npx = static_cast<size_t>(w) * h;
    buildEnvelope(outbuf, w, h, self->hub_->generation(), st);

    // v3 broadcast: one shared buffer enqueued to every client under the
    // library's internal lock (no manual list iteration / lifetime issues).
    // WS_MAX_QUEUED_MESSAGES=1 (build flag): a busy client discards this
    // frame instead of queueing it — latest-wins, bounded pinning.
    const size_t len = FW_ENVELOPE_SIZE + npx * sizeof(uint16_t);
    AsyncWebSocketSharedBuffer buf;
    try {
      buf = std::make_shared<std::vector<uint8_t>>(outbuf, outbuf + len);
    } catch (const std::bad_alloc&) {
      self->ws_drops_++; // heap pressure: drop this frame rather than crash
      continue;
    }
    const auto status = g_wsLive->binaryAll(buf);
    if (status != AsyncWebSocket::ENQUEUED) self->ws_drops_++; // some client(s) dropped it
    lastGen = gen; // latest-wins: a client that missed it is already behind
  }
}
