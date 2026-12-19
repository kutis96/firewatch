// SPDX-License-Identifier: MIT
#include "core/webhooks.h"
#include "fw_log.h"

#include <WiFi.h>       // WiFiClient + macAddress (deviceId)
#include <HTTPClient.h>
#include <time.h>

namespace {
String deviceId() {
  static String id;
  if (id.length() == 0) {
    const String mac = WiFi.macAddress(); // e.g. AA:BB:CC:DD:EE:FF
    id = mac.substring(mac.indexOf(':') + 1); // "DD:EE:FF"
    for (auto& ch : id) if (ch == ':') ch = '-';
    id.toUpperCase();
  }
  return id;
}

// {{placeholder}} substitution (DESIGN.md §6.2). Unknown tokens render empty.
String renderTemplate(const String& tpl, const HookEvent& ev) {
  struct P { const char* name; String value; };
  const time_t now = time(nullptr);
  char roi_buf[96];
  snprintf(roi_buf, sizeof(roi_buf), "%.3f,%.3f,%.3f,%.3f", ev.roi_x, ev.roi_y, ev.roi_w, ev.roi_h);
  const P table[] = {
    {"device_id", deviceId()},
    {"rule_id", ev.rule_id},
    {"rule_name", ev.rule_name},
    {"event", ev.event_type},
    {"state", String(ev.state)},
    {"prev_state", String(ev.prev_state)},
    {"roi", String(roi_buf)},
    {"metric", ev.metric},
    {"value", String(ev.value_canon)},
    {"threshold_hi", String(ev.thr_hi)},
    {"threshold_lo", String(ev.thr_lo)},
    {"max", String(ev.max_raw)},
    {"min", String(ev.min_raw)},
    {"mean", String(ev.mean_raw)},
    {"frame_index", String(ev.frame_index & 0xFFFF)}, // circular wire index (DESIGN.md §4.3)
    {"ts_uptime_ms", String(ev.ts_uptime_ms)},
    {"ts_epoch_s", now > 1700000000 ? String((uint32_t)now) : String("0")},
  };
  String out = tpl;
  for (const auto& p : table) {
    const String token = String("{{") + p.name + "}}";
    size_t pos = 0;
    while ((pos = out.indexOf(token, pos)) != -1) { // Arduino String: -1 == not found
      // No positional replace() in the core String class: splice manually.
      out = out.substring(0, pos) + p.value + out.substring(pos + token.length());
      pos += p.value.length(); // continue past the replacement (avoids re-scanning it)
    }
  }
  return out;
}

// v1 webhook verbs: GET/POST/PUT/PATCH. The core HTTPClient exposes no
// DELETE()/HEAD() (or generic request()), so those are not offered.
bool hasBodyMethod(const String& m) { return m != "GET"; }

String defaultBody(const HookEvent& ev) {
  JsonDocument doc; // ArduinoJson (approved dependency)
  const time_t now = time(nullptr);
  doc["device_id"] = deviceId();
  doc["rule_id"] = ev.rule_id.c_str();
  doc["rule_name"] = ev.rule_name.c_str();
  doc["event"] = ev.event_type.c_str();
  doc["state"] = ev.state;
  doc["prev_state"] = ev.prev_state;
  JsonObject roi = doc["roi"].to<JsonObject>();
  roi["x"] = ev.roi_x; roi["y"] = ev.roi_y; roi["w"] = ev.roi_w; roi["h"] = ev.roi_h;
  doc["metric"] = ev.metric.c_str();
  doc["value_canon"] = ev.value_canon; // canonical u16 K x 10 (DESIGN.md §4.1)
  doc["threshold_hi"] = ev.thr_hi;
  doc["threshold_lo"] = ev.thr_lo;
  doc["max"] = ev.max_raw;
  doc["min"] = ev.min_raw;
  doc["mean"] = ev.mean_raw;
  doc["frame_index"] = ev.frame_index & 0xFFFF;
  doc["ts_uptime_ms"] = ev.ts_uptime_ms;
  doc["ts_epoch_s"] = now > 1700000000 ? (uint32_t)now : 0;
  String out;
  serializeJson(doc, out);
  return out;
}

} // namespace

void WebhookEngine::begin() {
  mtx_ = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(workerTask, "webhooks", 8192, this, 2, nullptr, 0);
}

bool WebhookEngine::enqueue(const HookEvent& ev) {
  if (!mtx_) return false;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  if (count_ >= QUEUE_CAP) {
    // Drop oldest (bounded queue per DESIGN.md §6.3).
    Slot* old = &slots_[head_];
    head_ = (head_ + 1) % QUEUE_CAP;
    count_--;
    old->used = false;
    overflow_++;
  }
  const size_t idx = (head_ + count_) % QUEUE_CAP;
  slots_[idx].ev = ev; // String copies
  slots_[idx].used = true;
  count_++;
  xSemaphoreGive(mtx_);
  return true;
}

size_t WebhookEngine::recentLog(LogEntry* out, size_t limit) const {
  if (!out || !mtx_) return 0;
  if (limit > LOG_CAP) limit = LOG_CAP;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  const size_t n = log_n_;
  size_t got = 0;
  for (size_t i = 0; i < limit && i < n; i++) {
    out[i] = log_[(log_head_ - n + i + LOG_CAP) % LOG_CAP]; // oldest first
    got++;
  }
  xSemaphoreGive(mtx_);
  return got;
}

void WebhookEngine::logResult(const HookEvent& ev, bool ok, const String& detail) {
  if (!mtx_) return;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  log_[log_head_] = LogEntry{millis(), ev.rule_id, ev.event_type, detail, ok};
  log_head_ = (log_head_ + 1) % LOG_CAP;
  if (log_n_ < LOG_CAP) log_n_++;
  xSemaphoreGive(mtx_);
}

bool WebhookEngine::sendWithRetry(const HookEvent& ev, String& lastDetail) {
  const bool hasBody = hasBodyMethod(ev.wh.method);
  const String body = hasBody ? (ev.wh.body_template.length() ? renderTemplate(ev.wh.body_template, ev)
                                                              : defaultBody(ev))
                              : String();

  static const uint32_t backoffMs[] = {1000, 5000, 30000}; // DESIGN.md §6.3
  for (size_t attempt = 0; attempt < 3; attempt++) {
    if (attempt > 0) delay(backoffMs[attempt - 1]);

    WiFiClient client;
    client.setTimeout(8000);
    HTTPClient http;
    if (!http.begin(client, ev.wh.url)) {
      lastDetail = "begin() failed";
      continue;
    }
    http.setTimeout(8000);
    for (const auto& h : ev.wh.headers) {
      if (h.name[0]) http.addHeader(h.name, h.value);
    }
    int code = -1;
    if (ev.wh.method == "GET") {
      code = http.GET();
    } else if (ev.wh.method == "PUT") {
      code = http.PUT(body);
    } else if (ev.wh.method == "PATCH") {
      code = http.PATCH(body);
    } else { // POST: the default for body-carrying methods
      http.addHeader("Content-Type", "application/json");
      code = http.POST(body.length() ? body : String("{}"));
    }
    http.end();

    if (code > 0 && code < 500) { // 2xx/3xx/4xx = delivered; 5xx/network = retryable
      lastDetail = String("HTTP ") + code;
      return true;
    }
    // Negative codes are transport-level failures (refused, timeout, DNS...).
    lastDetail = (code < 0) ? "network error" : ("HTTP " + String(code));
  }
  return false;
}

void WebhookEngine::workerTask(void* arg) {
  auto* self = static_cast<WebhookEngine*>(arg);
  for (;;) {
    HookEvent ev{};
    bool have = false;
    if (self->mtx_) {
      xSemaphoreTake(self->mtx_, portMAX_DELAY);
      if (self->count_ > 0) {
        ev = self->slots_[self->head_].ev;
        self->slots_[self->head_].used = false;
        self->head_ = (self->head_ + 1) % QUEUE_CAP;
        self->count_--;
        have = true;
      }
      xSemaphoreGive(self->mtx_);
    }
    if (!have) {
      delay(200); // idle poll; the queue is low-rate by design (cooldowns bound it)
      continue;
    }
    String detail;
    const bool ok = self->sendWithRetry(ev, detail);
    self->logResult(ev, ok, detail);
    FW_LOG(ok ? FW_L_INFO : FW_L_ERROR, "hook", "%s -> %s %s [%s] (%s)",
           ev.rule_name.c_str(), ev.wh.method.c_str(), ev.wh.url.c_str(),
           ev.event_type.c_str(), detail.c_str());
  }
}
