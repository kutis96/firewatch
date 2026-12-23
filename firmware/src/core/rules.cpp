// SPDX-License-Identifier: MIT
#include "core/rules.h"

#include <ArduinoJson.h>
#include <Preferences.h>

namespace {
constexpr const char* NS_RULES = "rules";
constexpr size_t MAX_BLOB = 8192; // NVS blob budget for all rules

void ruleToJson(const Rule& r, JsonVariant v) {
  v["id"] = r.id.c_str();
  v["name"] = r.name.c_str();
  v["enabled"] = r.enabled;
  v["metric"] = r.metric.c_str();
  JsonObject roi = v["roi"].to<JsonObject>();
  roi["x"] = r.roi_x;
  roi["y"] = r.roi_y;
  roi["w"] = r.roi_w;
  roi["h"] = r.roi_h;
  v["threshold_hi"] = r.thr.hi; // canonical u16 K x 10 (DESIGN.md §4.1)
  v["threshold_lo"] = r.thr.lo;
  v["dwell_ms"] = r.thr.dwell_ms;
  v["cooldown_ms"] = r.thr.cooldown_ms;
  v["fire_on_resolve"] = r.thr.fire_on_resolve;

  JsonObject wh = v["webhook"].to<JsonObject>();
  wh["url"] = r.webhook.url.c_str();
  wh["method"] = r.webhook.method.c_str();
  wh["body_template"] = r.webhook.body_template.c_str();
  JsonArray hs = wh["headers"].to<JsonArray>();
  for (const auto& h : r.webhook.headers) {
    if (h.name[0] == '\0') continue;
    JsonObject ho = hs.add<JsonObject>();
    ho["name"] = h.name;
    ho["value"] = h.value;
  }
}

} // namespace

// API-facing parser (declared in rules.h; must have external linkage).
bool ruleFromJson(const JsonVariant& v, Rule& r) {
  r.id = v["id"] | "";
  r.name = v["name"] | r.id;
  if (r.id.length() == 0 || r.id.length() > 48) return false;
  for (auto& ch : r.id) if (!isalnum(static_cast<unsigned char>(ch)) && ch != '-' && ch != '_') ch = '-';
  r.enabled = v["enabled"] | true;
  const String metric = v["metric"] | "max";
  if (metric != "max" && metric != "mean") return false; // "rise" is v1.1
  r.metric = metric;

  const JsonVariant roi = v["roi"];
  r.roi_x = roi["x"] | 0.0f;
  r.roi_y = roi["y"] | 0.0f;
  r.roi_w = roi["w"] | 1.0f;
  r.roi_h = roi["h"] | 1.0f;
  if (r.roi_x < 0 || r.roi_y < 0 || r.roi_w <= 0 || r.roi_h <= 0 ||
      r.roi_x + r.roi_w > 1.0001f || r.roi_y + r.roi_h > 1.0001f) {
    r.roi_x = r.roi_y = 0; r.roi_w = r.roi_h = 1; // fall back to full frame
  }

  r.thr.hi = v["threshold_hi"] | celsiusToCanon(85.0f);
  r.thr.lo = v["threshold_lo"] | (r.thr.hi - 50);
  if (r.thr.lo >= r.thr.hi) return false; // hysteresis band must be positive
  if (r.thr.hi < 10 || r.thr.hi > 6553) return false;

  r.thr.dwell_ms = v["dwell_ms"] | 500;
  if (r.thr.dwell_ms < 10) r.thr.dwell_ms = 10;
  if (r.thr.dwell_ms > 60000) r.thr.dwell_ms = 60000;
  r.thr.cooldown_ms = v["cooldown_ms"] | 60000;
  if (r.thr.cooldown_ms < 1000) r.thr.cooldown_ms = 1000;
  if (r.thr.cooldown_ms > 3600000) r.thr.cooldown_ms = 3600000;
  r.thr.fire_on_resolve = v["fire_on_resolve"] | true;

  const JsonVariant wh = v["webhook"];
  r.webhook.url = wh["url"] | "";
  if (r.webhook.url.length() == 0 || r.webhook.url.length() > 256) return false;
  String scheme = r.webhook.url.substring(0, min((size_t)8, r.webhook.url.length()));
  scheme.toLowerCase();
  if (!scheme.startsWith("http://") && !scheme.startsWith("https://")) return false;
  const String method = wh["method"] | "POST";
  // v1: GET/POST/PUT/PATCH (the core HTTPClient has no DELETE/HEAD verbs)
  r.webhook.method = (method == "GET" || method == "PUT" || method == "PATCH") ? method : "POST";
  r.webhook.body_template = wh["body_template"] | "";
  if (r.webhook.body_template.length() > 1024) return false;

  for (size_t i = 0; i < 4; i++) {
    const JsonVariant h = wh["headers"][i];
    r.webhook.headers[i] = WebhookHeader{};
    if (!h || !h.is<JsonObject>()) continue;
    strncpy(r.webhook.headers[i].name, (const char*)(h["name"] | ""), sizeof(r.webhook.headers[i].name) - 1);
    strncpy(r.webhook.headers[i].value, (const char*)(h["value"] | ""), sizeof(r.webhook.headers[i].value) - 1);
  }
  return true;
}

void RulesStore::begin() {
  if (!loadFromNvs()) {
    // First boot: seed one example rule so the UI has something to show.
    Rule r{};
    r.id = "example";
    r.name = "Example: full-frame max temperature";
    r.metric = "max";
    r.webhook.url = "http://192.168.1.1/api/shutdown";
    rules_.push_back(r);
    save();
  }
}

bool RulesStore::loadFromNvs() {
  // Read-WRITE open: creates the namespace on a fresh flash instead of
  // failing NOT_FOUND (read-only opens require it to already exist).
  Preferences p;
  if (!p.begin(NS_RULES, false)) return false;
  // NOTE: save() writes with putString (nvs_set_str). NVS enforces the item
  // type on read, so we MUST read it back with getString — a getBytes read of
  // a string-typed item fails with a type mismatch and silently loses all rules.
  char* blob = nullptr;
  bool ok = false;
  if (p.isKey("blob")) {
    const size_t len = p.getStringLength("blob"); // includes NUL (core convention)
    if (len > 0 && len <= MAX_BLOB) {
      blob = static_cast<char*>(malloc(len + 1));
      if (blob && p.getString("blob", blob, len) > 0) {
        JsonDocument doc;
        if (deserializeJson(doc, blob) == DeserializationError::Ok && doc.is<JsonArray>()) {
          for (const auto& el : doc.as<JsonArray>()) {
            Rule r{};
            if (ruleFromJson(el, r) && rules_.size() < MAX_RULES) rules_.push_back(r);
          }
          ok = !rules_.empty();
        }
      }
    }
  }
  free(blob);
  p.end();
  return ok;
}

bool RulesStore::save() const {
  // NOTE: read-WRITE open. A read-only handle fails NOT_FOUND on a fresh
  // flash (namespace absent) and would reject putString anyway.
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (const auto& r : rules_) ruleToJson(r, arr.add<JsonObject>());
  String out;
  serializeJson(doc, out);
  if (out.length() > MAX_BLOB) return false;

  Preferences p;
  if (!p.begin(NS_RULES, false)) return false;
  // Core put* returns strlen(value) on SUCCESS (0 on failure) — verify by
  // key presence, not by the return value.
  p.putString("blob", out.c_str());
  const bool ok = p.isKey("blob");
  p.end();
  return ok;
}

Rule* RulesStore::find(const String& id) {
  for (auto& r : rules_) if (r.id == id) return &r;
  return nullptr;
}

Rule* RulesStore::create(const String& id, const String& name) {
  if (rules_.size() >= MAX_RULES || find(id)) return nullptr;
  Rule r{};
  r.id = id;
  r.name = name.length() ? name : id;
  rules_.push_back(r);
  save();
  return &rules_.back();
}

bool RulesStore::remove(const String& id) {
  for (auto it = rules_.begin(); it != rules_.end(); ++it) {
    if (it->id == id) {
      rules_.erase(it);
      save();
      return true;
    }
  }
  return false;
}

RuleEvent RulesStore::evaluate(Rule& r, const EvalContext& ctx) {
  if (!r.enabled || !ctx.pixels) return RuleEvent::NONE;

  // ROI bounds in pixel space (pure, host-tested: core/rule_logic.h).
  const fw::RoiPixels roi = fw::roiToPixels(r.roi_x, r.roi_y, r.roi_w, r.roi_h,
                                            ctx.w, ctx.h);

  int32_t val = 0;
  uint32_t sum = 0, n = 0;
  for (uint32_t y = roi.y0; y < roi.y1; y++) {
    for (uint32_t x = roi.x0; x < roi.x1; x++) {
      const int32_t v = ctx.pixels[y * ctx.w + x];
      if (n == 0 || v > val) val = v;
      sum += v;
      n++;
    }
  }
  if (n == 0) return RuleEvent::NONE;
  if (r.metric == "mean") val = static_cast<int32_t>(sum / n);

  // State machine (DESIGN.md §5.2): hysteresis + dwell + cooldown.
  // The transition logic itself is the pure fw::ruleAdvance — unit-tested
  // on the host under env:native.
  return fw::ruleAdvance(r.rt, r.thr, val, ctx.now_ms);
}
