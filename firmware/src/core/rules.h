#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — thermal rules with hysteresis/dwell/cooldown (DESIGN.md §5).
//
// Thresholds are stored in canonical form (uint16, K x 10) and compared
// against canonical frame values. The UI converts to/from display units.

#include <Arduino.h>
#include <vector>

#include <ArduinoJson.h>

#include "fw.h"

struct WebhookHeader { char name[32] = ""; char value[80] = ""; };

struct WebhookCfg {
  String url;
  String method = "POST"; // v1: GET|POST|PUT|PATCH (core HTTPClient has no DELETE/HEAD)
  String body_template;   // optional {{placeholder}} template; empty = default JSON schema
  WebhookHeader headers[4];
};

struct Rule {
  String id;               // stable slug, used in URLs and payloads
  String name;
  bool enabled = true;
  String metric = "max";   // v1: "max" | "mean" over ROI ("rise" reserved for v1.1)
  float roi_x = 0.0f, roi_y = 0.0f, roi_w = 1.0f, roi_h = 1.0f; // normalized 0..1

  int32_t thr_hi_canon = celsiusToCanon(85.0f);
  int32_t thr_lo_canon = celsiusToCanon(80.0f); // hysteresis low bound (default band: 5 K)
  uint32_t dwell_ms = 500;      // must exceed hi for this long before firing
  uint32_t cooldown_ms = 60000; // min interval between repeated ALARM firings
  bool fire_on_resolve = true;

  WebhookCfg webhook{};

  // ---- runtime state (not persisted) ----
  enum class State { NORMAL, ALARM };
  State state = State::NORMAL;
  uint32_t since_hi_ms = 0;   // anchor for dwell accumulation
  uint32_t last_fire_ms = 0;
};

enum class RuleEvent { NONE, ALARM, RESOLVE };

struct EvalContext {
  const uint16_t* pixels; // canonical frame (K x 10)
  uint16_t w, h;
  uint32_t now_ms;        // uptime ms
  uint32_t frame_index;   // circular wire index (DESIGN.md §4.3)
};

class RulesStore {
public:
  static constexpr size_t MAX_RULES = 8;

  void begin();                       // load from NVS (or seed a default rule)
  bool save() const;                  // persist to NVS

  Rule* find(const String& id);
  Rule* create(const String& id, const String& name);
  bool remove(const String& id);
  size_t count() const { return rules_.size(); }
  Rule& at(size_t i) { return rules_[i]; }
  const Rule& at(size_t i) const { return rules_[i]; }

  // Evaluate one rule against the current frame (DESIGN.md §5.2 state machine).
  static RuleEvent evaluate(Rule& r, const EvalContext& ctx);

private:
  bool loadFromNvs();
  std::vector<Rule> rules_;
};

// Parse one rule from a JSON object (API-facing schema). Returns false on any
// validation failure. Used by the web server for POST/PUT /api/rules.
bool ruleFromJson(const JsonVariant& v, Rule& r);
