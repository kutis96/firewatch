#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — thermal rules with hysteresis/dwell/cooldown (DESIGN.md §5).
//
// Thresholds are stored in canonical form (uint16, K x 10) and compared
// against canonical frame values. The UI converts to/from display units.

#include <Arduino.h>
#include <atomic>
#include <vector>

#include <ArduinoJson.h>

#include "fw.h"
#include "core/rule_logic.h"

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

  // Heavy logic lives in Arduino-free core/rule_logic.h (host-testable,
  // DESIGN.md §10 M1). These defaults match the v1 flat fields:
  // hi=85 C, lo=80 C, dwell 500 ms, cooldown 60 s.
  fw::RuleThresholds thr{ celsiusToCanon(85.0f), celsiusToCanon(80.0f), 500, 60000, true };
  fw::RuleRuntime rt{};       // runtime state (not persisted)

  WebhookCfg webhook{};

  // Legacy alias so existing `Rule::State::ALARM` references keep working.
  using State = fw::RuleState;
};

using RuleEvent = ::fw::RuleEvent;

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

  // Cross-task alarm indicator for the status LED (written by the rules
  // task, read by the UI task): true when ANY rule is currently in ALARM.
  // Relaxed atomic by design — the LED samples every 20 ms, so a one-tick
  // lag is irrelevant, and it avoids locking a vector the web task may
  // resize concurrently.
  bool anyAlarm() const { return any_alarm_.load(std::memory_order_relaxed); }
  void noteAlarmState(bool any) { any_alarm_.store(any, std::memory_order_relaxed); }

  // Evaluate one rule against the current frame (DESIGN.md §5.2 state
  // machine; the transition itself is the pure fw::ruleAdvance).
  static RuleEvent evaluate(Rule& r, const EvalContext& ctx);

private:
  bool loadFromNvs();
  std::vector<Rule> rules_;
  std::atomic<bool> any_alarm_{false};
};

// Parse one rule from a JSON object (API-facing schema). Returns false on any
// validation failure. Used by the web server for POST/PUT /api/rules.
bool ruleFromJson(const JsonVariant& v, Rule& r);
