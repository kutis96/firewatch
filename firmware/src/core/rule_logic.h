#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — pure rule logic: hysteresis/dwell/cooldown state machine and
// ROI clamping. NO Arduino dependencies on purpose: this header compiles for
// the host (env:native) so the heavy logic is unit-testable (DESIGN.md §10 M1).
// The Arduino-facing Rule struct embeds these types; firmware code stays thin.

#include <cstdint>

namespace fw {

enum class RuleState : uint8_t { NORMAL, ALARM };
enum class RuleEvent : uint8_t { NONE, ALARM, RESOLVE };

// Persisted thresholds (canonical units: uint16 K x 10; see DESIGN.md §4.1).
struct RuleThresholds {
  int32_t hi = 0;             // fire when metric >= hi
  int32_t lo = 0;             // resolve when metric <= lo (hysteresis band)
  uint32_t dwell_ms = 500;    // must stay >= hi for this long before firing
  uint32_t cooldown_ms = 60000; // min interval between repeated ALARM firings
  bool fire_on_resolve = true;
};

// Mutable runtime state of one rule (not persisted).
struct RuleRuntime {
  RuleState state = RuleState::NORMAL;
  uint32_t since_hi_ms = 0; // anchor for dwell accumulation (0 = not anchored)
  uint32_t last_fire_ms = 0;
};

// Advance one rule's state machine by a single metric sample. Semantics
// (DESIGN.md §5.2):
//   NORMAL: sample >= hi anchors the dwell window; the first sample at or
//   after anchor+dwell promotes to ALARM and fires. Any sample < hi resets
//   the anchor.
//   ALARM:  sample <= lo resolves (emits RESOLVE unless suppressed). While
//   still hot, ALARM re-fires at most once per cooldown_ms.
inline RuleEvent ruleAdvance(RuleRuntime& rt, const RuleThresholds& t,
                             int32_t value, uint32_t now_ms) {
  switch (rt.state) {
    case RuleState::NORMAL:
      if (value >= t.hi) {
        if (rt.since_hi_ms == 0) {
          rt.since_hi_ms = now_ms; // anchor dwell accumulation
        } else if (now_ms - rt.since_hi_ms >= t.dwell_ms) {
          rt.state = RuleState::ALARM;
          rt.last_fire_ms = now_ms;
          return RuleEvent::ALARM;
        }
      } else {
        rt.since_hi_ms = 0; // dropped below hi: restart accumulation
      }
      break;

    case RuleState::ALARM:
      if (value <= t.lo) {
        rt.state = RuleState::NORMAL;
        rt.since_hi_ms = 0;
        return t.fire_on_resolve ? RuleEvent::RESOLVE : RuleEvent::NONE;
      }
      if (now_ms - rt.last_fire_ms >= t.cooldown_ms) {
        rt.last_fire_ms = now_ms; // still hot: re-fire within cooldown bounds
        return RuleEvent::ALARM;
      }
      break;
  }
  return RuleEvent::NONE;
}

// ROI in pixel space, half-open [x0,x1) x [y0,y1). Degenerate/out-of-range
// input falls back to the full frame (same policy as ruleFromJson validation).
struct RoiPixels {
  uint32_t x0, y0, x1, y1;
};

inline RoiPixels roiToPixels(float rx, float ry, float rw, float rh,
                             uint32_t w, uint32_t h) {
  if (w == 0 || h == 0) return RoiPixels{0, 0, 0, 0};
  auto clampf = [](float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  };
  const uint32_t x0 = static_cast<uint32_t>(clampf(rx * static_cast<float>(w), 0.0f, static_cast<float>(w - 1)));
  const uint32_t y0 = static_cast<uint32_t>(clampf(ry * static_cast<float>(h), 0.0f, static_cast<float>(h - 1)));
  const size_t fx1 = static_cast<size_t>((rx + rw) * static_cast<float>(w));
  const size_t fy1 = static_cast<size_t>((ry + rh) * static_cast<float>(h));
  const uint32_t x1 = fx1 < w ? static_cast<uint32_t>(fx1) : w;
  const uint32_t y1 = fy1 < h ? static_cast<uint32_t>(fy1) : h;
  if (x1 <= x0 || y1 <= y0) return RoiPixels{0, 0, w, h}; // degenerate: full frame
  return RoiPixels{x0, y0, x1, y1};
}

} // namespace fw