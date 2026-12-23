// SPDX-License-Identifier: MIT
// Rule state machine (hysteresis/dwell/cooldown) + ROI clamping.
// Thresholds are canonical (uint16 K x 10); tests use canon units directly.
#include <unity.h>

#include "core/rule_logic.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

namespace {

fw::RuleThresholds makeThr(int32_t hi, int32_t lo, uint32_t dwell = 500,
                           uint32_t cooldown = 60000, bool resolve = true) {
  fw::RuleThresholds t;
  t.hi = hi; t.lo = lo; t.dwell_ms = dwell; t.cooldown_ms = cooldown;
  t.fire_on_resolve = resolve;
  return t;
}

} // namespace

// ---- dwell ----------------------------------------------------------------

void test_below_hi_never_fires(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(/*hi=*/1000, /*lo=*/800);
  for (uint32_t now = 1000; now < 100000; now += 100) {
    TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                            (uint8_t)fw::ruleAdvance(rt, t, t.hi - 1, now));
  }
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleState::NORMAL, (uint8_t)rt.state);
}

void test_dwell_fires_only_after_window(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/500);
  // First sample above hi anchors the dwell window at t=1000.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1000));
  // Still inside the window.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1499));
  // Window elapsed -> ALARM, exactly once.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1500));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleState::ALARM, (uint8_t)rt.state);
}

void test_dwell_reset_when_dipping_below_hi(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/500);
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1000)); // anchor
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 999, 1300));  // dip resets
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1400)); // re-anchor
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1800)); // still < 500
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 1900)); // 1900-1400>=500
}

void test_boundary_value_equal_to_hi_fires(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/0); // dwell 0 -> fires on 2nd sample
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 100));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 200));
}

// ---- hysteresis ----------------------------------------------------------------

void test_hysteresis_band_holds_alarm(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/0);
  fw::ruleAdvance(rt, t, 1000, 100);
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 200));
  // Inside the band: stays in ALARM, no resolve.
  for (uint32_t now = 300; now < 60000; now += 1000) {
    TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                            (uint8_t)fw::ruleAdvance(rt, t, 900, now));
  }
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleState::ALARM, (uint8_t)rt.state);
  // Resolve needs <= lo.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::RESOLVE,
                          (uint8_t)fw::ruleAdvance(rt, t, 800, 60000));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleState::NORMAL, (uint8_t)rt.state);
}

void test_cooldown_bounds_refire_while_hot(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/0, /*cooldown=*/5000);
  fw::ruleAdvance(rt, t, 1200, 1000);                    // anchor
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 1000)); // fires (dwell 0)
  // Immediately hot: no re-fire inside the cooldown.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 3000));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 5999));
  // Cooldown elapsed: re-fire.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 6000));
  // ...and the next re-fire waits another full cooldown from 6000.
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 9000));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1200, 11000));
}

void test_fire_on_resolve_false_suppresses_resolve_event(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, 0, 60000, /*resolve=*/false);
  fw::ruleAdvance(rt, t, 1000, 100);
  fw::ruleAdvance(rt, t, 1000, 200); // ALARM
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 700, 300));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleState::NORMAL, (uint8_t)rt.state);
}

void test_rearm_after_resolve(void) {
  fw::RuleRuntime rt{};
  auto t = makeThr(1000, 800, /*dwell=*/0);
  fw::ruleAdvance(rt, t, 1000, 100);
  fw::ruleAdvance(rt, t, 1000, 200);            // ALARM
  fw::ruleAdvance(rt, t, 500, 300);             // RESOLVE
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::NONE,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 400)); // re-anchor
  TEST_ASSERT_EQUAL_UINT8((uint8_t)fw::RuleEvent::ALARM,
                          (uint8_t)fw::ruleAdvance(rt, t, 1000, 500)); // fires again
}

// ---- ROI clamping ----------------------------------------------------------------

void test_roi_maps_to_pixel_bounds(void) {
  const fw::RoiPixels r = fw::roiToPixels(0.25f, 0.5f, 0.5f, 0.5f, 80, 62);
  TEST_ASSERT_EQUAL_UINT32(20, r.x0);
  TEST_ASSERT_EQUAL_UINT32(31, r.y0);
  TEST_ASSERT_EQUAL_UINT32(60, r.x1);
  TEST_ASSERT_EQUAL_UINT32(62, r.y1);
}

void test_roi_full_frame_default(void) {
  const fw::RoiPixels r = fw::roiToPixels(0.0f, 0.0f, 1.0f, 1.0f, 80, 62);
  TEST_ASSERT_EQUAL_UINT32(0, r.x0);
  TEST_ASSERT_EQUAL_UINT32(0, r.y0);
  TEST_ASSERT_EQUAL_UINT32(80, r.x1);
  TEST_ASSERT_EQUAL_UINT32(62, r.y1);
}

void test_roi_degenerate_falls_back_to_full_frame(void) {
  // Zero width.
  fw::RoiPixels r = fw::roiToPixels(0.5f, 0.0f, 0.0f, 1.0f, 80, 62);
  TEST_ASSERT_EQUAL_UINT32(0, r.x0);
  TEST_ASSERT_EQUAL_UINT32(80, r.x1);
  // Zero height.
  r = fw::roiToPixels(0.0f, 0.5f, 1.0f, 0.0f, 80, 62);
  TEST_ASSERT_EQUAL_UINT32(0, r.y0);
  TEST_ASSERT_EQUAL_UINT32(62, r.y1);
  // Zero frame size.
  r = fw::roiToPixels(0.0f, 0.0f, 1.0f, 1.0f, 0, 0);
  TEST_ASSERT_EQUAL_UINT32(0, r.x1);
  TEST_ASSERT_EQUAL_UINT32(0, r.y1);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_below_hi_never_fires);
  RUN_TEST(test_dwell_fires_only_after_window);
  RUN_TEST(test_dwell_reset_when_dipping_below_hi);
  RUN_TEST(test_boundary_value_equal_to_hi_fires);
  RUN_TEST(test_hysteresis_band_holds_alarm);
  RUN_TEST(test_cooldown_bounds_refire_while_hot);
  RUN_TEST(test_fire_on_resolve_false_suppresses_resolve_event);
  RUN_TEST(test_rearm_after_resolve);
  RUN_TEST(test_roi_maps_to_pixel_bounds);
  RUN_TEST(test_roi_full_frame_default);
  RUN_TEST(test_roi_degenerate_falls_back_to_full_frame);
  return UNITY_END();
}