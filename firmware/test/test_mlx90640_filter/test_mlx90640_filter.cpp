// SPDX-License-Identifier: MIT
// MLX90640 software filtering math (camera/mlx90640_filter.h): temporal/rollavg
// alpha mappings and the spatial median grid. Pure logic, host-tested.
#include <unity.h>

#include "camera/mlx90640_filter.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

using namespace fw::mlx;

void test_temporal_alpha_raw_at_zero(void) {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, temporalAlpha(0)); // strength 0 = raw frame
}

void test_temporal_alpha_monotonic(void) {
  // Higher strength -> more smoothing (alpha closer to 1).
  const float a50 = temporalAlpha(50);
  const float a500 = temporalAlpha(500);
  const float a4096 = temporalAlpha(4096);
  TEST_ASSERT_TRUE(a50 > a500);
  TEST_ASSERT_TRUE(a500 > a4096);
  TEST_ASSERT_TRUE(a4096 > temporalAlpha(65535));
}

void test_temporal_alpha_anchor(void) {
  // strength = 300 -> exp(-1), the mapping's anchor point.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.367879f, temporalAlpha(300));
}

void test_temporal_alpha_feel_scale(void) {
  // The scale is anchored for a MI48-like feel: the default strength 50 must
  // be a visible-but-mild effect (not raw), ~300 strong, ~1k heavy. This is
  // what keeps tens-to-hundreds in the working range instead of needing
  // thousands for any perceptible smoothing.
  TEST_ASSERT_TRUE(temporalAlpha(50) > 0.8f);    // beta ~ 0.15: mild
  TEST_ASSERT_TRUE(temporalAlpha(300) < 0.4f);   // strong
  TEST_ASSERT_TRUE(temporalAlpha(1000) < 0.05f); // heavy
}

void test_rollavg_alpha_identity_at_one(void) {
  // A 1-frame moving average is the frame itself.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rollavgAlpha(1));
}

void test_rollavg_alpha_monotonic(void) {
  // Larger N -> more smoothing (alpha FARTHER from 1: less weight on the
  // fresh frame, more on history).
  const float a2 = rollavgAlpha(2);
  const float a4 = rollavgAlpha(4);
  const float a8 = rollavgAlpha(8);
  TEST_ASSERT_TRUE(a2 > a4);
  TEST_ASSERT_TRUE(a4 > a8);
}

void test_rollavg_alpha_anchor(void) {
  // N=4 -> alpha = 2/5.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, rollavgAlpha(4));
}

void test_rollavg_alpha_clamps_below_one(void) {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, rollavgAlpha(1), rollavgAlpha(0));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, rollavgAlpha(1), rollavgAlpha(-5));
}

void test_combined_alpha_dominated_by_slower_stage(void) {
  // Cascade of two IIRs: the dominant time constant is the SLOWER stage,
  // so the effective alpha is at most as large as either stage's alone.
  const float c = combinedAlpha(50, 4);
  TEST_ASSERT_TRUE(c <= temporalAlpha(50));
  TEST_ASSERT_TRUE(c <= rollavgAlpha(4) + 1e-6f);
}

void test_combined_alpha_identity_when_temporal_raw(void) {
  // strength 0 -> temporal stage is identity -> combination == rollavg alone.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, rollavgAlpha(4), combinedAlpha(0, 4));
}

void test_median_3x3_constant_field(void) {
  float in[9] = {7, 7, 7, 7, 7, 7, 7, 7, 7};
  float out[9];
  medianGrid(in, 3, 3, 3, out);
  for (int i = 0; i < 9; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 7.0f, out[i]);
}

void test_median_3x3_single_hot_pixel(void) {
  // One hot pixel cannot win a 9-way median: center AND corner (clamp-to-edge
  // neighbourhoods) must both stay at the ambient value.
  float in[9] = {20, 20, 20, 20, 100, 20, 20, 20, 20};
  float out[9];
  medianGrid(in, 3, 3, 3, out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 20.0f, out[4]); // center
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 20.0f, out[0]); // corner (clamped neighbourhood)
}

void test_median_5x5_center_of_ramp(void) {
  float in[25];
  for (int i = 0; i < 25; ++i) in[i] = static_cast<float>(i + 1); // values 1..25
  float out[25];
  medianGrid(in, 5, 5, 5, out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 13.0f, out[12]); // center: median of 1..25 = 13
}

void test_median_1d_ramp_preserved(void) {
  // Single-row grid (h=1): clamp-to-edge neighbourhoods reduce to a 1-D
  // window; the median of a linear ramp is the center sample.
  float in[5] = {0, 1, 2, 3, 4};
  float out[5];
  medianGrid(in, 5, 1, 3, out);
  for (int i = 0; i < 5; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, static_cast<float>(i), out[i]);
}

void test_median_kernel_clamped_to_five(void) {
  // k outside [3,5] is clamped: a "7x7" request must behave exactly like 5x5.
  float in[25];
  for (int i = 0; i < 25; ++i) in[i] = static_cast<float>((i * 7) % 13 + 1);
  float out7[25], out5[25];
  medianGrid(in, 5, 5, 7, out7);
  medianGrid(in, 5, 5, 5, out5);
  for (int i = 0; i < 25; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, out5[i], out7[i]);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_temporal_alpha_raw_at_zero);
  RUN_TEST(test_temporal_alpha_monotonic);
  RUN_TEST(test_temporal_alpha_anchor);
  RUN_TEST(test_temporal_alpha_feel_scale);
  RUN_TEST(test_rollavg_alpha_identity_at_one);
  RUN_TEST(test_rollavg_alpha_monotonic);
  RUN_TEST(test_rollavg_alpha_anchor);
  RUN_TEST(test_rollavg_alpha_clamps_below_one);
  RUN_TEST(test_combined_alpha_dominated_by_slower_stage);
  RUN_TEST(test_combined_alpha_identity_when_temporal_raw);
  RUN_TEST(test_median_3x3_constant_field);
  RUN_TEST(test_median_3x3_single_hot_pixel);
  RUN_TEST(test_median_5x5_center_of_ramp);
  RUN_TEST(test_median_1d_ramp_preserved);
  RUN_TEST(test_median_kernel_clamped_to_five);
  return UNITY_END();
}
