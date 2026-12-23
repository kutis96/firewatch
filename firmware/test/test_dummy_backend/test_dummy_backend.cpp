// SPDX-License-Identifier: MIT
// FireWatch — ThermalBackend contract test, exercised with the synthetic
// dummy backend (DESIGN.md §10 M2).
//
// The dummy backend is the reference implementation of the ThermalBackend
// contract; these tests pin the behavior every backend must provide (or
// honestly refuse), so a future MLX90640 backend can be validated by
// reusing this suite against it.
#include <unity.h>

#include <cstring>

#include "camera/backend_i.h"
#include "camera/dummy.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

// Same budget the pipeline uses (core/framehub.h MAX_PIXELS); duplicated
// here because framehub.h is Arduino-bound, this suite is not.
static constexpr uint32_t kMaxPixels = 5120;

static uint16_t buf[kMaxPixels];

void test_caps_identity(void) {
  Dummy cam;
  const CameraCaps& c = cam.caps();
  TEST_ASSERT_EQUAL_STRING("dummy", c.name);
  TEST_ASSERT_EQUAL_UINT16(32, c.width);
  TEST_ASSERT_EQUAL_UINT16(24, c.height);
  TEST_ASSERT_TRUE(c.width * c.height <= kMaxPixels); // pipeline buffer budget
  TEST_ASSERT_FALSE(c.push_source);                   // polled, not D_READY
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.7f, c.max_fps);
}

void test_begin_end(void) {
  Dummy cam;
  BackendCfg cfg{};
  TEST_ASSERT_TRUE(cam.begin(cfg));
  cam.end(); // no-op contract: must not crash, must not require begin() first
}

void test_readframe_fills_canonical_values(void) {
  Dummy cam;
  BackendCfg cfg{};
  TEST_ASSERT_TRUE(cam.begin(cfg));
  for (int i = 0; i < 5; i++) {
    TEST_ASSERT_TRUE(cam.readFrame(buf, 250));
    for (uint32_t p = 0; p < 32u * 24u; p++) {
      // Canonical K x 10, plausible LWIR span: 200.0 K .. 400.0 K.
      TEST_ASSERT_GREATER_OR_EQUAL(2000, buf[p]);
      TEST_ASSERT_LESS_OR_EQUAL(4000, buf[p]);
    }
  }
  cam.end();
}

void test_scene_is_deterministic_across_instances(void) {
  // dummyScene is a pure function of (w, h, frame): two independent backends
  // must produce byte-identical frames. This is what makes host-side pinning
  // of the scene possible at all.
  uint16_t a[kMaxPixels], b[kMaxPixels];
  constexpr size_t kSceneBytes = 32u * 24u * sizeof(uint16_t);
  fw::dummyScene(a, 32, 24, 7);
  fw::dummyScene(a, 32, 24, 7); // same instance repeated: stable
  fw::dummyScene(b, 32, 24, 7);
  TEST_ASSERT_EQUAL_MEMORY(a, b, kSceneBytes);

  // ...and it actually varies with the frame counter.
  uint16_t c[kMaxPixels];
  fw::dummyScene(c, 32, 24, 8);
  int differing = 0;
  for (uint32_t p = 0; p < 32u * 24u; p++) differing += (a[p] != c[p]);
  TEST_ASSERT_GREATER_THAN(100, differing);
}

void test_scene_has_hot_and_cold_material(void) {
  // The synthetic scene must contain a hotspot well above ambient and a
  // cool blob below it — otherwise rules/ROI tests have nothing to bite on.
  fw::dummyScene(buf, 32, 24, 0);
  uint16_t lo = 65535, hi = 0;
  for (uint32_t p = 0; p < 32u * 24u; p++) {
    if (buf[p] < lo) lo = buf[p];
    if (buf[p] > hi) hi = buf[p];
  }
  TEST_ASSERT_GREATER_THAN(3000, hi); // hotspot: > 300.0 K
  TEST_ASSERT_LESS_THAN(2925, lo);    // cool blob: < 292.5 K
}

void test_frames_advance(void) {
  Dummy cam;
  BackendCfg cfg{};
  TEST_ASSERT_TRUE(cam.begin(cfg));
  uint16_t first[kMaxPixels];
  TEST_ASSERT_TRUE(cam.readFrame(first, 250));
  bool any_diff = false;
  for (int i = 0; i < 40; i++) {
    TEST_ASSERT_TRUE(cam.readFrame(buf, 250));
    any_diff |= std::memcmp(first, buf, 32u * 24u * sizeof(uint16_t)) != 0;
  }
  TEST_ASSERT_TRUE(any_diff);
  TEST_ASSERT_EQUAL_UINT32(41, cam.framesRead());
  cam.end();
}

void test_fps_clamps_to_caps(void) {
  Dummy cam;
  BackendCfg cfg{};
  TEST_ASSERT_TRUE(cam.begin(cfg));
  TEST_ASSERT_TRUE(cam.setFps(1000.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.7f, cam.actualFps()); // clamped to max
  TEST_ASSERT_TRUE(cam.setFps(0.001f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, cam.actualFps()); // clamped to floor
  TEST_ASSERT_TRUE(cam.setFps(4.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f, cam.actualFps()); // plausible: honored
  cam.end();
}

void test_filters_honestly_unsupported(void) {
  // Contract: setFilters returns false when unsupported, and the pipeline
  // must tolerate that (server.cpp logs and carries on). The dummy must NOT
  // pretend to filter.
  Dummy cam;
  BackendCfg cfg{};
  TEST_ASSERT_TRUE(cam.begin(cfg));
  FilterCfg f{};
  TEST_ASSERT_FALSE(cam.setFilters(f));
  cam.end();
}

void test_no_hardware_strobe_edges(void) {
  Dummy cam;
  TEST_ASSERT_EQUAL_UINT32(0, cam.sourceEdges());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_caps_identity);
  RUN_TEST(test_begin_end);
  RUN_TEST(test_readframe_fills_canonical_values);
  RUN_TEST(test_scene_is_deterministic_across_instances);
  RUN_TEST(test_scene_has_hot_and_cold_material);
  RUN_TEST(test_frames_advance);
  RUN_TEST(test_fps_clamps_to_caps);
  RUN_TEST(test_filters_honestly_unsupported);
  RUN_TEST(test_no_hardware_strobe_edges);
  return UNITY_END();
}