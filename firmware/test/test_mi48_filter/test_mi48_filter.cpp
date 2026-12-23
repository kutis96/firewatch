// SPDX-License-Identifier: MIT
// MI48 FILTER_CONTROL (0xD0) byte packing (camera/mi48_filter.h).
// Bit layout per datasheet v3.1.3 Tables 19-21.
#include <unity.h>

#include "camera/mi48_filter.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

void test_defaults(void) {
  // FilterCfg defaults: temporal on, rollavg off, median off.
  const FilterCfg f;
  TEST_ASSERT_EQUAL_HEX8(0x03, fw::packFilterCtrl(f)); // TEMPORAL_ENABLE|TEMPORAL_INIT
}

void test_temporal_init_always_set(void) {
  FilterCfg f;
  f.temporal_enable = false;
  TEST_ASSERT_EQUAL_HEX8(0x02, fw::packFilterCtrl(f)); // INIT only
}

void test_all_on_3x3(void) {
  FilterCfg f;
  f.temporal_enable = true;
  f.rollavg_enable = true;
  f.median_enable = true;
  f.median_kernel = 0; // 3x3
  TEST_ASSERT_EQUAL_HEX8(0x01 | 0x02 | 0x04 | 0x40, fw::packFilterCtrl(f));
}

void test_all_on_5x5(void) {
  FilterCfg f;
  f.temporal_enable = true;
  f.rollavg_enable = true;
  f.median_enable = true;
  f.median_kernel = 1; // 5x5
  TEST_ASSERT_EQUAL_HEX8(0x01 | 0x02 | 0x04 | 0x20 | 0x40, fw::packFilterCtrl(f));
}

void test_kernel_bit_independent_of_enable(void) {
  // MEDIAN_KERNEL_SELECT is written regardless of MEDIAN_ENABLE (matches the
  // datasheet: kernel select is a separate bit; harmless while disabled).
  FilterCfg f;
  f.temporal_enable = false; // isolate the median bits
  f.median_enable = false;
  f.median_kernel = 1;
  TEST_ASSERT_EQUAL_HEX8(0x02 | 0x20, fw::packFilterCtrl(f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_defaults);
  RUN_TEST(test_temporal_init_always_set);
  RUN_TEST(test_all_on_3x3);
  RUN_TEST(test_all_on_5x5);
  RUN_TEST(test_kernel_bit_independent_of_enable);
  return UNITY_END();
}