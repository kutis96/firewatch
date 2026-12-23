// SPDX-License-Identifier: MIT
// CRC-16/CCITT-FALSE — pinned against the MI48 datasheet check value and an
// independent table-driven reference implementation (both computed offline).
#include <unity.h>

#include "core/crc16.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

void test_datasheet_check_value(void) {
  // Datasheet v3.1.3: check=0x29B1 for the standard check message.
  const uint8_t msg[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_HEX16(0x29B1, fw::crc16CcittFalse(msg, sizeof(msg)));
}

void test_known_vectors(void) {
  // Vectors cross-checked against an independent table-driven implementation.
  const uint8_t a[] = {'A'};
  TEST_ASSERT_EQUAL_HEX16(0xB915, fw::crc16CcittFalse(a, sizeof(a)));

  const uint8_t hello[] = {'H', 'e', 'l', 'l', 'o', ',', ' ', 'w', 'o', 'r', 'l', 'd', '!'};
  TEST_ASSERT_EQUAL_HEX16(0x52D2, fw::crc16CcittFalse(hello, sizeof(hello)));

  const uint8_t three[] = {0x00, 0x01, 0x02};
  TEST_ASSERT_EQUAL_HEX16(0xDFEF, fw::crc16CcittFalse(three, sizeof(three)));
}

void test_empty_input_is_init_value(void) {
  TEST_ASSERT_EQUAL_HEX16(0xFFFF, fw::crc16CcittFalse(nullptr, 0));
}

void test_wordwise_le_matches_byte_order(void) {
  // The MI48 feeds each 16-bit word LITTLE-endian (lo, hi) to its CRC engine.
  // crc16WordsLE must equal feeding the same bytes in that order.
  const uint16_t words[] = {0x1234, 0xABCD, 0x0000, 0xFFFF, 0x0102};
  uint8_t bytes[sizeof(words)];
  for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); i++) {
    bytes[2 * i] = words[i] & 0xFF;
    bytes[2 * i + 1] = words[i] >> 8;
  }
  TEST_ASSERT_EQUAL_HEX16(fw::crc16CcittFalse(bytes, sizeof(bytes)),
                          fw::crc16WordsLE(words, sizeof(words) / sizeof(words[0])));
}

void test_update_is_incremental(void) {
  // crc16Update fed byte-by-byte must match the one-shot form.
  const uint8_t data[] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67};
  uint16_t crc = 0xFFFF;
  for (uint8_t b : data) crc = fw::crc16Update(crc, b);
  TEST_ASSERT_EQUAL_HEX16(fw::crc16CcittFalse(data, sizeof(data)), crc);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_datasheet_check_value);
  RUN_TEST(test_known_vectors);
  RUN_TEST(test_empty_input_is_init_value);
  RUN_TEST(test_wordwise_le_matches_byte_order);
  RUN_TEST(test_update_is_incremental);
  return UNITY_END();
}