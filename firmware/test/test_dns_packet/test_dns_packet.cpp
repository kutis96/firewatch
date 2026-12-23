// SPDX-License-Identifier: MIT
// FireWatch — captive-portal DNS response builder (net/dns_packet.h).
// Pins the exact bytes the AP-mode DNS responder sends back: ID echo,
// flags, counts, QNAME/QTYPE echo, and the A answer RR.
#include <unity.h>

#include <cstring>
#include <string>

#include "net/dns_packet.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

namespace {

// Build a minimal DNS query for `name` with the given type, like a phone would.
size_t makeQuery(uint8_t* buf, size_t cap, const std::string& name, uint16_t type,
                 uint16_t id = 0xBEEF) {
  if (cap < 64) return 0;
  size_t i = 0;
  buf[i++] = id >> 8; buf[i++] = id & 0xFF;   // ID
  buf[i++] = 0x01; buf[i++] = 0x00;           // flags: RD=1
  buf[i++] = 0x00; buf[i++] = 0x01;           // QDCOUNT=1
  buf[i++] = 0x00; buf[i++] = 0x00;           // ANCOUNT=0
  buf[i++] = 0x00; buf[i++] = 0x00;           // NSCOUNT=0
  buf[i++] = 0x00; buf[i++] = 0x00;           // ARCOUNT=0
  size_t first = i;                             // QNAME starts at offset 12
  (void)first;
  // QNAME: length-prefixed labels
  size_t pos = 0;
  while (pos < name.size()) {
    const size_t dot = name.find('.', pos);
    const size_t end = (dot == std::string::npos) ? name.size() : dot;
    const size_t len = end - pos;
    buf[i++] = (uint8_t)len;
    std::memcpy(buf + i, name.data() + pos, len);
    i += len;
    pos = end + 1;
  }
  buf[i++] = 0x00;                             // root label
  buf[i++] = type >> 8; buf[i++] = type & 0xFF;  // QTYPE
  buf[i++] = 0x00; buf[i++] = 0x01;             // QCLASS IN
  return i;
}

const uint8_t kIP[4] = {192, 168, 4, 1};

} // namespace

void test_a_query_gets_answer_pointing_at_us(void) {
  uint8_t pkt[128];
  const size_t q = makeQuery(pkt, sizeof(pkt), "detectportal.firefox.com", 0x0001);
  TEST_ASSERT_GREATER_THAN(12, q);

  const size_t r = fw::dnsBuildResponse(pkt, (int)q, sizeof(pkt), kIP);
  // header(12) + qname + 4 (type/class) + 16 (answer RR: ptr2+type2+class2+ttl4+len2+ip4)
  TEST_ASSERT_EQUAL_UINT(r, q + 16);

  // ID echoed; QR=1 set; RA=1, RCODE=0; ANCOUNT=1.
  TEST_ASSERT_EQUAL_HEX8(pkt[0], 0xBE);
  TEST_ASSERT_EQUAL_HEX8(pkt[1], 0xEF);
  TEST_ASSERT_EQUAL_HEX8(pkt[2] & 0x80, 0x80); // QR
  TEST_ASSERT_EQUAL_HEX8(pkt[3], 0x80);        // RA=1, RCODE=0
  TEST_ASSERT_EQUAL_HEX8(pkt[8], 0x00);
  TEST_ASSERT_EQUAL_HEX8(pkt[9], 0x01);        // ANCOUNT=1
  TEST_ASSERT_EQUAL_HEX8(pkt[10], 0x00);
  TEST_ASSERT_EQUAL_HEX8(pkt[11], 0x00);

  // QNAME echoed verbatim at offset 12 (that's what the pointer references).
  TEST_ASSERT_EQUAL_HEX8(pkt[12], 12); // "detectportal" = 12 chars
  TEST_ASSERT_EQUAL_MEMORY("detectportal", pkt + 13, 12);

  // Answer RR: pointer 0xC00C, TYPE A, CLASS IN, TTL 10, RDLEN 4, IP.
  const uint8_t* a = pkt + q;
  TEST_ASSERT_EQUAL_HEX8(a[0], 0xC0);
  TEST_ASSERT_EQUAL_HEX8(a[1], 0x0C);
  TEST_ASSERT_EQUAL_HEX16((a[2] << 8) | a[3], 0x0001); // TYPE A
  TEST_ASSERT_EQUAL_HEX16((a[4] << 8) | a[5], 0x0001); // CLASS IN
  TEST_ASSERT_EQUAL_HEX32((a[6] << 24) | (a[7] << 16) | (a[8] << 8) | a[9], 10); // TTL
  TEST_ASSERT_EQUAL_HEX16((a[10] << 8) | a[11], 4);    // RDLENGTH
  TEST_ASSERT_EQUAL_UINT8_ARRAY(kIP, a + 12, 4);
}

void test_non_a_query_gets_nodata(void) {
  uint8_t pkt[128];
  const size_t q = makeQuery(pkt, sizeof(pkt), "captive.apple.com", 0x001C); // AAAA
  const size_t r = fw::dnsBuildResponse(pkt, (int)q, sizeof(pkt), kIP);
  TEST_ASSERT_EQUAL_UINT(r, q); // question echoed, nothing appended
  TEST_ASSERT_EQUAL_HEX8(pkt[9], 0x00); // ANCOUNT=0
  TEST_ASSERT_EQUAL_HEX8(pkt[3], 0x80); // still NOERROR + RA
}

void test_malformed_queries_are_ignored(void) {
  uint8_t pkt[128];

  // Truncated QNAME (label length runs off the end).
  const size_t q = makeQuery(pkt, sizeof(pkt), "example.com", 0x0001);
  TEST_ASSERT_EQUAL_UINT(0, fw::dnsBuildResponse(pkt, (int)q - 3, sizeof(pkt), kIP));

  // QDCOUNT=0: not a question we should answer.
  std::memset(pkt, 0, sizeof(pkt));
  TEST_ASSERT_EQUAL_UINT(0, fw::dnsBuildResponse(pkt, 12, sizeof(pkt), kIP));

  // Too short for a header.
  TEST_ASSERT_EQUAL_UINT(0, fw::dnsBuildResponse(pkt, 5, sizeof(pkt), kIP));

  // Compression pointer where a label length should be: stay silent.
  std::memset(pkt, 0, sizeof(pkt));
  pkt[4] = 0x00; pkt[5] = 0x01; // QDCOUNT=1
  pkt[12] = 0xC0;               // compression pointer byte
  TEST_ASSERT_EQUAL_UINT(0, fw::dnsBuildResponse(pkt, 20, sizeof(pkt), kIP));
}

void test_id_and_rd_are_preserved(void) {
  uint8_t pkt[128];
  const size_t q = makeQuery(pkt, sizeof(pkt), "firewatch.local", 0x0001, 0x1234);
  pkt[2] = 0x01; // RD=1 in the query
  const size_t r = fw::dnsBuildResponse(pkt, (int)q, sizeof(pkt), kIP);
  TEST_ASSERT_GREATER_THAN(0, r);
  TEST_ASSERT_EQUAL_HEX8(pkt[0], 0x12);
  TEST_ASSERT_EQUAL_HEX8(pkt[1], 0x34);
  TEST_ASSERT_EQUAL_HEX8(pkt[2] & 0x01, 0x01); // RD preserved
  TEST_ASSERT_EQUAL_HEX8(pkt[2] & 0x80, 0x80); // QR added
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_a_query_gets_answer_pointing_at_us);
  RUN_TEST(test_non_a_query_gets_nodata);
  RUN_TEST(test_malformed_queries_are_ignored);
  RUN_TEST(test_id_and_rd_are_preserved);
  return UNITY_END();
}