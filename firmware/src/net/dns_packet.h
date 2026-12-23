#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — captive-portal DNS response builder (pure logic, host-tested).
//
// The byte-level DNS response construction lives here, Arduino-free, so
// test/test_dns_packet pins it on the host (same pattern as core/crc16.h
// and core/rule_logic.h). net/captive_dns.cpp is the thin socket shell.

#include <cstdint>
#include <cstddef>

namespace fw {

// Build the DNS response IN PLACE over the query packet: header flags/counts
// are patched, the QNAME + QTYPE/QCLASS are echoed verbatim, and an answer
// section is appended for A queries (pointing at ip4); everything else gets
// a NODATA response (question echoed, ANCOUNT=0).
//
// `got` is the query length; `cap` is the buffer capacity (the answer RR is
// appended past the query, so capacity — not the query length — bounds it).
//
// Returns the total response length, or 0 to stay silent (malformed input:
// truncation, compression pointer in the question section, QDCOUNT=0).
inline size_t dnsBuildResponse(uint8_t* pkt, int got, size_t cap, const uint8_t ip4[4]) {
  if (got < 12 || (size_t)got > cap) return 0;
  const uint16_t qd = ((uint16_t)pkt[4] << 8) | pkt[5];
  if (qd < 1) return 0;

  // Walk the QNAME: length-prefixed labels, terminated by a zero-length one.
  int i = 12;
  while (i < got) {
    const uint8_t len = pkt[i];
    if (len == 0) { i++; break; }
    if (len > 63) return 0;          // compression pointer: not ours to parse
    if (i + 1 + len > got) return 0; // truncated
    i += 1 + len;
  }
  if (i + 4 > got) return 0; // need QTYPE(2) + QCLASS(2)
  const uint16_t qtype = ((uint16_t)pkt[i] << 8) | pkt[i + 1];
  const bool is_a = (qtype == 0x0001);

  // Header: QR=1, keep the query's RD bit; RA=1, RCODE=0 (NOERROR).
  pkt[2] = (uint8_t)(0x80 | (pkt[2] & 0x01));
  pkt[3] = 0x80;
  pkt[8] = 0x00;                // ANCOUNT hi
  pkt[9] = is_a ? 0x01 : 0x00; // ANCOUNT lo
  pkt[10] = 0x00; pkt[11] = 0x00; // NSCOUNT = ARCOUNT = 0

  if (!is_a) return (size_t)i + 4; // NODATA: question echoed, no answers

  // Answer RR: name = compression pointer to the QNAME at offset 12,
  // type A, class IN, TTL 10 s, rdata = ip4.
  uint8_t* p = pkt + i + 4;
  const size_t room = cap - (size_t)(i + 4);
  // Answer RR = ptr(2) + type(2) + class(2) + TTL(4) + rdlen(2) + rdata(4) = 16.
  if (room < 16) return 0;
  *p++ = 0xC0; *p++ = 0x0C;       // name pointer -> offset 12
  *p++ = 0x00; *p++ = 0x01;       // TYPE A
  *p++ = 0x00; *p++ = 0x01;       // CLASS IN
  for (uint8_t b : {0x00, 0x00, 0x00, 0x0A}) *p++ = b; // TTL 10 s
  *p++ = 0x00; *p++ = 0x04;       // RDLENGTH
  for (int b = 0; b < 4; b++) *p++ = ip4[b];
  return (size_t)(p - pkt);
}

} // namespace fw