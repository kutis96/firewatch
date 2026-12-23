#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — CRC-16/CCITT-FALSE (width=16, poly=0x1021, init=0xFFFF,
// refin=false, refout=false, xorout=0x0000, check=0x29B1).
//
// The MI48 module checksums its thermal data with exactly this variant
// (datasheet v3.1.3). Pure + Arduino-free so the host unit tests can pin it
// against the datasheet check value ("123456789" -> 0x29B1).

#include <cstddef>
#include <cstdint>

namespace fw {

// One byte through the CRC state (MSB-first, no reflection).
inline uint16_t crc16Update(uint16_t crc, uint8_t b) {
  crc ^= static_cast<uint16_t>(b) << 8;
  for (int bit = 0; bit < 8; bit++) {
    crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                          : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

// One-shot over a byte buffer.
inline uint16_t crc16CcittFalse(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF; // init, no reflection in or out
  for (size_t i = 0; i < len; i++) crc = crc16Update(crc, data[i]);
  return crc;
}

// Word-wise variant for the MI48 frame check. Bring-up quirk (verified
// against captured frames): the module feeds each 16-bit payload word to its
// CRC engine in LITTLE-endian byte order (lo, hi) even though SPI transmits
// MSB-first.
inline uint16_t crc16WordsLE(const uint16_t* words, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc = crc16Update(crc, static_cast<uint8_t>(words[i] & 0xFF));
    crc = crc16Update(crc, static_cast<uint8_t>(words[i] >> 8));
  }
  return crc;
}

} // namespace fw