#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — shared constants and pin map. See DESIGN.md §2.4 for the
// strapping-pin analysis behind these choices.

#include <Arduino.h>

// ---- Build option: OTA support ----
// The /api/ota endpoint and the app-level A/B boot guard are compiled in
// only when FW_ENABLE_OTA=1 (see platformio.ini env esp32dev_ota). Default:
// OFF — OTA is the largest attack surface on an untrusted LAN, so it is
// opt-in per build.
#ifndef FW_ENABLE_OTA
#define FW_ENABLE_OTA 0
#endif

// ---- Camera module (Waveshare Thermal Camera Module, 44 deg) ----
constexpr int PIN_CAM_CLK   = 18;  // SPI clock out
constexpr int PIN_CAM_MISO  = 19;  // frame data in (camera drives)
constexpr int PIN_CAM_MOSI  = 23;  // dummy clock-out, driven low by SPI transfers
constexpr int PIN_CAM_CS    = 21;  // chip select out (module SS pin)
constexpr int PIN_CAM_READY = 34;  // D_READY strobe in (input-only pin: safe)
constexpr int PIN_CAM_RESET = 25;  // nRESET out, active low (external 10k pull-up)

// ---- I2C control bus ----
constexpr int PIN_I2C_SDA   = 32;
constexpr int PIN_I2C_SCL   = 33;

// ---- User button: WiFi reset (hold >= 3 s) / factory reset (hold >= 10 s) ----
constexpr int PIN_BTN       = 13;
constexpr uint32_t BTN_WIFI_RESET_MS    = 3000;
constexpr uint32_t BTN_FACTORY_RESET_MS = 10000;

// ---- Canonical temperature representation (DESIGN.md §4.1):
//      uint16, units of 0.1 K (Kelvin x 10). All comparisons and wire
//      payloads use this form; display units are a client-side concern. ----
constexpr float KELVIN_OFFSET_C = -273.15f;

inline int32_t celsiusToCanon(float c) { return static_cast<int32_t>(lround((c + 273.15f) * 10.0f)); }
inline float canonToCelsius(int32_t v) { return v / 10.0f - 273.15f; }

// ---- Frame envelope (DESIGN.md §4.2), little-endian on the wire, 24 bytes ----
constexpr uint16_t FW_MAGIC         = 0x4657; // "WF"
constexpr uint16_t FW_PROTO_VERSION = 1;
constexpr size_t   FW_ENVELOPE_SIZE = 24;

// Frame size is a COMPILE-TIME constant per build: exactly one sensor backend
// is compiled in per env (platformio.ini), so every static frame buffer below
// is sized to that sensor — an MLX90640 build carries ~3 KB of frame memory,
// not the ~10 KB an 80x62 MI48 needs. No dynamic allocation involved.
#ifndef FRAME_PIXELS
#define FRAME_PIXELS 5120 // fallback for builds/tests that don't set it
#endif
constexpr uint32_t MAX_PIXELS = FRAME_PIXELS;
