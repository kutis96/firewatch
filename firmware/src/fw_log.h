#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — minimal serial logging for bring-up and field debugging.
//
// Levels: FW_L_ERROR(1) < FW_L_WARN(2) < FW_L_INFO(3) < FW_L_DEBUG(4).
// The compile-time ceiling is FW_LOG_LEVEL (platformio.ini build_flags);
// anything above it compiles away entirely, so debug spam costs nothing
// in release builds. Default: INFO.
//
// Output format: [uptime ms][tag   ] message — uptime makes ordering vs.
// millis()-based event logs (webhook ring, frame indices) trivial.

#include <Arduino.h>

#ifndef FW_LOG_LEVEL
#define FW_LOG_LEVEL 3 // INFO
#endif

#define FW_L_ERROR 1
#define FW_L_WARN  2
#define FW_L_INFO  3
#define FW_L_DEBUG 4

#define FW_LOG(lvl, tag, fmt, ...) \
  do { \
    if ((lvl) <= FW_LOG_LEVEL) { \
      Serial.printf("[%8lu][%-6s] " fmt "\r\n", millis(), tag, ##__VA_ARGS__); \
    } \
  } while (0)

// Per-call-site throttled variant for error paths that could otherwise spam
// (I2C NAKs, CRC failures, D_READY timeouts). Each expansion gets its own
// function-scope `static`, so no bookkeeping is needed at the call site.
#define FW_LOG_THROTTLED(ms, lvl, tag, fmt, ...) \
  do { \
    static uint32_t fw_last_log_ = 0; \
    uint32_t fw_now_ = millis(); \
    if ((lvl) <= FW_LOG_LEVEL && (uint32_t)(fw_now_ - fw_last_log_) >= (ms)) { \
      fw_last_log_ = fw_now_; \
      FW_LOG(lvl, tag, fmt, ##__VA_ARGS__); \
    } \
  } while (0)