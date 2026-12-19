#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — metric history ring buffer (DESIGN.md §3.2 snapshot_store).
// One sample per rule-evaluation tick; powers /api/history and the UI sparkline.

#include <Arduino.h>

class HistoryRing {
public:
  static constexpr size_t CAPACITY = 300; // ~10 min at the default 500 ms cadence

  struct Sample {
    uint32_t ts_uptime_ms = 0;
    uint16_t max_raw = 0;   // canonical (K x 10)
    uint16_t mean_raw = 0;
  };

  void begin();
  void push(uint16_t max_raw, uint16_t mean_raw);

  // Copies up to `limit` most-recent samples into out (oldest first). Returns count.
  size_t recent(Sample* out, size_t limit) const;
  size_t count() const { return n_; }

private:
  Sample buf_[CAPACITY]{};
  size_t head_ = 0; // next write index
  size_t n_ = 0; // 32-bit aligned: hardware-atomic on ESP32; all writes under mtx_
  mutable SemaphoreHandle_t mtx_; // FreeRTOS mutex (xSemaphoreCreateMutex)
};
