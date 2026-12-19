// SPDX-License-Identifier: MIT
#include "core/history.h"

void HistoryRing::begin() { mtx_ = xSemaphoreCreateMutex(); }

void HistoryRing::push(uint16_t max_raw, uint16_t mean_raw) {
  if (!mtx_) return;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  buf_[head_] = Sample{millis(), max_raw, mean_raw};
  head_ = (head_ + 1) % CAPACITY;
  if (n_ < CAPACITY) n_++;
  xSemaphoreGive(mtx_);
}

size_t HistoryRing::recent(Sample* out, size_t limit) const {
  if (!out || !mtx_) return 0;
  if (limit > CAPACITY) limit = CAPACITY;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  const size_t n = n_;
  size_t got = 0;
  for (size_t i = 0; i < limit && i < n; i++) {
    // oldest first: walk backwards from head_
    out[i] = buf_[(head_ - n + i + CAPACITY) % CAPACITY];
    got++;
  }
  xSemaphoreGive(mtx_);
  return got;
}
