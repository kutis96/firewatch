// SPDX-License-Identifier: MIT
#include "core/framehub.h"

void FrameHub::begin() {
  mtx_ = xSemaphoreCreateMutex();
}

bool FrameHub::publish(const uint16_t* pixels, uint16_t w, uint16_t h) {
  if (!pixels || !mtx_) return false;
  const size_t n = static_cast<size_t>(w) * h;
  if (n == 0 || n > MAX_PIXELS) return false;

  Stats st{};
  uint32_t sum = 0;
  for (size_t i = 0; i < n; i++) {
    const uint16_t v = pixels[i];
    if (i == 0 || v > st.max_raw) st.max_raw = v;
    if (i == 0 || v < st.min_raw) st.min_raw = v;
    sum += v;
  }
  st.mean_raw = static_cast<uint16_t>(sum / n);

  xSemaphoreTake(mtx_, portMAX_DELAY);
  const int dst = active_ >= 0 ? (active_ ^ 1) : 0; // write into the non-active slot
  memcpy(bufs_[dst], pixels, n * sizeof(uint16_t));
  meta_[dst] = Meta{w, h, st, true};
  active_ = dst;
  gen_++;
  published_++;
  xSemaphoreGive(mtx_);
  return true;
}

bool FrameHub::acquire(uint16_t* dst_pixels, uint16_t& w, uint16_t& h, Stats& stats) const {
  if (!mtx_) return false;
  xSemaphoreTake(mtx_, portMAX_DELAY);
  const int a = active_;
  bool ok = (a >= 0 && meta_[a].valid);
  if (ok) {
    w = meta_[a].w;
    h = meta_[a].h;
    stats = meta_[a].stats;
    if (dst_pixels) {
      const size_t n = static_cast<size_t>(meta_[a].w) * meta_[a].h;
      memcpy(dst_pixels, bufs_[a], n * sizeof(uint16_t));
    }
  }
  xSemaphoreGive(mtx_);
  return ok;
}
