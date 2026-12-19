#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — FrameHub: double-buffered "latest frame wins" slot (DESIGN.md §3.2).
//
// The capture task publishes; every consumer (WS broadcaster, snapshot API,
// rule engine) acquires a private copy under a mutex. Copying ~10 KB at 25 fps
// is negligible and removes all buffer-lifetime subtleties. Slow consumers
// simply see fewer frames — backpressure by design, never blocking the camera.

#include <Arduino.h>
#include "fw.h"

class FrameHub {
public:
  struct Stats {
    uint16_t max_raw = 0;   // canonical (K x 10)
    uint16_t min_raw = 0;
    uint16_t mean_raw = 0;
  };

  void begin();

  // Capture task: publish a new frame. Stats are computed here, once.
  bool publish(const uint16_t* pixels, uint16_t w, uint16_t h);

  // Consumers: copy the latest frame into dst (must hold >= MAX_PIXELS).
  // Pass dst_pixels = nullptr for a stats-only read. Returns false if no
  // frame has been published yet.
  bool acquire(uint16_t* dst_pixels, uint16_t& w, uint16_t& h, Stats& stats) const;

  uint32_t generation() const { return gen_; } // monotonically increasing publish count
  uint32_t framesPublished() const { return published_; }

private:
  uint16_t bufs_[2][MAX_PIXELS];
  struct Meta { uint16_t w = 0, h = 0; Stats stats{}; bool valid = false; };
  Meta meta_[2]{};
  volatile int active_ = -1; // index of the readable buffer (-1: none yet)
  // gen_/published_ are 32-bit aligned: hardware-atomic on ESP32, and every
  // write happens under mtx_. Plain types (GCC 13+ deprecates volatile ++).
  uint32_t gen_ = 0;
  uint32_t published_ = 0;
  mutable SemaphoreHandle_t mtx_; // FreeRTOS mutex (xSemaphoreCreateMutex)
};
