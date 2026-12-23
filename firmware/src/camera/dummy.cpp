// SPDX-License-Identifier: MIT
// FireWatch — synthetic camera backend implementation.
//
// Scene synthesis lives in fw::dummyScene() as a pure function (see dummy.h)
// so the native contract test can pin it. The only platform-dependent part
// here is frame pacing on ESP32 (millis()), guarded by a single ifdef; on
// the host, readFrame() free-runs, which is exactly what a deterministic
// unit test wants.

#include <math.h>

#if defined(ARDUINO)
#include <Arduino.h>
#endif

#include "camera/dummy.h"

namespace fw {
namespace {

// Ambient base in canonical units: 293.1 K -> 2931 (K x 10).
constexpr int kAmbient = 2931;

// Self-defined: M_PI is not guaranteed by <math.h> on every toolchain
// (notably the host-side clang used by env:native).
constexpr float kPi = 3.14159265358979f;

// Small deterministic hash-noise for one pixel of one frame (LCG-ish mix).
// Deterministic across compilers: only integer arithmetic, no float hashing.
inline int32_t noise(int32_t x, int32_t y, uint32_t frame) {
  uint32_t s = frame * 2654435761u;
  s ^= (uint32_t)x * 1973u + (uint32_t)y * 9277u + 26699u;
  s ^= s >> 13;
  s *= 1274126177u;
  s ^= s >> 16;
  return (int32_t)(s % 601u) - 300; // roughly -30..+30 -> +/-3 K at x10 scale
}

inline float gaussian(float dx, float dy, float sigma2) {
  return expf(-(dx * dx + dy * dy) / (2.0f * sigma2));
}

} // namespace

void dummyScene(uint16_t* out, uint16_t w, uint16_t h, uint32_t frame) {
  const float cx = 0.5f * (float)(w - 1);
  const float cy = 0.5f * (float)(h - 1);

  // Hotspot: Lissajous drift, period-locked to the frame counter so the
  // motion is reproducible and loops after 256 frames.
  const float t = 2.0f * kPi * (float)(frame % 256) / 256.0f;
  const float hx = cx + (0.5f * (float)(w - 1) - 2.0f) * sinf(t);
  const float hy = cy + (0.5f * (float)(h - 1) - 2.0f) * cosf(2.0f * t);

  // Static cool blob at a fixed relative position (ROI test material).
  const float coldx = 0.25f * (float)(w - 1);
  const float coldy = 0.75f * (float)(h - 1);

  for (uint16_t y = 0; y < h; y++) {
    for (uint16_t x = 0; x < w; x++) {
      float v = (float)kAmbient;
      // Horizontal gradient: ~+2 K across the frame.
      v += 20.0f * ((float)x / (float)(w > 1 ? w - 1 : 1));
      // Hotspot: +12 K peak, sigma 2 px.
      v += 120.0f * gaussian((float)x - hx, (float)y - hy, 4.0f);
      // Cool blob: -8 K peak, sigma 1.5 px.
      v -= 80.0f * gaussian((float)x - coldx, (float)y - coldy, 2.25f);
      // Sensor-ish noise.
      v += (float)noise((int32_t)x, (int32_t)y, frame) * 0.1f;

      int32_t iv = (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
      if (iv < 2000) iv = 2000; // clamp to a plausible LWIR span, K x 10
      if (iv > 4000) iv = 4000;
      out[(uint32_t)y * w + x] = (uint16_t)iv;
    }
  }
}

} // namespace fw

bool Dummy::begin(const BackendCfg& cfg) {
  // Honor the requested target fps if plausible; the caps advertise the max.
  if (cfg.fps_target > 0.0f) setFps(cfg.fps_target);
#if defined(ARDUINO)
  next_due_ = millis();
#endif
  return true;
}

void Dummy::end() { frame_ = 0; }

bool Dummy::setFps(float fps) {
  if (fps < 0.5f) fps = 0.5f;
  if (fps > caps_.max_fps) fps = caps_.max_fps;
  fps_ = fps;
  return true;
}

bool Dummy::setFilters(const FilterCfg& f) {
  // Honest contract: a software backend does not pretend to be an imager.
  // The pipeline treats false as "unsupported" and carries on (server.cpp).
  (void)f;
  return false;
}

bool Dummy::readFrame(uint16_t* out, uint32_t timeout_ms) {
  (void)timeout_ms; // never times out: the scene is always ready
#if defined(ARDUINO)
  // Pace to the configured fps so the UI/fps counters look like a real
  // sensor. Frames are latest-wins downstream anyway; drift doesn't matter.
  const uint32_t interval_ms = (uint32_t)(1000.0f / fps_ + 0.5f);
  if (interval_ms == 0) return false;
  while ((int32_t)((uint32_t)(millis()) - next_due_) < 0) {
    delay(1); // block until the next frame is due (capture task's own core)
  }
  next_due_ += interval_ms;
  if ((int32_t)((uint32_t)(millis()) - next_due_) > 4u * interval_ms) {
    next_due_ = millis(); // fell hopelessly behind: resync
  }
#endif
  fw::dummyScene(out, caps_.width, caps_.height, frame_);
  frame_++;
  frames_read_++;
  return true;
}