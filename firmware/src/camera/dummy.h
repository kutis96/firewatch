#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — synthetic camera backend (DESIGN.md §10 M2).
//
// A purely software-generated "sensor" that plugs in at the *driver* level:
// everything above the backend (FrameHub, rule engine, WS wire protocol,
// config, UI) is exercised for real; only the physics of a real imager is
// faked. Use the esp32dev_dummy build to develop/debug the whole stack
// without hardware, and as the reference implementation of the
// ThermalBackend contract (see test/test_dummy_backend).
//
// Deliberately Arduino-free (like backend_i.h): it compiles for the host
// too, so the contract test runs under env:native.

#include <cstdint>

#include "camera/backend_i.h"

namespace fw {

// The synthetic scene, as a pure function of the frame counter — no state,
// no clocks, no I/O. Deterministic: the same (w, h, frame) always yields
// the same buffer, which is what makes the native contract test possible.
//
// Contents (all values canonical Kelvin x 10):
//   - ambient base (~293.1 K) with a gentle horizontal temperature gradient
//   - a drifting Gaussian hotspot (Lissajous path over the frame)
//   - a static cool Gaussian blob (useful as ROI/threshold test material)
//   - deterministic per-pixel noise (LCG, ±~0.3 K)
void dummyScene(uint16_t* out, uint16_t w, uint16_t h, uint32_t frame);

} // namespace fw

class Dummy : public ThermalBackend {
public:
  bool begin(const BackendCfg& cfg) override;
  void end() override;
  bool setFps(float fps) override;
  bool setFilters(const FilterCfg& f) override; // unsupported: returns false
  bool readFrame(uint16_t* out, uint32_t timeout_ms) override;
  float actualFps() const override { return fps_; }
  uint32_t sourceEdges() const override { return 0; }
  const CameraCaps& caps() const override { return caps_; }

  uint32_t framesRead() const { return frames_read_; }

private:
  // 32x24 @ ~8.7 fps: deliberately different resolution and frame rate from
  // the MI48 (80x62 @ 25.5) so any resolution/fps assumption in the pipeline
  // shows up immediately. Also foreshadows the future MLX90640 backend.
  CameraCaps caps_{"dummy", 32, 24, 8.7f, false};
  float fps_ = 8.7f;
  uint32_t frame_ = 0;
  uint32_t frames_read_ = 0;
#if defined(ARDUINO)
  uint32_t next_due_ = 0; // millis()-based frame pacing (ESP only)
#endif
};