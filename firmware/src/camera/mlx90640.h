#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — MLX90640 (32x24) backend for GY-MCU90640-style breakouts.
// I2C-polled driver on top of the pure, host-tested calibration math in
// camera/mlx90640_math.h (DESIGN.md §3.3). No SPI: the MLX90640 is a plain
// I2C slave (default 7-bit address 0x33), so this backend shares only the
// SDA/SCL pins with other builds.
//
// Protocol notes (datasheet rev. 13, §10):
//   * Continuous measurement mode: one subpage lands in RAM every 1/RR sec,
//     RR = "refresh rate" from control register 1 bits [9:7] (0.5..64 Hz).
//     A composited full frame therefore refreshes at RR/2 — setFps() targets
//     the FULL-frame rate and programs ~2x it into the sensor (§10.4).
//   * Frame-ready = status register 0x8000 bit 3, cleared by writing 0x0030;
//     "last measured subpage" = bit 0 of that same read (captured BEFORE the
//     clear) — see MLX90640_GetFrameData in the vendored reference.
//   * Ta refreshes at half the RR rate: it needs both subpages, so the math
//     core updates only the fresh half on a persistent buffer and carries the
//     other over (same scheme as Melexis's GetImage/CalculateTo pair).

#include <Arduino.h> // Wire & friends (backend_i.h is deliberately Arduino-free)

#include "camera/backend_i.h"
#include "camera/mlx90640_math.h"

class MLX90640 : public ThermalBackend {
public:
  bool begin(const BackendCfg& cfg) override;
  void end() override;
  bool setFps(float fps) override;
  bool readFrame(uint16_t* out, uint32_t timeout_ms) override;
  float actualFps() const override;

  // For a polled source this is the count of data-ready events observed —
  // the same "source strobe" diagnostic MI48 gets from its D_READY ISR.
  uint32_t sourceEdges() const override { return ready_events_; }
  const CameraCaps& caps() const override { return caps_; }

  // Diagnostics (surfaced via /api/status).
  uint32_t framesRead() const { return frames_read_; }
  uint32_t tornFrames() const { return torn_frames_; }
  uint32_t i2cErrors() const { return i2c_errors_; }
  bool dpcEnabled() const { return dpc_enabled_; }
  void setDpc(bool on) { dpc_enabled_ = on; }

private:
  // Burst read of `words` consecutive 16-bit registers starting at `reg`.
  bool i2cReadBurst(uint16_t reg, uint16_t words, uint16_t* out);
  bool i2cWriteReg(uint16_t reg, uint16_t val);
  bool readReg(uint16_t reg, uint16_t& out);

  // Full-frame max is RR/2 with RR capped at 32 Hz by I2C readout timing
  // (see kMaxSubpageHz in mlx90640.cpp) -> 16 fps composited.
  CameraCaps caps_{"mlx90640", 32, 24, 16.0f, false};
  fw::mlx::Params params_;
  bool calibrated_ = false;
  float emissivity_ = 1.0f;
  float tr_offset_c_ = -8.0f; // reflected temp Tr = Ta + offset (Melexis example: Ta-8)
  float subpage_hz_ = 2.0f;   // programmed refresh rate (per-subpage update rate)
  bool dpc_enabled_ = true;   // defective-pixel correction on the To buffer

  uint16_t ram_[fw::mlx::kPixels];   // raw pixel words of the frame in flight (member: stack budget)
  uint16_t ee_dump_[fw::mlx::kEeWords]; // calibration dump, begin() only

  uint32_t ready_events_ = 0; // data-ready polls observed ("edges" for a polled source)
  uint32_t frames_read_ = 0;
  uint32_t torn_frames_ = 0;    // frames discarded (torn aux / systemic garbage)
  uint32_t unflagged_total_ = 0; // cumulative DPC'd unflagged dead pixels (diagnostic)
  uint32_t i2c_errors_ = 0;
  float to_[fw::mlx::kPixels] = {0}; // persistent To buffer: subpage carry-over — the math
                                     // core updates only the fresh half each frame
};
