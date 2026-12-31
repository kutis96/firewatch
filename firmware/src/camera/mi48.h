#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — MI48xx (SenXor) backend for the Waveshare Thermal Camera Module.
// Protocol ported from the vendor demo (pysenxor/mi48.py); see DESIGN.md §2.1/§3.4.

#include <Arduino.h> // MSBFIRST & friends (backend_i.h is deliberately Arduino-free)
#include <SPI.h>

#include "camera/backend_i.h"

class MI48 : public ThermalBackend {
public:
  bool begin(const BackendCfg& cfg) override;
  void end() override;
  bool setFps(float fps) override;
  bool setFilters(const FilterCfg& f) override;
  bool setEmissivity(float e) override;
  bool setOffsetC(float c) override;
  bool readFrame(uint16_t* out, uint32_t timeout_ms) override;
  float actualFps() const override;
  uint32_t sourceEdges() const override { return ready_edges_; }
  const CameraCaps& caps() const override { return caps_; }

  // Diagnostics (surfaced via /api/status).
  uint32_t framesRead() const { return frames_read_; }
  uint32_t crcErrors() const { return crc_errors_; }

private:
  bool regRead(uint8_t reg, uint8_t& out);
  bool regWrite(uint8_t reg, uint8_t val);
  bool waitForBoot(uint32_t timeout_ms);
  static void onReadyISR(); // D_READY rising edge -> flag (capture task polls)

  CameraCaps caps_{"mi48", 80, 62, 25.5f, true};
  uint16_t pixels_ = 80 * 62;
  bool header_ = false;   // decided in begin() via EVK_TEST + cfg override
  bool ready_poll_ = false; // true = gate on STATUS.DATA_READY (I2C), not the D_READY pin
  float maxfps_ = 25.5f;
  uint8_t divisor_ = 1;

  SPISettings spi_set_{20000000, MSBFIRST, SPI_MODE0}; // clock from config, set in begin()
  volatile bool ready_flag_ = false;
  volatile uint32_t ready_edges_ = 0; // D_READY ISR edge counter (diagnostics)
  uint32_t frames_read_ = 0;
  uint32_t crc_errors_ = 0;
};
