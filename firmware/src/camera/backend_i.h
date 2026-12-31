#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — camera backend abstraction (DESIGN.md §3.3).
//
// Contract: every backend normalizes sensor-specific raw data into the
// canonical form (uint16, Kelvin x 10) inside readFrame(). The pipeline,
// rule engine, wire protocol and UI never learn which sensor is attached.
//
// Deliberately Arduino-free (plain <cstdint> only): the interface — and the
// dummy backend built against it (DESIGN.md §10 M2) — compiles for the host
// too, so backend contract tests run under env:native.

#include <cstdint>

struct CameraCaps {
  const char* name;      // "mi48", later "mlx90640", ...
  uint16_t width;        // pixels, horizontal
  uint16_t height;       // pixels, vertical
  float max_fps;         // sensor maximum frame rate
  bool push_source;      // true = D_READY-driven (MI48), false = polled (MLX90640-style)
};

// Sensor filtering request (DESIGN.md §3.3). Generic concepts, sensor-specific
// mapping: backends apply what they support and ignore the rest. MI48 maps these
// onto FILTER_CONTROL (0xD0) / FILTER_SETTING_1 (0xD1-0xD2) / FILTER_SETTING_2
// (0xD3); see mi48.cpp.
struct FilterCfg {
  bool temporal_enable = true;      // time-domain IIR smoothing (MI48 default: on)
  uint16_t temporal_strength = 50; // 16-bit; higher = more stable, more ghosting
  bool rollavg_enable = false;      // rolling average over N frames (MI48 default: off)
  uint8_t rollavg_frames = 4;       // N, 1..255 (MI48 reset value: 4)
  bool median_enable = false;        // spatial median filter (MI48 default: off)
  uint8_t median_kernel = 0;         // 0 = 3x3, 1 = 5x5
};

inline bool operator==(const FilterCfg& a, const FilterCfg& b) {
  return a.temporal_enable == b.temporal_enable &&
         a.temporal_strength == b.temporal_strength &&
         a.rollavg_enable == b.rollavg_enable &&
         a.rollavg_frames == b.rollavg_frames &&
         a.median_enable == b.median_enable &&
         a.median_kernel == b.median_kernel;
}

struct BackendCfg {
  float fps_target = 25.0f;
  float emissivity = 0.95f;   // 0..1, applied if the sensor supports it
  float offset_corr_c = 0.0f; // whole-frame offset in deg C, applied if supported
  int header_mode = 0;        // MI48-specific: 0 auto / 1 force on / -1 force off (ignored by others)
  uint32_t spi_hz = 20000000; // SPI readout clock (MI48; ignored by polled backends)
  uint32_t i2c_hz = 1000000;  // I2C control-bus clock for polled backends (MLX90640, FM+ to 1 MHz;
                              // ignored by SPI backends). The bus MUST be fast enough that one full
                              // readout (~15 ms at 1 MHz, ~38 ms at 400 kHz) fits inside the sensor's
                              // subpage period — otherwise we read RAM while it is being overwritten
                              // (torn frames: garbage Ta/Vdd and hot-pixel outliers).
  int ready_poll = 0;         // MI48: 0 = D_READY pin, 1 = poll STATUS.DATA_READY over I2C
  // MLX90640 tuning (ignored by other backends):
  int mlx_read_pattern = -1;   // -1 auto (calibration default), 0 interleaved, 1 chess
  bool mlx_dpc_enabled = true; // defective-pixel correction on the To buffer
  float mlx_tr_offset_c = -8.0f; // reflected temp Tr = Ta + offset (Melexis example: Ta-8)
  FilterCfg filters;           // sensor filtering; best-effort per backend
};

class ThermalBackend {
public:
  virtual ~ThermalBackend() = default;

  // Bring the sensor up and start continuous streaming. Non-blocking after
  // return; frames become available via readFrame().
  virtual bool begin(const BackendCfg& cfg) = 0;
  virtual void end() {}

  // Best-effort frame rate selection (sensor may quantize, e.g. divisors).
  virtual bool setFps(float fps) = 0;

  // Apply filtering controls live (no restart). Backends without support keep
  // the default no-op and return false; the pipeline does not care. MI48 maps
  // these onto hardware filter registers; MLX90640 implements them in software
  // on-device (see camera/mlx90640_filter.h).
  virtual bool setFilters(const FilterCfg& f) { (void)f; return false; }

  // Apply radiometric parameters live (no restart). Backends without support
  // keep the default no-op and return false.
  virtual bool setEmissivity(float e) { (void)e; return false; }
  virtual bool setOffsetC(float c) { (void)c; return false; }

  // Apply sensor-specific tuning knobs carried in BackendCfg live (no restart)
  // — MLX90640: read pattern, DPC, Tr offset. Same contract as setFilters():
  // apply what you support, ignore the rest.
  virtual bool setTuning(const BackendCfg& cfg) { (void)cfg; return false; }

  // Wait up to timeout_ms for the next frame and copy width*height canonical
  // values into out (row-major). Returns false on timeout or sensor error.
  virtual bool readFrame(uint16_t* out, uint32_t timeout_ms) = 0;

  // Actual achieved frame rate after quantization (e.g. divisor rounding).
  virtual float actualFps() const { return 0.0f; }

  // Count of hardware source-strobe ISR edges (D_READY for MI48). Bring-up
  // diagnostic: if this stays 0 while frames climb, the strobe line is not
  // wired / floating and readout is free-running.
  virtual uint32_t sourceEdges() const { return 0; }

  virtual const CameraCaps& caps() const = 0;
};

// Registry / factory (DESIGN.md §3.3). v1: MI48 only.
ThermalBackend* createBackend();
