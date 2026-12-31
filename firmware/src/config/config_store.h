#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — NVS-backed configuration store (DESIGN.md §8).

#include <Arduino.h>
#include <Preferences.h>

#include "camera/backend_i.h"

struct SystemConfig {
  char hostname[32] = "firewatch";   // mDNS name -> firewatch.local
  uint8_t led_gpio = 2;              // status LED pin (most dev boards: GPIO2)
  bool led_active_low = false;       // polarity, board-dependent

  bool auth_enabled = false;         // bearer token guard for /api/* and WS
  char token[64] = "";

  float fps_target = 25.0f;          // sensor frame rate target (backend clamps)
  uint32_t check_interval_ms = 500;  // rule evaluation cadence (DESIGN.md §5.3)
  uint32_t check_every_frames = 0;   // 0 = timer-only

  float emissivity = 0.95f;          // MI48 vendor demo default (reg 0x5F)
  float offset_corr_c = 0.0f;        // whole-frame offset correction, deg C
  int mi48_header_mode = 0;          // 0 = auto-detect via EVK_TEST, 1 = force on, -1 = force off
  uint32_t mi48_spi_hz = 20000000;  // SPI readout clock (wiring-experiment knob)
  int mi48_ready_poll = 0;          // 0 = D_READY pin, 1 = poll STATUS.DATA_READY over I2C

  // MLX90640 tuning (ignored by other backends):
  int mlx_read_pattern = -1;        // -1 auto (calibration default), 0 interleaved, 1 chess
  bool mlx_dpc_enabled = true;      // defective-pixel correction on the To buffer
  float mlx_tr_offset_c = -8.0f;    // reflected temp Tr = Ta + offset (Melexis example: Ta-8)

  FilterCfg filters;                 // sensor filtering (generic; backend maps what it supports)
};

struct WifiConfig {
  char ssid[33] = "";
  char pass[65] = "";
  bool ap_mode = false;              // persistent self-hosted AP mode (DESIGN.md §8.1)
};

class ConfigStore {
public:
  void load();                                   // NVS -> structs, or defaults
  bool saveSystem(const SystemConfig& c);
  bool saveWifi(const WifiConfig& w);

  // Explicit provisioning actions (DESIGN.md §8.1). Caller reboots if needed.
  void wifiReset();                            // clear credentials only (button >= 3 s)
  void factoryReset();                         // wipe all namespaces -> defaults (button >= 10 s)

  const SystemConfig& system() const { return system_; }
  const WifiConfig& wifi() const { return wifi_; }

private:
  static void clamp(SystemConfig& c);
  static FilterCfg clampFilters(FilterCfg f);
  SystemConfig system_{};
  WifiConfig wifi_{};
};
