#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — MI48 FILTER_CONTROL (0xD0) bit packing. Pure + Arduino-free so
// the byte layout is unit-tested on the host (DESIGN.md §10 M1).
//
// Datasheet v3.1.3, Tables 19-21:
//   bit0 TEMPORAL_ENABLE   time-domain IIR smoothing
//   bit1 TEMPORAL_INIT     write 1 whenever FILTER_SETTING_1 changes;
//                          auto-clears after ~40 ms init
//   bit2 ROLL_AVG_ENABLE   rolling average over N frames (0xD3)
//   bit5 MEDIAN_KERNEL_SELECT  0 = 3x3, 1 = 5x5
//   bit6 MEDIAN_ENABLE      spatial median filter

#include <cstdint>

#include "camera/backend_i.h"

namespace fw {

constexpr uint8_t FC_TEMPORAL_ENABLE = 0x01;
constexpr uint8_t FC_TEMPORAL_INIT   = 0x02;
constexpr uint8_t FC_ROLLAVG_ENABLE  = 0x04;
constexpr uint8_t FC_MEDIAN_KERNEL   = 0x20; // bit5: 0=3x3, 1=5x5
constexpr uint8_t FC_MEDIAN_ENABLE   = 0x40;

// The TEMPORAL_INIT bit is always raised: the MI48 driver rewrites the
// strength registers on every applyFilter() call, and the datasheet requires
// INIT=1 with each new strength value (it auto-clears after init).
inline uint8_t packFilterCtrl(const FilterCfg& f) {
  uint8_t ctrl = 0;
  if (f.temporal_enable) ctrl |= FC_TEMPORAL_ENABLE;
  ctrl |= FC_TEMPORAL_INIT;
  if (f.rollavg_enable) ctrl |= FC_ROLLAVG_ENABLE;
  if (f.median_kernel) ctrl |= FC_MEDIAN_KERNEL;
  if (f.median_enable) ctrl |= FC_MEDIAN_ENABLE;
  return ctrl;
}

} // namespace fw