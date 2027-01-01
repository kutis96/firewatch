#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — MLX90640 software filtering math. Pure + Arduino-free so it is
// unit-tested on the host (DESIGN.md §10), mirroring camera/mi48_filter.h.
//
// The MLX90640 has no built-in temporal/spatial filters (unlike the MI48's
// controller, which implements FilterCfg in hardware). FireWatch therefore
// maps the SAME generic FilterCfg contract onto on-device software:
//
//   temporal_enable + temporal_strength  -> per-pixel exponential moving
//     average with alpha = exp(-strength / 300): strength 0 is raw, higher
//     is steadier but laggier (same direction as the MI48 hardware IIR).
//     The scale is anchored for a MI48-like feel — low tens give a visible
//     but mild effect, hundreds strong smoothing:
//       s=50   -> beta = 1-alpha ~ 0.15 (~-3 dB at Nyquist: mild)
//       s=300  -> alpha = e^-1, beta ~ 0.63 (strong)
//       s>=1k  -> beta > 0.97 (heavy; expect ghosting on fast changes)
//   rollavg_enable + rollavg_frames N    -> EMA with alpha = 2/(N+1), the
//     standard exponential approximation of an N-frame moving average. Chosen
//     over a true MA ring buffer so memory stays flat regardless of N (the
//     ESP32 heap is sized exactly to this sensor — no per-N buffers).
//   median_enable + median_kernel        -> spatial median, clamp-to-edge
//     neighbourhoods (kernel 3 or 5), applied after the temporal stage.
//
// Both EMAs run on ONE persistent state buffer inside the driver; when both
// stages are enabled they combine into a single effective alpha (series of
// two first-order IIRs, exact for constant input). The first frame after boot
// or a filter change seeds the state with unfiltered data instead of blending
// from zero.

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace fw::mlx {

// strength 0 -> alpha 1 (raw); 300 -> e^-1 ~ 0.37; see the scale note above.
inline float temporalAlpha(uint16_t strength) {
  return std::exp(-static_cast<float>(strength) / 300.0f);
}

// N=1 -> alpha 1 (identity: a 1-frame average is the frame itself).
inline float rollavgAlpha(int n_frames) {
  if (n_frames < 1) n_frames = 1;
  return 2.0f / (static_cast<float>(n_frames) + 1.0f);
}

// Effective per-frame blend toward the fresh frame when BOTH temporal stages
// are active: a cascade of two first-order IIRs has characteristic roots
// (1-a_t) and (1-a_r), so its dominant time constant is set by the SLOWER
// stage — alpha_eq = min(a_t, a_r). One state buffer, no extra memory.
inline float combinedAlpha(uint16_t strength, int n_frames) {
  return std::min(temporalAlpha(strength), rollavgAlpha(n_frames));
}

// Spatial median over a w x h grid, kernel k (3 or 5), clamp-to-edge
// neighbourhoods so every pixel sees exactly k*k samples (odd -> the median
// is the exact middle value after sorting; no averaging of two middles).
// `out` must not alias `in`.
inline void medianGrid(const float* in, int w, int h, int k, float* out) {
  if (k < 3) k = 3;
  if (k > 5) k = 5;
  const int r = k / 2; // half-kernel: 1 or 2
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      float v[25];
      int n = 0;
      for (int dy = -r; dy <= r; ++dy) {
        int yy = y + dy;
        if (yy < 0) yy = 0; else if (yy >= h) yy = h - 1; // clamp-to-edge
        for (int dx = -r; dx <= r; ++dx) {
          int xx = x + dx;
          if (xx < 0) xx = 0; else if (xx >= w) xx = w - 1;
          v[n++] = in[yy * w + xx];
        }
      }
      for (int i = 1; i < n; ++i) { // insertion sort: n <= 25, tiny
        const float key = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; --j; }
        v[j + 1] = key;
      }
      out[y * w + x] = v[n / 2]; // odd n -> exact middle
    }
  }
}

} // namespace fw::mlx
