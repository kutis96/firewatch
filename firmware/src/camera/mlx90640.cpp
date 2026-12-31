// SPDX-License-Identifier: MIT
#include "camera/mlx90640.h"

#include <cmath>
#include <cstring>

#include <Wire.h>

#include "fw.h"       // pin map (DESIGN.md §2.4)
#include "fw_log.h"   // FW_LOG_LEVEL-gated debug logging throughout bring-up

namespace {
// MLX90640 register map (datasheet rev. 13, Tables 5-8).
constexpr uint16_t I2C_ADDR      = 0x33;    // default 7-bit slave address (§10.2)
constexpr uint16_t REG_STATUS    = 0x8000;  // bit3: new data in RAM (clear by writing 0x0030); bit0: last measured subpage
constexpr uint16_t REG_CTRL1     = 0x800D;  // bit12 reading pattern, [11:10] resolution, [9:7] refresh rate
constexpr uint16_t STATUS_CLEAR  = 0x0030;  // MLX90640_INIT_STATUS_VALUE (reference driver)

constexpr uint16_t RAM_PIXELS    = 0x0400;  // 768 words, row-major 32/row
constexpr uint16_t RAM_AUX       = 0x0700;  // 64-word aux block: Vbe+0, CP SP0+8, GAIN+10, PTAT+32, CP SP1+40, VDD+42
constexpr uint16_t EE_START      = 0x2400;  // calibration dump: 832 words

// Refresh-rate encoding (control reg 1 bits [9:7], §10.4): value -> Hz.
const float kRefreshRates[8] = {0.5f, 1.0f, 2.0f, 4.0f, 8.0f, 16.0f, 32.0f, 64.0f};

// Burst-read chunk size: 128 words (256 bytes) keeps a single NACK from
// costing more than 1/6 of the pixel array and stays well inside Wire's
// transfer limits.
constexpr uint16_t kChunkWords = 128;
} // namespace

bool MLX90640::i2cReadBurst(uint16_t reg, uint16_t words, uint16_t* out) {
  std::memset(out, 0, sizeof(uint16_t) * words); // MSB-first accumulation needs clean low bytes
  const size_t bytes = static_cast<size_t>(words) * 2;
  for (int attempt = 0; attempt < 3; ++attempt) {
    Wire.beginTransmission(I2C_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));   // register address, MSB first
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    if (Wire.endTransmission(false) != 0) continue; // repeated start follows
    if (Wire.requestFrom(I2C_ADDR, static_cast<unsigned>(bytes)) != bytes) continue;
    for (size_t i = 0; i < bytes; ++i) {
      const uint8_t b = static_cast<uint8_t>(Wire.read());
      // MSB first: even index sets the high byte, odd ORs in the low byte.
      if ((i & 1u) == 0) out[i / 2] = static_cast<uint16_t>(b) << 8;
      else              out[i / 2] |= b;
    }
    return true;
  }
  Wire.endTransmission(); // bus error recovery
  i2c_errors_++;
  FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "I2C burst read failed (reg 0x%04X x%u words) - check SDA/SCL/pull-ups",
                   (unsigned)reg, (unsigned)words);
  return false;
}

bool MLX90640::i2cWriteReg(uint16_t reg, uint16_t val) {
  for (int attempt = 0; attempt < 3; attempt++) {
    Wire.beginTransmission(I2C_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    Wire.write(static_cast<uint8_t>(val >> 8));
    Wire.write(static_cast<uint8_t>(val & 0xFF));
    if (Wire.endTransmission() == 0) return true;
  }
  Wire.endTransmission(); // bus error recovery
  i2c_errors_++;
  FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "I2C write failed (reg 0x%04X = 0x%04X)", (unsigned)reg, (unsigned)val);
  return false;
}

bool MLX90640::readReg(uint16_t reg, uint16_t& out) {
  return i2cReadBurst(reg, 1, &out);
}

bool MLX90640::begin(const BackendCfg& cfg) {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  const uint32_t hz = (cfg.i2c_hz >= 100000 && cfg.i2c_hz <= 1000000) ? cfg.i2c_hz : 400000;
  Wire.setClock(hz); // datasheet: FM+ up to 1 MHz supported (§10.2)
  FW_LOG(FW_L_INFO, "cam", "I2C clock: %lu Hz (sensor addr 0x%02X)", (unsigned long)hz, (unsigned)I2C_ADDR);

  // Bus scan: cheap bring-up visibility into what is actually on the wire.
  int acks = 0;
  bool sensor_seen = false;
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    const bool ok = (Wire.endTransmission(true) == 0);
    if (!ok) continue;
    acks++;
    sensor_seen |= (a == I2C_ADDR);
    FW_LOG(FW_L_DEBUG, "cam", "bus scan: 0x%02X ACKs%s", (unsigned)a, a == I2C_ADDR ? " <- expected MLX90640" : "");
  }
  if (!sensor_seen) {
    FW_LOG(FW_L_ERROR, "cam", "no device at 0x33 (%d other ACKs on bus) - is the MLX90640 powered and PS tied low?", acks);
    return false;
  }

  // Device ID words (EE 0x2407..0x2409): logged for identification, not gated
  // on — the datasheet does not publish a fixed value. The real validation is
  // the calibration dump below + first-frame Ta/Vdd plausibility.
  uint16_t id[3] = {0};
  if (i2cReadBurst(EE_START + 7, 3, id)) {
    FW_LOG(FW_L_INFO, "cam", "device ID: %04X %04X %04X", (unsigned)id[0], (unsigned)id[1], (unsigned)id[2]);
  }

  // Calibration dump: 832 words from EE 0x2400, chunked (member buffer:
  // keeps ~1.6 KB off loopTask's stack). Read TWICE and compare: the EEPROM
  // content is fixed, so two agreeing dumps prove the bus delivered them
  // intact; disagreement means byte loss on the wire (retry up to 4 rounds).
  bool ee_ok = false;
  for (int round = 1; round <= 4 && !ee_ok; ++round) {
    int differ = 0;
    bool ok = true;
    for (uint16_t off = 0; off < fw::mlx::kEeWords && ok; off += kChunkWords) {
      const uint16_t n = static_cast<uint16_t>(std::min<uint16_t>(kChunkWords, fw::mlx::kEeWords - off));
      if (!i2cReadBurst(EE_START + off, n, ee_dump_ + off)) { ok = false; break; }
      uint16_t check[kChunkWords]; // 256 B stack: fine
      if (!i2cReadBurst(EE_START + off, n, check)) { ok = false; break; }
      for (uint16_t i = 0; i < n; ++i)
        if (ee_dump_[off + i] != check[i]) differ++;
    }
    ee_ok = ok && differ == 0;
    FW_LOG(ee_ok ? FW_L_INFO : FW_L_WARN, "cam", "calibration dump round %d: %s, %d/832 words differ between reads%s",
           round, ok ? "reads ok" : "I2C error", differ, ee_ok ? " - stable" : " - bus unstable?");
  }
  if (!ee_ok) {
    FW_LOG(FW_L_ERROR, "cam", "calibration dump FAILED (no two agreeing reads; %lu I2C errors so far)", (unsigned long)i2c_errors_);
    return false;
  }

  const bool calib_ok = fw::mlx::extractParams(ee_dump_, params_);
  if (!calib_ok) {
    FW_LOG(FW_L_ERROR, "cam", "calibration REJECTED: %d broken + %d outlier pixels (datasheet guarantees <=4, never adjacent)",
           params_.brokenCount, params_.outlierCount);
    return false;
  }
  calibrated_ = true;
  const int res_bits = static_cast<int>(params_.resolutionEe) + 16; // encoding: value = bits - 16
  FW_LOG(FW_L_INFO, "cam", "calibration ok: %ux%u, ADC %d-bit (EE), calibrated-%s pattern",
         caps_.width, caps_.height, res_bits, params_.calibChess ? "chess" : "interleaved");
  // Bad-pixel map with indices: stable across boots = genuine dead pixels;
  // moving around = bus instability. (Datasheet §9 guarantees <=4; more is
  // out of spec but still correctable by DPC when non-adjacent.)
  if (params_.brokenCount + params_.outlierCount > 0) {
    char idx[64] = "";
    for (int i = 0; i < 5 && strlen(idx) < 52; ++i)
      if (params_.brokenPixels[i] != 0xFFFF)
        snprintf(idx + strlen(idx), sizeof(idx) - strlen(idx), "%s%u", idx[0] ? "," : "", (unsigned)params_.brokenPixels[i]);
    char oidx[64] = "";
    for (int i = 0; i < 5 && strlen(oidx) < 52; ++i)
      if (params_.outlierPixels[i] != 0xFFFF)
        snprintf(oidx + strlen(oidx), sizeof(oidx) - strlen(oidx), "%s%u", oidx[0] ? "," : "", (unsigned)params_.outlierPixels[i]);
    FW_LOG(FW_L_INFO, "cam", "bad pixels: %d broken [%s] / %d outlier [%s] -> DPC active",
           params_.brokenCount, idx, params_.outlierCount, oidx);
    if (params_.brokenCount + params_.outlierCount > 4)
      FW_LOG(FW_L_WARN, "cam", "%d bad pixels exceeds the datasheet guarantee of 4 - expect slightly degraded FPN there",
             params_.brokenCount + params_.outlierCount);
  } else {
    FW_LOG(FW_L_INFO, "cam", "bad pixels: none");
  }
  emissivity_ = (cfg.emissivity > 0.0f && cfg.emissivity <= 1.0f) ? cfg.emissivity : 1.0f;
  offset_corr_c_ = cfg.offset_corr_c;
  tr_offset_c_ = cfg.mlx_tr_offset_c;
  dpc_enabled_ = cfg.mlx_dpc_enabled;
  pattern_sel_ = (cfg.mlx_read_pattern == 0 || cfg.mlx_read_pattern == 1) ? cfg.mlx_read_pattern : -1;
  f_ = cfg.filters; // persistent filter prefs from NVS (DESIGN.md §8); software on this sensor
  flt_valid_ = false;
  FW_LOG(FW_L_INFO, "cam", "emissivity %.2f, offset %+.1f C, Tr = Ta + %.0f C, dpc=%d pattern=%s",
         emissivity_, offset_corr_c_, tr_offset_c_, (int)dpc_enabled_,
         pattern_sel_ < 0 ? "auto" : (pattern_sel_ == 1 ? "chess" : "interleaved"));

  if (!writeCtrl1(pattern_sel_)) {
    FW_LOG(FW_L_WARN, "cam", "ctrl1 write failed - sensor keeps its POR config");
  }
  if (!setFps(cfg.fps_target)) {
    FW_LOG(FW_L_WARN, "cam", "refresh-rate write failed - sensor keeps its POR default");
  }

  // First data-ready: after POR the first subpage lands within ~540 ms at the
  // 2 Hz default (§12.2); allow a generous window for slow rates (0.5 Hz).
  uint32_t t0 = millis();
  bool ready = false;
  while (!ready) {
    uint16_t st = 0;
    if (readReg(REG_STATUS, st)) ready = (st & 0x08u) != 0;
    if (millis() - t0 > 3000) break;
    delay(2);
  }
  FW_LOG(ready ? FW_L_INFO : FW_L_ERROR, "cam", "first data-ready %s (%lu ms)", ready ? "observed" : "TIMEOUT", (unsigned long)(millis() - t0));
  if (!ready) return false;

  // Thermal stabilization note (§12.2.2): full accuracy needs up to ~4 min.
  FW_LOG(FW_L_INFO, "cam", "note: readings stabilize within ~4 min of power-up (datasheet §12.2.2)");
  return true;
}

void MLX90640::end() {
  // Continuous measurement mode has no stop command in v1; nothing to tear down.
}

// Bus-timing cap on the subpage rate: one full readout (~15-20 ms at 1 MHz)
// must fit inside ONE subpage period with margin, otherwise we read RAM
// while it is being overwritten (torn frames: garbage Ta/Vdd, hot-pixel
// outliers — observed on hardware at RR=64 Hz). 32 Hz gives a 31.2 ms
// period; that is the fastest rate this bus can sustain cleanly.
constexpr float kMaxSubpageHz = 32.0f;

// pattern_sel: -1 auto = the calibration default, 0 interleaved, 1 chess.
bool MLX90640::writeCtrl1(int pattern_sel) {
  uint16_t reg = 0;
  if (!readReg(REG_CTRL1, reg)) return false;
  const uint16_t reg_orig = reg;
  // Run at the resolution AND pattern the part was calibrated with (datasheet
  // §10.6 NOTE1: chess-calibrated parts behave best in chess mode). This part's
  // POR config (ctrl1=0x0380) ran 16-bit / interleaved and produced a ~4x Vdd
  // error — the raw values are only valid at the calibrated settings.
  reg = static_cast<uint16_t>((reg & ~(0x3u << 10)) | ((params_.resolutionEe & 0x3u) << 10));
  const bool chess = (pattern_sel < 0) ? params_.calibChess : (pattern_sel == 1);
  if (chess) reg |= 0x1000u;
  else       reg &= ~0x1000u;
  // Enable subpage (TV) mode — Table 6 working-mode bit 0. The datasheet
  // default (0x1901) has it set, but THIS part's POR config cleared it:
  // single-page mode measures only subpage 0 forever (sp stuck at 0, and the
  // subpage-1 aux words CP SP1 / PTAT / VDD frozen — observed on hardware).
  // Bit 3 (repeat) stays clear -> subpages alternate; bit 4 (select) = 0.
  reg |= 0x0001u;
  reg &= ~0x0008u;
  const bool ok = i2cWriteReg(REG_CTRL1, reg);
  FW_LOG(FW_L_INFO, "cam", "ctrl1: pattern=%s (calibration: %s), ctrl1 0x%04X -> 0x%04X%s",
         chess ? "chess" : "interleaved", params_.calibChess ? "chess" : "interleaved",
         (unsigned)reg_orig, (unsigned)reg, ok ? "" : " WRITE FAILED");
  return ok;
}

bool MLX90640::setFps(float fps) {
  if (fps <= 0.0f) return false;
  // §10.4: the programmed refresh rate is the PER-SUBPAGE update rate, so a
  // composited full frame lands at RR/2. Target the full-frame rate the UI
  // asked for and program ~2x it (closest supported value on a log scale,
  // capped by kMaxSubpageHz above).
  const float want = std::min(2.0f * fps, kMaxSubpageHz);
  int best = 0;
  float best_d = 1e9f;
  for (int i = 0; i < 8 && kRefreshRates[i] <= kMaxSubpageHz + 1e-6f; ++i) {
    const float d = std::fabs(std::log(kRefreshRates[i] / want));
    if (d < best_d - 1e-6f || ((std::fabs(d - best_d) <= 1e-6f) && kRefreshRates[i] > kRefreshRates[best])) {
      best_d = d;
      best = i;
    }
  }

  // Refresh field is bits [9:7] — the mask MUST be shifted to match (a bare
  // ~0x38 clears bits 3-4 and leaves stale rate bits in place; observed on
  // hardware: a "32 Hz" write silently stayed at the retained 64 Hz).
  uint16_t reg = 0;
  if (!readReg(REG_CTRL1, reg)) return false;
  const uint16_t next = static_cast<uint16_t>((reg & ~(0x3u << 7)) | (static_cast<uint16_t>(best) << 7));
  const bool ok = i2cWriteReg(REG_CTRL1, next);
  subpage_hz_ = kRefreshRates[best];
  FW_LOG(FW_L_INFO, "cam", "refresh: target full-frame %.1f Hz -> %g Hz subpage (full ~%g Hz)%s, ctrl1 0x%04X%s",
         fps, subpage_hz_, subpage_hz_ / 2.0f,
         (2.0f * fps > kMaxSubpageHz + 1e-6f) ? " [capped: I2C readout timing]" : "",
         (unsigned)next, ok ? "" : " WRITE FAILED");
  return ok;
}

bool MLX90640::setFilters(const FilterCfg& f) {
  const bool changed = !(f == f_);
  f_ = f;
  if (changed) flt_valid_ = false; // reseed the temporal state with unfiltered data
  FW_LOG(FW_L_INFO, "cam", "filters (software): temporal=%d strength=%u rollavg=%d n=%u median=%s%s",
         (int)f.temporal_enable, (unsigned)f.temporal_strength, (int)f.rollavg_enable,
         (unsigned)f.rollavg_frames, f.median_enable ? (f.median_kernel ? "5x5" : "3x3") : "off",
         changed ? "" : " (unchanged)");
  return true;
}

bool MLX90640::setEmissivity(float e) {
  if (!(e > 0.0f && e <= 1.0f)) return false;
  emissivity_ = e; // takes effect from the next frame (calculateTo input)
  FW_LOG(FW_L_INFO, "cam", "emissivity: %.2f (applies from the next frame)", e);
  return true;
}

bool MLX90640::setOffsetC(float c) {
  if (!(c >= -50.0f && c <= 50.0f)) return false; // sane whole-frame offset range
  offset_corr_c_ = c; // takes effect from the next frame (canonicalization step)
  FW_LOG(FW_L_INFO, "cam", "offset correction: %+.1f C (applies from the next frame)", c);
  return true;
}

bool MLX90640::setTuning(const BackendCfg& cfg) {
  dpc_enabled_ = cfg.mlx_dpc_enabled; // read per frame — takes effect immediately
  tr_offset_c_ = cfg.mlx_tr_offset_c; // calculateTo input from the next frame
  bool ok = true;
  if (cfg.mlx_read_pattern != pattern_sel_) {
    const int sel = (cfg.mlx_read_pattern == 0 || cfg.mlx_read_pattern == 1) ? cfg.mlx_read_pattern : -1;
    pattern_sel_ = sel;
    ok &= writeCtrl1(sel); // rewrites resolution+pattern+TV bits, keeps the refresh field
  }
  FW_LOG(FW_L_INFO, "cam", "tuning: dpc=%d tr_offset=%.0f C pattern=%s -> %s",
         (int)dpc_enabled_, tr_offset_c_,
         pattern_sel_ < 0 ? "auto" : (pattern_sel_ == 1 ? "chess" : "interleaved"), ok ? "ok" : "PARTIAL FAIL");
  return ok;
}

void MLX90640::applyTemporal() {
  // Effective per-frame blend toward the fresh composite frame (to_):
  //   temporal only -> a = exp(-strength/4096)
  //   rollavg only  -> a = 2/(N+1)  (EMA approximation of an N-frame moving avg)
  //   both          -> min(a_t, a_r): the cascade's dominant time constant is
  //                    set by its slower stage (see combinedAlpha)
  float a;
  if (f_.temporal_enable && f_.rollavg_enable) {
    const int n = (f_.rollavg_frames >= 1) ? f_.rollavg_frames : 1;
    a = fw::mlx::combinedAlpha(f_.temporal_strength, n);
  } else if (f_.temporal_enable) {
    a = fw::mlx::temporalAlpha(f_.temporal_strength);
  } else {
    const int n = (f_.rollavg_frames >= 1) ? f_.rollavg_frames : 1;
    a = fw::mlx::rollavgAlpha(n);
  }
  if (!flt_valid_) { // first frame after boot / filter change: seed, don't blend from zero
    std::memcpy(flt_, to_, sizeof(flt_));
    flt_valid_ = true;
    return;
  }
  for (int i = 0; i < fw::mlx::kPixels; ++i) flt_[i] = a * to_[i] + (1.0f - a) * flt_[i];
}

float MLX90640::actualFps() const {
  return subpage_hz_ / 2.0f; // composited full-frame rate (§10.4)
}

bool MLX90640::readFrame(uint16_t* out, uint32_t timeout_ms) {
  if (!calibrated_) return false;

  // 1) Wait for "new data in RAM" (status bit 3). Capture the subpage from
  //    bit 0 of THIS read — it is clobbered by the clear below.
  uint32_t t0 = millis();
  uint16_t st = 0;
  bool got_status = false;
  while (!got_status) {
    if (readReg(REG_STATUS, st)) got_status = ((st & 0x08u) != 0);
    if (!got_status && millis() - t0 > timeout_ms) return false;
    if (!got_status) delay(1);
  }
  const bool subpage = (st & 0x01u) != 0;

  // 2) Clear the ready bit (reference: write 0x0030).
  i2cWriteReg(REG_STATUS, STATUS_CLEAR);

  // 3) Pixel array: 768 words from RAM 0x0400 (member buffer: keeps ~1.5 KB
  //    off the capture task's stack; single-consumer by design).
  for (uint16_t off = 0; off < fw::mlx::kPixels; off += kChunkWords) {
    const uint16_t n = static_cast<uint16_t>(std::min<uint16_t>(kChunkWords, fw::mlx::kPixels - off));
    if (!i2cReadBurst(RAM_PIXELS + off, n, ram_ + off)) return false;
  }

  // 4) Aux block: one 64-word transaction (Vbe/CP/GAIN/PTAT live here).
  uint16_t aux[64] = {0};
  if (!i2cReadBurst(RAM_AUX, 64, aux)) return false;

  // 5) Control register 1: current resolution + reading pattern (the math
  //    core needs both per frame — the user can change them at runtime).
  uint16_t ctrl = 0;
  if (!readReg(REG_CTRL1, ctrl)) return false;

  fw::mlx::FrameRaw f;
  f.pixels = ram_;
  f.vbe = static_cast<int16_t>(aux[0]);
  f.cpSp0 = static_cast<int16_t>(aux[8]);
  f.gainRam = static_cast<int16_t>(aux[10]);
  f.ptat = static_cast<int16_t>(aux[32]);
  f.cpSp1 = static_cast<int16_t>(aux[40]);
  f.vddRam = static_cast<int16_t>(aux[42]);
  f.ctrlReg1 = ctrl;
  f.subpage = subpage;

  // 6) Calibration math: updates ONLY the fresh half of to_ (carry-over).
  const float vdd = fw::mlx::getVdd(f, params_);
  const float ta = fw::mlx::getTa(f, params_);
  FW_LOG_THROTTLED(5000, FW_L_DEBUG, "cam",
                   "raw: sp=%u vbe=%d cp0=%d ptat=%d cp1=%d vdd=%d px[0]=%u -> Ta=%.2f C Vdd=%.3f V",
                   subpage ? 1u : 0u,
                   (int)f.vbe, (int)f.cpSp0, (int)f.ptat, (int)f.cpSp1, (int)f.vddRam,
                   (unsigned)ram_[0], ta, vdd);
  // Torn-frame safety net: if the aux words were read mid-update they decode
  // to physically impossible values. Discard and let the capture task retry
  // on the next data-ready — publishing garbage would poison stats AND fire
  // false alarms (a hot-pixel outlier is legitimate data; a -3 V supply is not).
  if (!(vdd > 2.0f && vdd < 4.5f) || !(ta > -40.0f && ta < 150.0f)) {
    torn_frames_++;
    FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "torn frame discarded (Ta %.1f C, Vdd %.3f V; %lu so far)",
                     ta, vdd, (unsigned long)torn_frames_);
    return false;
  }
  const float trC = ta + tr_offset_c_; // reflected temperature default: Ta - 8
  fw::mlx::calculateTo(f, params_, emissivity_, trC, to_);

  // 7) Defective-pixel correction. Two sources:
  //    a) EE-flagged pixels (datasheet §9): <=4 guaranteed, never adjacent.
  //    b) UNFLAGGED dead/special elements: the sensor's spec range is -40..+300
  //       C, so a computed value far outside it cannot be a real measurement:
  //       catch those per frame and DPC them too (a genuinely hot object at
  //       <=300 C is never touched — alarms stay intact). Note: pixels sitting
  //       right at ambient temperature read back as small SIGNED codes around
  //       zero (see calculateTo) and are perfectly in-spec; only true outliers
  //       land here.
  if (dpc_enabled_) {
    uint16_t bad[48];
    int nb = 0;
    for (int i = 0; i < params_.brokenCount && nb < 47; ++i) bad[nb++] = params_.brokenPixels[i];
    for (int i = 0; i < params_.outlierCount && nb < 47; ++i) bad[nb++] = params_.outlierPixels[i];
    int unflagged = 0;
    for (int i = 0; i < fw::mlx::kPixels; ++i)
      if (to_[i] < -100.0f || to_[i] > 400.0f) {
        if (nb < 47) bad[nb++] = static_cast<uint16_t>(i);
        unflagged++;
      }
    if (unflagged > 32) { // systemic garbage, not a few dead pixels
      torn_frames_++;
      FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "frame discarded: %d out-of-spec pixels (systemic)", unflagged);
      return false;
    }
    if (nb > 0) {
      bad[nb] = 0xFFFF;
      fw::mlx::badPixelMedian(bad, to_);
      if (unflagged > 0)
        FW_LOG_THROTTLED(5000, FW_L_INFO, "cam", "DPC: %d unflagged dead pixel(s) corrected this frame (%lu total)",
                         unflagged, (unsigned long)(unflagged_total_ += unflagged));
    }
  }

  // 7b) Software filter chain — this sensor has no built-in filters, so the
  //     same FilterCfg contract as MI48 is implemented on-device (see
  //     camera/mlx90640_filter.h): temporal EMA -> spatial median. DPC ran
  //     first so dead pixels never feed the filter state.
  const float* src = to_;
  if (f_.temporal_enable || f_.rollavg_enable) { applyTemporal(); src = flt_; }
  if (f_.median_enable) {
    fw::mlx::medianGrid(src, fw::mlx::kCols, fw::mlx::kRows, f_.median_kernel ? 5 : 3, med_);
    src = med_;
  }

  // 8) Canonical form: Kelvin x 10 (DESIGN.md §4.1), plus the whole-frame
  //    offset correction (deg C == K for a difference).
  for (int i = 0; i < fw::mlx::kPixels; ++i) {
    const int32_t v = static_cast<int32_t>(lround((src[i] + offset_corr_c_ + 273.15f) * 10.0f));
    out[i] = static_cast<uint16_t>(v < 0 ? 0 : (v > 65535 ? 65535 : v));
  }

  ready_events_++;
  frames_read_++;
  return true;
}
