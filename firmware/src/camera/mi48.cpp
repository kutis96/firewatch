// SPDX-License-Identifier: MIT
#include "camera/mi48.h"

#include "fw.h"    // pin map (DESIGN.md §2.4)
#include "fw_log.h"

#include <SPI.h>
#include <Wire.h>

namespace {
// MI48 register map (vendor demo, mi48.py)
constexpr uint8_t REG_EVK_TEST      = 0x00; // read: 0xFF => EVK bridge board present
constexpr uint8_t REG_SENXOR_POWERUP = 0xB0; // write 0x13: load calibration, init SenXor
constexpr uint8_t REG_FRAME_MODE    = 0xB1; // RW capture mode
constexpr uint8_t REG_FW_VERSION_1  = 0xB2;
constexpr uint8_t REG_FW_VERSION_2  = 0xB3;
constexpr uint8_t REG_FRAME_RATE    = 0xB4; // RW divisor: actual fps = maxfps / divisor
constexpr uint8_t REG_STATUS        = 0xB6; // RO status flags
constexpr uint8_t REG_SENXOR_TYPE   = 0xBA; // RO camera type -> FPA shape
constexpr uint8_t REG_EMISSIVITY    = 0xCA; // RW emissivity, integer percent
constexpr uint8_t REG_OFFSET_CORR   = 0xCB; // RW whole-frame offset correction (0.05 K per LSB)

// Filtering (datasheet v3.1.3, Tables 19-21). FILTER_CONTROL bits:
//   bit0 TEMPORAL_ENABLE  bit1 TEMPORAL_INIT (write 1 whenever a new
//   FILTER_SETTING_1 value is written; auto-clears after ~40 ms init)
//   bit2 ROLL_AVG_ENABLE  bit5 MEDIAN_KERNEL_SELECT (0=3x3, 1=5x5)
//   bit6 MEDIAN_ENABLE
constexpr uint8_t REG_FILTER_CONTROL    = 0xD0;
constexpr uint8_t REG_FILTER_SETTING_1L = 0xD1; // temporal strength, LSB
constexpr uint8_t REG_FILTER_SETTING_1H = 0xD2; // temporal strength, MSB
constexpr uint8_t REG_FILTER_SETTING_2  = 0xD3; // rolling-average N frames
constexpr uint8_t FC_TEMPORAL_ENABLE = 0x01;
constexpr uint8_t FC_TEMPORAL_INIT   = 0x02;
constexpr uint8_t FC_ROLLAVG_ENABLE  = 0x04;
constexpr uint8_t FC_MEDIAN_KERNEL   = 0x20; // bit5: 0=3x3, 1=5x5
constexpr uint8_t FC_MEDIAN_ENABLE   = 0x40;

// FRAME_MODE bits
constexpr uint8_t MODE_SINGLE_FRAME    = 0x01;
constexpr uint8_t MODE_CONTINUOUS      = 0x02;
constexpr uint8_t MODE_NO_HEADER       = 0x20; // skip the 80-word SPI frame header

// STATUS flags
constexpr uint8_t ST_READOUT_TOO_SLOW = 0x02;
constexpr uint8_t ST_IF_ERROR         = 0x04;
constexpr uint8_t ST_CAPTURE_ERROR    = 0x08;
constexpr uint8_t ST_DATA_READY       = 0x10;
constexpr uint8_t ST_BOOTING_UP       = 0x20;

// SPI frame header: ALWAYS 80 words when present (vendor demo:
// size_in_words += cols, cols = fpa_shape[0] = 80). The first 8 are the
// public fields; words 8..79 are reserved padding. All 80 must be clocked
// out per frame or D_READY never deasserts (module counts toward full-frame
// readout) and every other window lands mid-frame.
constexpr size_t HDR_WORDS = 80;
constexpr size_t HDR_CRC   = 7; // CRC-16/CCITT-FALSE over the pixel payload

constexpr uint8_t I2C_ADDR = 0x40; // default per Waveshare wiki (0x41 via 0R option)

// SPI clock default: a full frame is ~9.9 KB = ~80 kbit; at 20 MHz that is
// ~4 ms of readout, comfortably inside the 40 ms period at 25 fps. Runtime-
// configurable via mi48_spi_hz (NVS + /api/config) for wiring experiments.

MI48* self_ = nullptr; // ISR trampoline target

uint16_t crc16CcittFalse(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF; // CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect
  for (size_t i = 0; i < len; i++) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

uint16_t readWord() {
  // Module emits MSB-first 16-bit words. Read as two explicit bytes so the
  // result is independent of any hardware word-ordering quirks.
  uint8_t hi = SPI.transfer(0x00);
  uint8_t lo = SPI.transfer(0x00);
  return static_cast<uint16_t>((hi << 8) | lo);
}
} // namespace

void MI48::onReadyISR() {
  if (self_) { self_->ready_flag_ = true; self_->ready_edges_++; }
}

bool MI48::regRead(uint8_t reg, uint8_t& out) {
  for (int attempt = 0; attempt < 3; attempt++) {
    Wire.beginTransmission(I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) continue;
    if (Wire.requestFrom(static_cast<uint8_t>(I2C_ADDR), static_cast<uint8_t>(1)) != 1) continue;
    out = static_cast<uint8_t>(Wire.read());
    return true;
  }
  Wire.endTransmission(); // bus error recovery
  FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "I2C reg read failed (reg 0x%02X, addr 0x%02X) - check SDA/SCL + pull-ups", (unsigned)reg, (unsigned)I2C_ADDR);
  return false;
}

bool MI48::regWrite(uint8_t reg, uint8_t val) {
  for (int attempt = 0; attempt < 3; attempt++) {
    Wire.beginTransmission(I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    if (Wire.endTransmission() == 0) return true;
  }
  Wire.endTransmission(); // bus error recovery
  return false;
}

bool MI48::waitForBoot(uint32_t timeout_ms) {
  uint32_t t0 = millis();
  for (;;) {
    uint8_t st = 0;
    if (regRead(REG_STATUS, st)) {
      if (!(st & ST_BOOTING_UP)) return true;
    }
    if (millis() - t0 > timeout_ms) return false;
    delay(10);
  }
}

bool MI48::setFilters(const FilterCfg& f) {
  // Temporal strength is a 16-bit value split across 0xD1 (LSB) / 0xD2 (MSB).
  // The datasheet requires TEMPORAL_INIT=1 whenever a new strength value is
  // written; the module auto-clears the bit once init completes (~40 ms). We
  // always (re)write the strength registers, so we always raise INIT.
  bool ok = true;
  ok &= regWrite(REG_FILTER_SETTING_1L, static_cast<uint8_t>(f.temporal_strength & 0xFF));
  ok &= regWrite(REG_FILTER_SETTING_1H, static_cast<uint8_t>((f.temporal_strength >> 8) & 0xFF));
  ok &= regWrite(REG_FILTER_SETTING_2, static_cast<uint8_t>(f.rollavg_frames));

  uint8_t ctrl = 0;
  if (f.temporal_enable) ctrl |= FC_TEMPORAL_ENABLE;
  ctrl |= FC_TEMPORAL_INIT; // init the temporal filter with the new strength
  if (f.rollavg_enable)   ctrl |= FC_ROLLAVG_ENABLE;
  if (f.median_kernel)     ctrl |= FC_MEDIAN_KERNEL;
  if (f.median_enable)     ctrl |= FC_MEDIAN_ENABLE;
  ok &= regWrite(REG_FILTER_CONTROL, ctrl);

  FW_LOG(FW_L_INFO, "cam", "filters: temporal=%d strength=%u rollavg=%d n=%u median=%s ctrl=0x%02X -> %s",
         (int)f.temporal_enable, (unsigned)f.temporal_strength, (int)f.rollavg_enable,
         (unsigned)f.rollavg_frames, f.median_enable ? (f.median_kernel ? "5x5" : "3x3") : "off",
         ctrl, ok ? "ok" : "I2C write FAILED");
  return ok;
}

bool MI48::begin(const BackendCfg& cfg) {
  self_ = this;

  // Hardware reset pulse: nRESET is active low, external pull-up keeps the
  // module out of reset while the ESP32 boots (DESIGN.md §2.4).
  pinMode(PIN_CAM_RESET, OUTPUT);
  digitalWrite(PIN_CAM_RESET, HIGH);
  delay(50);
  digitalWrite(PIN_CAM_RESET, LOW);
  delay(20);
  digitalWrite(PIN_CAM_RESET, HIGH);
  delay(300); // let the module finish its own boot

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000); // conservative; the module is not in a hurry

  SPI.begin(PIN_CAM_CLK, PIN_CAM_MISO, PIN_CAM_MOSI, -1); // CS manual
  // arduino-esp32's SPIClass::begin() takes no frequency; the clock lives in
  // the transaction settings, applied per frame read (readFrame).
  spi_set_ = SPISettings(cfg.spi_hz, MSBFIRST, SPI_MODE0);
  FW_LOG(FW_L_INFO, "cam", "SPI clock: %lu Hz", (unsigned long)cfg.spi_hz);
  pinMode(PIN_CAM_CS, OUTPUT);
  digitalWrite(PIN_CAM_CS, HIGH);

  pinMode(PIN_CAM_READY, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_CAM_READY), onReadyISR, RISING);

  uint8_t evk = 0;
  const bool evk_read_ok = regRead(REG_EVK_TEST, evk);
  const bool has_bridge = evk_read_ok && (evk == 0xFF);
  FW_LOG(has_bridge ? FW_L_INFO : FW_L_WARN, "cam",
         "EVK_TEST read %s: header mode = %s",
         evk_read_ok ? "ok" : "FAILED (no ACK on 0x40?)", has_bridge ? "present" : "absent");

  if (!has_bridge) {
    // Bare module: load calibration from flash and initialize the SenXor.
    if (!regWrite(REG_SENXOR_POWERUP, 0x13)) return false;
    delay(150);
  }
  if (!waitForBoot(3000)) {
    FW_LOG(FW_L_ERROR, "cam", "SenXor still BOOTING_UP after 3 s - is the module powered and out of reset?");
    return false;
  }

  uint8_t fw1 = 0, fw2 = 0;
  if (regRead(REG_FW_VERSION_1, fw1) && regRead(REG_FW_VERSION_2, fw2)) {
    // FW_VERSION_1 packs major/minor in nibbles (vendor get_fw_version()).
    FW_LOG(FW_L_INFO, "cam", "module firmware: %u.%u.%u (STATUS.DATA_READY polling needs >= 2.1)",
           (unsigned)(fw1 >> 4), (unsigned)(fw1 & 0x0F), (unsigned)fw2);
  }

  ready_poll_ = (cfg.ready_poll == 1);
  FW_LOG(FW_L_INFO, "cam", "frame gating: %s", ready_poll_ ? "STATUS.DATA_READY poll (I2C)" : "D_READY pin");

  // Camera type -> FPA shape (vendor demo: types 0/1/3/4 are 80x62, type 2 is 32x32).
  uint8_t type = 0;
  if (regRead(REG_SENXOR_TYPE, type)) {
    switch (type) {
      case 2: caps_.width = 32; caps_.height = 32; break;
      default: caps_.width = 80; caps_.height = 62; break; // 0,1,3,4 and unknown
    }
    FW_LOG(FW_L_INFO, "cam", "SenXor type %u -> %ux%u", (unsigned)type, (unsigned)caps_.width, (unsigned)caps_.height);
  } else {
    FW_LOG(FW_L_WARN, "cam", "SENXOR_TYPE unreadable; assuming %ux%u", caps_.width, caps_.height);
  }
  pixels_ = static_cast<uint16_t>(caps_.width * caps_.height);

  header_ = (cfg.header_mode == 1) ? true : (cfg.header_mode == -1) ? false : has_bridge;

  // Emissivity is an integer percent in the register; offset correction is
  // 0.05 K per LSB (vendor demo constants).
  regWrite(REG_EMISSIVITY, static_cast<uint8_t>(constrain(static_cast<long>(lround(cfg.emissivity * 100)), 1, 100)));
  if (cfg.offset_corr_c != 0.0f) {
    int32_t lsb = lround(cfg.offset_corr_c / 0.05f); // deg C == K for a difference
    regWrite(REG_OFFSET_CORR, static_cast<uint8_t>(constrain(static_cast<long>(lsb), -127, 127)));
  }

  setFps(cfg.fps_target);
  setFilters(cfg.filters); // persistent filter prefs from NVS (DESIGN.md §8)

  uint8_t mode = MODE_CONTINUOUS | (header_ ? 0 : MODE_NO_HEADER);
  return regWrite(REG_FRAME_MODE, mode);
}

void MI48::end() {
  detachInterrupt(digitalPinToInterrupt(PIN_CAM_READY));
  uint8_t st = 0;
  if (regRead(REG_FRAME_MODE, st)) regWrite(REG_FRAME_MODE, st & ~(MODE_SINGLE_FRAME | MODE_CONTINUOUS));
}

bool MI48::setFps(float fps) {
  if (fps <= 0.0f || maxfps_ <= 0.0f) return false;
  divisor_ = static_cast<uint8_t>(constrain(lround(maxfps_ / fps), 1, 255));
  bool ok = regWrite(REG_FRAME_RATE, divisor_);
  // The vendor demo reports actual fps as maxfps/divisor for this sensor family.
  return ok;
}

float MI48::actualFps() const {
  return (divisor_ > 0) ? maxfps_ / static_cast<float>(divisor_) : maxfps_;
}

bool MI48::readFrame(uint16_t* out, uint32_t timeout_ms) {
  // Wait for frame-ready. Two mechanisms (mi48_ready_poll):
  //   pin:    D_READY rising edge via ISR; also honor a latched-high pin.
  //   poll:   STATUS.DATA_READY bit over I2C — the vendor demo's fallback
  //           when no DATA_READY pin is wired (needs module fw >= 2.1).
  uint32_t t0 = millis();
  if (ready_poll_) {
    for (;;) {
      uint8_t st = 0;
      if (regRead(REG_STATUS, st) && (st & ST_DATA_READY)) break;
      if (millis() - t0 > timeout_ms) return false;
      delay(1);
    }
  } else {
    while (!ready_flag_) {
      if (digitalRead(PIN_CAM_READY) == HIGH) ready_flag_ = true;
      if (millis() - t0 > timeout_ms) return false;
      delay(1);
    }
    ready_flag_ = false;
  }

  digitalWrite(PIN_CAM_CS, LOW);
  delayMicroseconds(50); // CS setup before the first clock
  SPI.beginTransaction(spi_set_);

  bool ok = true;
  uint16_t hdr[HDR_WORDS] = {0}; // 16-bit words: truncating to uint8_t here
                                  // mangles the header CRC (word 7) -> false mismatches
  if (header_) {
    for (size_t i = 0; i < HDR_WORDS; i++) hdr[i] = readWord();
  }
  for (uint16_t i = 0; i < pixels_; i++) out[i] = readWord();

  digitalWrite(PIN_CAM_CS, HIGH);
  SPI.endTransaction();

  if (header_) {
    // CRC-16/CCITT-FALSE over the pixel payload. Quirk verified against a
    // captured frame: the module feeds each 16-bit word to its CRC engine in
    // LITTLE-endian byte order (lo, hi) even though SPI transmits MSB-first.
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < pixels_; i++) {
      const uint8_t lo = out[i] & 0xFF, hi = out[i] >> 8;
      for (const uint8_t b : {lo, hi}) {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (int k = 0; k < 8; k++)
          crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
      }
    }
    if (crc != hdr[HDR_CRC]) {
      crc_errors_++;
      FW_LOG_THROTTLED(5000, FW_L_WARN, "cam", "frame CRC mismatch (%lu so far, hdr FRCNT=%u) - wiring/SPI clock too fast?",
                       (unsigned long)crc_errors_, (unsigned)hdr[0]);
    }
  }

  frames_read_++;
  return ok;
}

ThermalBackend* createBackend() { return new MI48(); }
