// SPDX-License-Identifier: MIT
#include "camera/mi48.h"

#include "fw.h" // pin map (DESIGN.md §2.4)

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

// FRAME_MODE bits
constexpr uint8_t MODE_SINGLE_FRAME    = 0x01;
constexpr uint8_t MODE_CONTINUOUS      = 0x02;
constexpr uint8_t MODE_NO_HEADER       = 0x20; // skip the 8-word SPI frame header

// STATUS flags
constexpr uint8_t ST_READOUT_TOO_SLOW = 0x02;
constexpr uint8_t ST_IF_ERROR         = 0x04;
constexpr uint8_t ST_CAPTURE_ERROR    = 0x08;
constexpr uint8_t ST_DATA_READY       = 0x10;
constexpr uint8_t ST_BOOTING_UP       = 0x20;

// SPI frame header layout (present only in bridge/EVK mode)
constexpr size_t HDR_WORDS = 8; // FRCNT, SXVDD, SXTA, TIME x2, MAXV, MINV, CRC
constexpr size_t HDR_CRC   = 7;

constexpr uint8_t I2C_ADDR = 0x40; // default per Waveshare wiki (0x41 via 0R option)

// SPI clock: a full frame is ~9.9 KB = ~80 kbit; at 20 MHz that is ~4 ms of
// readout, comfortably inside the 40 ms period at 25 fps. Lower if CRC errors
// appear on long/noisy wiring (10 MHz -> ~8 ms).
constexpr uint32_t SPI_HZ = 20000000;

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
  if (self_) self_->ready_flag_ = true;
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

  SPI.begin(PIN_CAM_CLK, PIN_CAM_MISO, PIN_CAM_MOSI); // CS handled manually
  pinMode(PIN_CAM_CS, OUTPUT);
  digitalWrite(PIN_CAM_CS, HIGH);

  pinMode(PIN_CAM_READY, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_CAM_READY), onReadyISR, RISING);

  uint8_t evk = 0;
  bool has_bridge = regRead(REG_EVK_TEST, evk) && (evk == 0xFF);

  if (!has_bridge) {
    // Bare module: load calibration from flash and initialize the SenXor.
    if (!regWrite(REG_SENXOR_POWERUP, 0x13)) return false;
    delay(150);
  }
  if (!waitForBoot(3000)) return false;

  // Camera type -> FPA shape (vendor demo: types 0/1/3/4 are 80x62, type 2 is 32x32).
  uint8_t type = 0;
  if (regRead(REG_SENXOR_TYPE, type)) {
    switch (type) {
      case 2: caps_.width = 32; caps_.height = 32; break;
      default: caps_.width = 80; caps_.height = 62; break; // 0,1,3,4 and unknown
    }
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
  // Wait for D_READY. The ISR fires on the rising edge; also honor a frame
  // that is already latched (pin high without an observed edge).
  uint32_t t0 = millis();
  while (!ready_flag_) {
    if (digitalRead(PIN_CAM_READY) == HIGH) ready_flag_ = true;
    if (millis() - t0 > timeout_ms) return false;
    delay(1);
  }
  ready_flag_ = false;

  digitalWrite(PIN_CAM_CS, LOW);
  delayMicroseconds(50); // CS setup before the first clock

  bool ok = true;
  uint8_t hdr[HDR_WORDS] = {0};
  if (header_) {
    for (size_t i = 0; i < HDR_WORDS; i++) hdr[i] = readWord();
  }
  for (uint16_t i = 0; i < pixels_; i++) out[i] = readWord();

  digitalWrite(PIN_CAM_CS, HIGH);

  if (header_) {
    // CRC-16/CCITT-FALSE over the pixel payload bytes in wire order.
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < pixels_; i++) {
      const uint8_t hi = out[i] >> 8, lo = out[i] & 0xFF;
      for (const uint8_t b : {hi, lo}) {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (int k = 0; k < 8; k++)
          crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
      }
    }
    if (crc != hdr[HDR_CRC]) crc_errors_++;
  }

  frames_read_++;
  return ok;
}

ThermalBackend* createBackend() { return new MI48(); }
