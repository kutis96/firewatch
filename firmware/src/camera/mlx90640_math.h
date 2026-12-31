#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — MLX90640 (32x24) object-temperature math. Pure + Arduino-free so
// the whole calibration pipeline is unit-tested on the host (DESIGN.md §10).
//
// Sources (cross-checked against each other):
//   * Melexis "MLX90640 32x24 IR array Datasheet" rev. 13, §10-§11 — register
//     map, reading patterns, refresh-rate control, and the worked example in
//     §11.2 (pixel (12,16) -> ~80.3 C), which anchors our native tests.
//   * Melexis official driver `mlx90640-library` (Apache-2.0) — executable
//     reference for the calibration math; vendored under test/third_party/
//     purely as a differential-testing oracle, never linked into firmware.
//
// IL-correction gating matches the reference EXACTLY (do not "simplify"): we
//   apply the interleaved-mode correction iff current pattern != calibration
//   pattern, in all four running/calibration combinations.
//   The reference's comparison `mode == calibrationModeEE` looks odd but is
//   consistent: mode = (ctrl1 & 0x1000) >> 5 gives 128/0 for chess/il, and
//   calibrationModeEE = ((ee[10] & 0x0800) >> 4) ^ 0x80 also gives 128 (chess-
//   calibrated) / 0 (interleaved-calibrated) — so the two encodings DO match,
//   and the correction is skipped exactly when patterns agree. (An earlier
//   misreading of `>> 5` as yielding 32 led to a wrong "deviation" here; the
//   differential tests pin down all four cases.)

#include <cmath>
#include <cstdint>

namespace fw::mlx {

constexpr int kPixels = 768;    // 32 x 24 FIR pixels
constexpr int kCols = 32;
constexpr int kRows = 24;
constexpr int kEeWords = 832;   // EE dump: 0x2400..0x273F (per-pixel words at +64)

// Fixed-point scale used to store the reciprocal-sensitivity array as uint16
// (same scheme as the reference implementation, kept for bit-compatibility).
constexpr float kScaleAlpha = 1e-6f;

// Calibration parameters extracted once from the EE dump after boot.
struct Params {
  // VDD sensor (EE 0x2433)
  int16_t kvdd = 0;             // signed byte * 32
  int32_t vdd25 = 0;            // ((lsb - 256) << 5) - 8192
  // PTAT / ambient sensor (EE 0x2410, 0x2431, 0x2432)
  float kvPtat = 0.0f;          // signed 6-bit / 4096
  float ktPtat = 0.0f;          // signed 10-bit / 8
  uint16_t vptat25 = 0;
  float alphaPtat = 8.0f;       // (EE[0x2410] & 0xF000) / 2^14 + 8
  int16_t gainEe = 0;           // EE 0x2430
  float tgc = 0.0f;             // gradient compensation, int8(EE[0x243C].lo)/32
  float cpKv = 0.0f, cpKta = 0.0f;
  uint8_t resolutionEe = 2;     // EE 0x2438 bits [13:12]; 2 == 18-bit default
  bool calibChess = true;       // !(EE[0x240A] bit 11); see deviation note above
  float ksTa = 0.0f;            // int8(EE[0x243C].hi) / 8192
  float ksTo[4] = {0, 0, 0, 0}; // per-range sensitivity slopes
  float ct[4] = {-40, 0, 160, 320}; // corner temps: -40, 0, CT3, CT4 (deg C)
  uint16_t alpha[kPixels];      // fixed-point form of kScaleAlpha/alpha_real
  uint8_t alphaScale = 0;       // rescale exponent chosen at extraction
  int16_t offset[kPixels];
  int8_t kta[kPixels];          // rescaled to int8 range (see ktaScale)
  uint8_t ktaScale = 0;
  int8_t kv[kPixels];           // rescaled to int8 range (see kvScale)
  uint8_t kvScale = 0;
  float cpAlpha[2] = {0, 0};    // compensation pixel, per subpage
  int16_t cpOffset[2] = {0, 0};
  float ilChessC[3] = {0, 0, 0}; // interleaved-mode correction coefficients
  // Defective pixels (datasheet §9): up to 4 total, never adjacent.
  uint16_t brokenPixels[5];     // each list is 0xFFFF-terminated
  uint16_t outlierPixels[5];
  int brokenCount = 0;
  int outlierCount = 0;
};

// One captured frame: the 768 pixel words plus the six auxiliary RAM words,
// the current control-register-1 value and which subpage was just measured.
struct FrameRaw {
  const uint16_t* pixels = nullptr; // RAM 0x0400..0x06FF (row-major, 32/row)
  int16_t vbe = 0;                  // RAM 0x0700
  int16_t cpSp0 = 0;                // RAM 0x0708
  int16_t gainRam = 0;              // RAM 0x070A (per-frame gain reference)
  int16_t ptat = 0;                 // RAM 0x0720
  int16_t cpSp1 = 0;                // RAM 0x0728
  int16_t vddRam = 0;               // RAM 0x072A
  uint16_t ctrlReg1 = 0;            // control register 1 (0x800D) as read back
  bool subpage = false;             // "last measured subpage" (status bit 0)
};

// --- small signed-field helpers -------------------------------------------

inline int signExtend(uint32_t v, int bits) {
  const uint32_t top = 1u << (bits - 1);
  return static_cast<int>((v & ((1u << bits) - 1)) ^ top) - static_cast<int>(top);
}

// Unsigned field extraction (scales and corner-temperature nibbles are
// unsigned in the reference implementation — sign-extending them would yield
// negative shift amounts).
inline int field(uint32_t v, int shift, int bits) { return static_cast<int>((v >> shift) & ((1u << bits) - 1)); }

// --- parameter extraction (once after boot) ---------------------------------

// True if any two registered bad pixels are within one pixel of each other.
inline bool adjacentBadPixels(const Params& p);

inline bool extractParams(const uint16_t ee[kEeWords], Params& p) {
  // VDD sensor (signed byte, then x32 — sign-extend BEFORE widening).
  p.kvdd = static_cast<int16_t>(signExtend(ee[51] >> 8, 8)) * 32;
  const int vdd25Raw = static_cast<int>(ee[51] & 0xFF);
  p.vdd25 = (static_cast<int32_t>(vdd25Raw - 256) << 5) - 8192;

  // PTAT / ambient sensor.
  p.kvPtat = static_cast<float>(signExtend(ee[50] >> 10, 6)) / 4096.0f;
  p.ktPtat = static_cast<float>(signExtend(ee[50], 10)) / 8.0f;
  p.vptat25 = ee[49];
  p.alphaPtat = static_cast<float>((ee[16] & 0xF000) >> 14) + 8.0f;

  // Common coefficients.
  p.gainEe = static_cast<int16_t>(ee[48]);
  p.tgc = static_cast<float>(signExtend(ee[60], 8)) / 32.0f;
  p.resolutionEe = static_cast<uint8_t>((ee[56] & 0x3000) >> 12);
  // Calibration pattern: EE 0x240A "Device Options" bit 11 set means the part
  // was calibrated in interleaved mode (see deviation note at top of file).
  p.calibChess = ((ee[10] & 0x0800) == 0);
  p.ksTa = static_cast<float>(signExtend(ee[60] >> 8, 8)) / 8192.0f;

  // Corner temperatures + per-range slopes (EE 0x243D..0x243F).
  const int step = field(ee[63], 12, 2) * 10;
  p.ct[0] = -40.0f;
  p.ct[1] = 0.0f;
  p.ct[2] = static_cast<float>(field(ee[63], 4, 4)) * step;
  p.ct[3] = p.ct[2] + static_cast<float>(field(ee[63], 8, 4)) * step;
  const int ksToScaleBits = field(ee[63], 0, 4) + 8;
  const float ksToScale = static_cast<float>(1u << ksToScaleBits);
  p.ksTo[0] = static_cast<float>(signExtend(ee[61], 8)) / ksToScale;
  p.ksTo[1] = static_cast<float>(signExtend(ee[61] >> 8, 8)) / ksToScale;
  p.ksTo[2] = static_cast<float>(signExtend(ee[62], 8)) / ksToScale;
  p.ksTo[3] = static_cast<float>(signExtend(ee[62] >> 8, 8)) / ksToScale;

  // Compensation pixel (must precede alpha: TGC pre-subtraction uses it).
  const int cpAlphaScaleBits = field(ee[32], 12, 4) + 27;
  p.cpOffset[0] = static_cast<int16_t>(signExtend(ee[58], 10));
  p.cpOffset[1] = static_cast<int16_t>(signExtend((ee[58] >> 10) & 0x3F, 6)) + p.cpOffset[0];
  p.cpAlpha[0] = static_cast<float>(signExtend(ee[57], 10)) / std::ldexp(1.0f, cpAlphaScaleBits);
  const int cpRatio = signExtend((ee[57] >> 10) & 0x3F, 6);
  p.cpAlpha[1] = (1.0f + static_cast<float>(cpRatio) / 128.0f) * p.cpAlpha[0];

  const int ktaScale1Bits = field(ee[56], 4, 4) + 8;
  const int kvScaleBits = field(ee[56], 8, 4);
  p.cpKta = static_cast<float>(signExtend(ee[59], 8)) / std::ldexp(1.0f, ktaScale1Bits);
  p.cpKv = static_cast<float>(signExtend(ee[59] >> 8, 8)) / std::ldexp(1.0f, kvScaleBits);

  // Per-pixel arrays. Row/column correction tables first (OCC: EE 0x2412..0x241F,
  // ACC: EE 0x2422..0x242F), then the per-pixel words at ee[64 + pixel].
  int occRow[kRows], accRow[kRows];
  for (int i = 0; i < kRows / 4; ++i) {
    const uint16_t wO = ee[18 + i], wA = ee[34 + i];
    for (int n = 0; n < 4; ++n) {
      occRow[i * 4 + n] = signExtend((wO >> (4 * n)) & 0xF, 4);
      accRow[i * 4 + n] = signExtend((wA >> (4 * n)) & 0xF, 4);
    }
  }
  int occCol[kCols], accCol[kCols];
  for (int i = 0; i < kCols / 4; ++i) {
    const uint16_t wO = ee[24 + i], wA = ee[40 + i];
    for (int n = 0; n < 4; ++n) {
      occCol[i * 4 + n] = signExtend((wO >> (4 * n)) & 0xF, 4);
      accCol[i * 4 + n] = signExtend((wA >> (4 * n)) & 0xF, 4);
    }
  }

  const int occRemScale = field(ee[16], 0, 4);
  const int occRowScale = field(ee[16], 8, 4);
  const int occColScale = field(ee[16], 4, 4);
  const int16_t offsetRef = static_cast<int16_t>(ee[17]);

  const int accRemScale = field(ee[32], 0, 4);
  const int accRowScale = field(ee[32], 8, 4);
  const int accColScale = field(ee[32], 4, 4);
  const int alphaScaleBits = field(ee[32], 12, 4) + 30;
  const int alphaRef = static_cast<int>(ee[33]);

  // Row/col-parity quadrant tables (shared by Kta and Kv).
  const int ktaRc[4] = {signExtend(ee[54] >> 8, 8), signExtend(ee[55] >> 8, 8),
                        signExtend(ee[54], 8), signExtend(ee[55], 8)};
  const int kvT[4] = {signExtend((ee[52] & 0xF000) >> 12, 4), signExtend((ee[52] >> 4) & 0xF, 4),
                      signExtend((ee[52] >> 8) & 0xF, 4), signExtend(ee[52], 4)};

  // Per-pixel word layout (datasheet Table 10): bits [15:10] offset (signed
  // 6-bit), [9:4] sensitivity (signed 6-bit), [3:1] Kta (signed 3-bit),
  // bit 0 outlier flag. A whole word of zero marks a broken pixel.
  //
  // The per-pixel values are pure functions of the EE dump + row/col tables,
  // so they are computed twice instead of kept in three 768-float temporaries
  // (~9.4 KB — too big for loopTask's boot stack, and a needless DRAM cost):
  // pass 1 finds the maxima that choose the int8/uint16 rescale exponents,
  // pass 2 writes the final fixed-point values (identical inputs -> identical
  // results; no state is carried between passes).
  auto pixelAlpha = [&](int i, int j) -> float {
    const uint16_t w = ee[64 + i * kCols + j];
    float a = static_cast<float>(signExtend((w >> 4) & 0x3F, 6));
    a *= std::ldexp(1.0f, accRemScale);
    a += static_cast<float>(alphaRef + (accRow[i] << accRowScale) + (accCol[j] << accColScale));
    a /= std::ldexp(1.0f, alphaScaleBits);
    // TGC pre-compensation: the reference subtracts tgc * mean(cpAlpha) here.
    a -= p.tgc * (p.cpAlpha[0] + p.cpAlpha[1]) / 2.0f;
    return kScaleAlpha / a;
  };
  auto pixelKta = [&](int i, int j) -> float {
    const uint16_t w = ee[64 + i * kCols + j];
    const int idx = i * kCols + j;
    const int split = 2 * (i - (idx / 64) * 2) + (j % 2); // row/col parity quadrant
    const float kt = static_cast<float>(signExtend((w >> 1) & 0x7, 3)) *
                        std::ldexp(1.0f, field(ee[56], 0, 4)) +
                    static_cast<float>(ktaRc[split]);
    return kt / std::ldexp(1.0f, ktaScale1Bits); // int8-rescaled below
  };
  auto pixelKv = [&](int i, int j) -> float {
    const int idx = i * kCols + j;
    const int split = 2 * (i - (idx / 64) * 2) + (j % 2);
    return static_cast<float>(kvT[split]) / std::ldexp(1.0f, kvScaleBits);
  };

  // Pass 1: per-pixel offsets (scale-independent) + maxima for rescaling.
  float maxKta = 0.0f, maxKv = 0.0f, maxA = 0.0f;
  for (int i = 0; i < kRows; ++i) {
    for (int j = 0; j < kCols; ++j) {
      const int idx = i * kCols + j;
      const uint16_t w = ee[64 + idx];

      const int off = signExtend((w >> 10) & 0x3F, 6) * (1 << occRemScale);
      p.offset[idx] = static_cast<int16_t>(off + offsetRef +
                                           (occRow[i] << occRowScale) + (occCol[j] << occColScale));

      const float a = pixelAlpha(i, j);
      if (a > maxA) maxA = a;
      const float kt = std::fabs(pixelKta(i, j));
      if (kt > maxKta) maxKta = kt;
      const float kv = std::fabs(pixelKv(i, j));
      if (kv > maxKv) maxKv = kv;
    }
  }

  int ktaScale = 0;
  while (maxKta < 63.4f) { maxKta *= 2.0f; ++ktaScale; }
  int kvScale = 0;
  while (maxKv < 63.4f) { maxKv *= 2.0f; ++kvScale; }

  // Pass 2: write the fixed-point values with the chosen exponents.
  for (int i = 0; i < kRows; ++i) {
    for (int j = 0; j < kCols; ++j) {
      const int idx = i * kCols + j;
      const float kt = pixelKta(i, j) * std::ldexp(1.0f, ktaScale);
      p.kta[idx] = static_cast<int8_t>(kt < 0 ? kt - 0.5f : kt + 0.5f);
      const float kv = pixelKv(i, j) * std::ldexp(1.0f, kvScale);
      p.kv[idx] = static_cast<int8_t>(kv < 0 ? kv - 0.5f : kv + 0.5f);
    }
  }
  p.ktaScale = static_cast<uint8_t>(ktaScale);
  p.kvScale = static_cast<uint8_t>(kvScale);

  // Rescale the reciprocal-sensitivity array into uint16 range.
  int aScale = 0;
  while (maxA < 32767.4f) { maxA *= 2.0f; ++aScale; }
  for (int i = 0; i < kRows; ++i) {
    for (int j = 0; j < kCols; ++j) {
      const int idx = i * kCols + j;
      const float v = pixelAlpha(i, j) * std::ldexp(1.0f, aScale);
      p.alpha[idx] = static_cast<uint16_t>(v + 0.5f);
    }
  }
  p.alphaScale = static_cast<uint8_t>(aScale);

  // Interleaved-mode correction coefficients (EE 0x2435).
  p.ilChessC[0] = static_cast<float>(signExtend(ee[53], 6)) / 16.0f;
  p.ilChessC[1] = static_cast<float>(signExtend((ee[53] >> 6) & 0x1F, 5)) / 2.0f;
  p.ilChessC[2] = static_cast<float>(signExtend((ee[53] >> 11) & 0x1F, 5)) / 8.0f;

  // Defective pixels (datasheet §9 + Table 10 notes). Count ALL of them
  // (the lists only store the first five — overflow is a rejection condition).
  for (int i = 0; i < 5; ++i) { p.brokenPixels[i] = 0xFFFF; p.outlierPixels[i] = 0xFFFF; }
  int broken = 0, outlier = 0;
  for (int i = 0; i < kPixels; ++i) {
    if (ee[64 + i] == 0) {
      if (broken < 5) p.brokenPixels[broken] = static_cast<uint16_t>(i);
      broken++;
    } else if (ee[64 + i] & 0x1) {
      if (outlier < 5) p.outlierPixels[outlier] = static_cast<uint16_t>(i);
      outlier++;
    }
  }
  p.brokenCount = broken;
  p.outlierCount = outlier;

  // Sanity (datasheet §9): Melexis GUARANTEES <= 4 deviating pixels, never
  // adjacent — but a part with more is still electrically fine and DPC fills
  // any non-adjacent dead pixel from its neighbours. We only refuse what we
  // cannot represent (>5 per list) or correct reliably (adjacent pairs).
  return broken <= 5 && outlier <= 5 && !adjacentBadPixels(p);
}

// --- per-frame math ----------------------------------------------------------

inline float getVdd(const FrameRaw& f, const Params& p) {
  const int resRam = (f.ctrlReg1 >> 10) & 0x3; // control reg 1 bits [11:10]
  const float corr = std::ldexp(1.0f, static_cast<int>(p.resolutionEe) - resRam);
  return (corr * static_cast<float>(f.vddRam) - static_cast<float>(p.vdd25)) /
         static_cast<float>(p.kvdd) + 3.3f;
}

inline float getTa(const FrameRaw& f, const Params& p) {
  const float vdd = getVdd(f, p);
  const int16_t ptat = f.ptat;
  // Matches the reference (and the datasheet worked example: 12873.58 for the
  // sample data), i.e. ptat / (ptat*alphaPTAT + Vbe) * 2^18.
  const float ptatArt = static_cast<float>(ptat) /
                        (static_cast<float>(ptat) * p.alphaPtat + static_cast<float>(f.vbe)) *
                        std::ldexp(1.0f, 18);
  float ta = ptatArt / (1.0f + p.kvPtat * (vdd - 3.3f)) - static_cast<float>(p.vptat25);
  ta /= p.ktPtat;
  return ta + 25.0f;
}

// Updates ONLY the pixels fresh in this subpage (the other half must already
// hold their previous values — call on a persistent buffer, like the reference
// GetImage/CalculateTo pair). `to` is deg C.
inline void calculateTo(const FrameRaw& f, const Params& p, float emissivity, float trC,
                        float to[kPixels]) {
  if (emissivity <= 0.0f) emissivity = 1.0f;

  const float vdd = getVdd(f, p);
  const float ta = getTa(f, p);

  float ta4 = ta + 273.15f;
  ta4 *= ta4;
  ta4 *= ta4;
  float tr4 = trC + 273.15f;
  tr4 *= tr4;
  tr4 *= tr4;
  const float taTr = tr4 - (tr4 - ta4) / emissivity;

  const float ktaScale = std::ldexp(1.0f, p.ktaScale);
  const float kvScale = std::ldexp(1.0f, p.kvScale);
  const float alphaScale = std::ldexp(1.0f, p.alphaScale);

  // Range correction factors (datasheet §11.2.9.1).
  float alphaCorrR[4];
  alphaCorrR[0] = 1.0f / (1.0f + p.ksTo[0] * 40.0f);
  alphaCorrR[1] = 1.0f;
  alphaCorrR[2] = 1.0f + p.ksTo[1] * p.ct[2];
  alphaCorrR[3] = alphaCorrR[2] * (1.0f + p.ksTo[2] * (p.ct[3] - p.ct[2]));

  const float gain = static_cast<float>(p.gainEe) / static_cast<float>(f.gainRam);
  const bool currentChess = ((f.ctrlReg1 >> 12) & 0x1) != 0; // control reg 1 bit 12
  // Apply the pattern-conversion correction only when running and calibrated
  // patterns differ (see file header: reference semantics, all four cases).
  const bool applyIl = (currentChess != p.calibChess);

  float irDataCP[2];
  irDataCP[0] = static_cast<float>(f.cpSp0) * gain -
                static_cast<float>(p.cpOffset[0]) * (1.0f + p.cpKta * (ta - 25.0f)) *
                    (1.0f + p.cpKv * (vdd - 3.3f));
  const float cpOff1 = applyIl ? static_cast<float>(p.cpOffset[1] ) + p.ilChessC[0]
                               : static_cast<float>(p.cpOffset[1]);
  irDataCP[1] = static_cast<float>(f.cpSp1) * gain -
                cpOff1 * (1.0f + p.cpKta * (ta - 25.0f)) * (1.0f + p.cpKv * (vdd - 3.3f));

  const int sp = f.subpage ? 1 : 0;
  for (int pixelNumber = 0; pixelNumber < kPixels; ++pixelNumber) {
    const int row = pixelNumber / kCols;
    const int col = pixelNumber % kCols;
    const int ilPattern = row - (pixelNumber / 64) * 2; // row parity
    const int chessPattern = ilPattern ^ (col & 1);     // checkerboard parity
    const int pattern = currentChess ? chessPattern : ilPattern;
    if (pattern != sp) continue; // stale half of the frame: keep previous value

    // Pixel codes are two's-complement SIGNED 16-bit values — the reference
    // MLX90640_CalculateTo casts to int16_t. A pixel at ambient temperature
    // sits a few LSBs around zero, i.e. reads back as 0xFFxx/0x00xx; reading
    // it unsigned maps ~80% of a normal scene to +65k codes (~+1200 C), which
    // is exactly the garbage population observed on hardware (diag trace9).
    const float rawSigned = static_cast<float>(static_cast<int16_t>(f.pixels[pixelNumber]));
    float irData = rawSigned * gain;

    const float kta = static_cast<float>(p.kta[pixelNumber]) / ktaScale;
    const float kv = static_cast<float>(p.kv[pixelNumber]) / kvScale;
    irData -= static_cast<float>(p.offset[pixelNumber]) * (1.0f + kta * (ta - 25.0f)) *
              (1.0f + kv * (vdd - 3.3f));

    if (applyIl) {
      const int conversionPattern = ((pixelNumber + 2) / 4 - (pixelNumber + 3) / 4 +
                                     (pixelNumber + 1) / 4 - pixelNumber / 4) *
                                    (1 - 2 * ilPattern);
      irData += p.ilChessC[2] * (2 * ilPattern - 1) - p.ilChessC[1] * conversionPattern;
    }

    irData -= p.tgc * irDataCP[sp];
    irData /= emissivity;

    float alphaCompensated = kScaleAlpha * alphaScale / static_cast<float>(p.alpha[pixelNumber]);
    alphaCompensated *= (1.0f + p.ksTa * (ta - 25.0f));

    float sx = alphaCompensated * alphaCompensated * alphaCompensated *
               (irData + alphaCompensated * taTr);
    if (sx < 0.0f) sx = 0.0f; // guard: cold pixels can push the radicand negative
    sx = std::sqrt(std::sqrt(sx)) * p.ksTo[1];

    float toC = std::sqrt(std::sqrt(irData / (alphaCompensated * (1.0f - p.ksTo[1] * 273.15f) + sx) +
                                  taTr)) -
                273.15f;

    int range;
    if (toC < p.ct[1])      range = 0;
    else if (toC < p.ct[2]) range = 1;
    else if (toC < p.ct[3]) range = 2;
    else                    range = 3;

    toC = std::sqrt(std::sqrt(irData /
                                (alphaCompensated * alphaCorrR[range] *
                                 (1.0f + p.ksTo[range] * (toC - p.ct[range]))) +
                                taTr)) -
          273.15f;

    to[pixelNumber] = toC;
  }
}

// --- defective-pixel correction (datasheet §9) -------------------------------

inline bool isBadPixel(uint16_t idx, const Params& p) {
  for (int i = 0; i < 5; ++i) {
    if (idx == p.brokenPixels[i] || idx == p.outlierPixels[i]) return true;
  }
  return false;
}

inline bool adjacentBadPixels(const Params& p) {
  auto adj = [](uint16_t a, uint16_t b) {
    const int dr = static_cast<int>(a >> 5) - static_cast<int>(b >> 5);
    if (dr > -2 && dr < 2) {
      const int dc = static_cast<int>((a & 0x1F)) - static_cast<int>(b & 0x1F);
      return dc > -2 && dc < 2;
    }
    return false;
  };
  for (int i = 0; i < p.brokenCount; ++i) {
    for (int j = i + 1; j < p.brokenCount; ++j)
      if (adj(p.brokenPixels[i], p.brokenPixels[j])) return true;
    for (int j = 0; j < p.outlierCount; ++j)
      if (adj(p.brokenPixels[i], p.outlierPixels[j])) return true;
  }
  for (int i = 0; i < p.outlierCount; ++i) {
    for (int j = i + 1; j < p.outlierCount; ++j)
      if (adj(p.outlierPixels[i], p.outlierPixels[j])) return true;
  }
  return false;
}

// Median of the four diagonal neighbours (reference "mode 1"), with edge cases.
inline void badPixelMedian(const uint16_t* pixels, float to[kPixels]) {
  for (int n = 0; pixels[n] != 0xFFFF; ++n) {
    const int idx = pixels[n];
    const int row = idx >> 5;
    const int col = idx & 0x1F;
    if (row == 0) {
      if (col == 0) to[idx] = to[33];
      else if (col == kCols - 1) to[idx] = to[62];
      else to[idx] = (to[idx + 31] + to[idx + 33]) / 2.0f;
    } else if (row == kRows - 1) {
      if (col == 0) to[idx] = to[idx - 31]; // only valid diagonal neighbour
      else if (col == kCols - 1) to[idx] = to[idx - 33];
      else to[idx] = (to[idx - 33] + to[idx - 31]) / 2.0f;
    } else if (col == 0) {
      to[idx] = (to[idx - 31] + to[idx + 33]) / 2.0f;
    } else if (col == kCols - 1) {
      to[idx] = (to[idx - 33] + to[idx + 31]) / 2.0f;
    } else {
      float ap[4] = {to[idx - 33], to[idx - 31], to[idx + 31], to[idx + 33]};
      for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 4; ++j)
          if (ap[j] < ap[i]) { float t = ap[i]; ap[i] = ap[j]; ap[j] = t; }
      to[idx] = (ap[1] + ap[2]) / 2.0f; // median of an even set == mean of middles
    }
  }
}

// Horizontal gradient extrapolation (reference "mode 0").
inline void badPixelGradient(const uint16_t* pixels, const Params& p, float to[kPixels]) {
  for (int n = 0; pixels[n] != 0xFFFF; ++n) {
    const int idx = pixels[n];
    const int col = idx & 0x1F;
    if (col == 0) {
      to[idx] = to[idx + 1];
    } else if (col == 1 || col == kCols - 2) {
      to[idx] = (to[idx - 1] + to[idx + 1]) / 2.0f;
    } else if (col == kCols - 1) {
      to[idx] = to[idx - 1];
    } else {
      if (!isBadPixel(static_cast<uint16_t>(idx - 2), p) && !isBadPixel(static_cast<uint16_t>(idx + 2), p)) {
        const float a0 = to[idx + 1] - to[idx + 2];
        const float a1 = to[idx - 1] - to[idx - 2];
        if (std::fabs(a0) > std::fabs(a1)) to[idx] = to[idx - 1] + a1;
        else                               to[idx] = to[idx + 1] + a0;
      } else {
        to[idx] = (to[idx - 1] + to[idx + 1]) / 2.0f;
      }
    }
  }
}

} // namespace fw::mlx
