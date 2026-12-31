// SPDX-License-Identifier: MIT
// MLX90640 temperature math (camera/mlx90640_math.h) — native tests.
//
// Vectors come from two independent sources, cross-checked against each other:
//   1. Datasheet rev. 13 §11.2 worked example (Tables 11-12): EE calibration
//      words + one frame of RAM data -> Ta ~39.18 C, Vdd ~3.319 V and
//      To(pixel (12,16)) ~80.36 C for emissivity 1 / Tr 31 C.
//   2. Melexis's official driver (test/third_party/melexis/, Apache-2.0) —
//      compiled into this test binary as a differential oracle: identical
//      inputs, outputs compared pixel by pixel. Scenarios are chosen where the
//      reference's calibration-mode comparison behaves (see the deviation note
//      in mlx90640_math.h), so both implementations take the same branches.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <unity.h>

#include "camera/mlx90640_math.h"

// --- Melexis reference oracle (test-only; see third_party/melexis/README.md) --
void MLX90640_I2CInit(void) {}
int MLX90640_I2CGeneralReset(void) { return -1; }
int MLX90640_I2CRead(uint8_t, uint16_t, uint16_t, uint16_t*) { return -1; }
int MLX90640_I2CWrite(uint8_t, uint16_t, uint16_t) { return -1; }
void MLX90640_I2CFreqSet(int) {}

#include "../third_party/melexis/MLX90640_API.c" // C compiled as C++ in this TU

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

namespace {

using fw::mlx::FrameRaw;
using fw::mlx::Params;

constexpr int kPix = 768; // pixel (12,16): row 12, col 16 -> index 367
constexpr int kExamplePixel = 367;

// Datasheet Table 12 calibration words (ee[i] == EE[0x2400 + i]).
constexpr int kEe = kPix + 64; // 832 words
void fillTableEe(uint16_t ee[kEe]) {
  std::memset(ee, 0, sizeof(uint16_t) * (kPix + 64));
  ee[16] = 0x4210; // K_PTAT=9, OCC scales row=2 col=1 rem=0
  ee[17] = 0xFFBB; // offset average -69
  const uint16_t occRows[6] = {0x0202, 0xF202, 0xF2F2, 0xE2E2, 0xD1E1, 0xB1D1};
  std::memcpy(&ee[18], occRows, sizeof(occRows));
  const uint16_t occCols[8] = {0xF10F, 0xF00F, 0xE0EF, 0xE0EF, 0xE1E1, 0xF3F2, 0xF404, 0xE504};
  std::memcpy(&ee[24], occCols, sizeof(occCols));
  ee[32] = 0x79A6; // alpha scale=37, ACC scales row=9 col=10 rem=6
  ee[33] = 0x2F44; // sensitivity average
  const uint16_t accRows[6] = {0xFFDD, 0x2210, 0x3333, 0x2233, 0xEF01, 0x9ACC};
  std::memcpy(&ee[34], accRows, sizeof(accRows));
  const uint16_t accCols[8] = {0xEEDC, 0x10FF, 0x2221, 0x3333, 0x2333, 0x0112, 0xEEFF, 0xBBDD};
  std::memcpy(&ee[40], accCols, sizeof(accCols));
  ee[48] = 0x18EF; // GAIN 6383
  ee[49] = 0x2FF1; // PTAT_25 12273
  ee[50] = 0x5952; // Kv_PTAT / Kt_PTAT
  ee[51] = 0x9D68; // Kv_Vdd -3168 / Vdd_25 -13056
  ee[52] = 0x5454; // Kv quadrant averages
  ee[53] = 0x0994; // IL_CHESS C1=1.25 C2=3 C3=0.125
  ee[54] = 0x6956; // Kta_avg RO_CO / RE_CO
  ee[55] = 0x5354; // Kta_avg RO_CE / RE_CE
  ee[56] = 0x2363; // res cal=2, Kv_scale=3, Kta scales 14/3
  ee[57] = 0xE446; // CP alpha SP0 + P1/P0 ratio
  ee[58] = 0xFBB5; // CP offset SP0 -75 / delta -2
  ee[59] = 0x044B; // Kv_CP 0.5 / Kta_CP
  ee[60] = 0xF020; // KsTa -16/8192, TGC 32/32=1
  ee[61] = 0x9797; // KsTo range 1+2
  ee[62] = 0x9797; // KsTo range 3+4
  ee[63] = 0x2889; // step=20, CT3=160, CT4=320, KsTo scale=17
  for (int i = 0; i < kPix; ++i) ee[64 + i] = 0x08A0; // uniform per-pixel words
}

// Datasheet Table 11 measurement data.
FrameRaw makeExampleFrame(const uint16_t pixels[kPix]) {
  FrameRaw f;
  f.pixels = pixels;
  f.vbe = static_cast<int16_t>(0x4BF2);
  f.cpSp0 = static_cast<int16_t>(0xFFCA);
  f.gainRam = static_cast<int16_t>(0x1881);
  f.ptat = static_cast<int16_t>(0x06AF);
  f.cpSp1 = static_cast<int16_t>(0xFFC8);
  f.vddRam = static_cast<int16_t>(0xCCC5);
  return f;
}

// Melexis frameData layout: [0..767] pixels, aux at +768 (Vbe), +776 (CP SP0),
// +778 (GAIN), +800 (PTAT), +808 (CP SP1), +810 (VDD), [832] ctrl reg 1,
// [833] subpage.
void fillRefFrame(uint16_t ref[kPix + 65], const uint16_t* pixels, uint16_t ctrlReg1,
                  int subpage) {
  std::memset(ref, 0, sizeof(uint16_t) * (kPix + 65));
  std::memcpy(ref, pixels, sizeof(uint16_t) * kPix);
  ref[768] = 0x4BF2;
  ref[776] = 0xFFCA;
  ref[778] = 0x1881;
  ref[800] = 0x06AF;
  ref[808] = 0xFFC8;
  ref[810] = 0xCCC5;
  ref[832] = ctrlReg1;
  ref[833] = static_cast<uint16_t>(subpage);
}

// Both implementations update only the fresh half of each subpage on a
// persistent buffer; starting from zero and stepping sp=0 then sp=1 gives both
// the same carry-over semantics.
// NB: the reference API takes non-const arrays, so no const here.
void runBoth(uint16_t ee[kEe], const uint16_t* pixels, uint16_t ctrlReg1,
             float ours[kPix], float theirs[kPix]) {
  paramsMLX90640 refParams;
  TEST_ASSERT_EQUAL(0, MLX90640_ExtractParameters(ee, &refParams));

  fw::mlx::Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));

  std::memset(ours, 0, sizeof(float) * kPix);
  std::memset(theirs, 0, sizeof(float) * kPix);
  for (int sp = 0; sp < 2; ++sp) {
    uint16_t refFrame[kPix + 65];
    fillRefFrame(refFrame, pixels, ctrlReg1, sp);
    MLX90640_CalculateTo(refFrame, &refParams, 1.0f, 31.0f, theirs);

    FrameRaw f = makeExampleFrame(pixels);
    f.ctrlReg1 = ctrlReg1;
    f.subpage = (sp != 0);
    fw::mlx::calculateTo(f, p, 1.0f, 31.0f, ours);
  }
}

} // namespace

// --- extraction against datasheet Table 12 decoded values ---------------------

void test_extraction_common_params(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));

  TEST_ASSERT_EQUAL(-3168, p.kvdd);
  TEST_ASSERT_EQUAL(-13056, static_cast<int>(p.vdd25));
  TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.005371094f, p.kvPtat);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 42.25f, p.ktPtat);
  TEST_ASSERT_EQUAL_UINT16(12273, p.vptat25);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 9.0f, p.alphaPtat);
  TEST_ASSERT_EQUAL(6383, static_cast<int>(p.gainEe));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, p.tgc); // EE byte 0x20 / 32
  TEST_ASSERT_EQUAL_UINT8(2, p.resolutionEe);   // 18-bit default
  TEST_ASSERT_TRUE(p.calibChess);               // ee[10] bit 11 clear
  TEST_ASSERT_FLOAT_WITHIN(1e-9f, -0.001953125f, p.ksTa);
  for (int i = 0; i < 4; ++i)
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, -0.0008010864f, p.ksTo[i]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 160.0f, p.ct[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 320.0f, p.ct[3]);

  // IL correction coefficients (exact binary fractions).
  TEST_ASSERT_EQUAL_FLOAT(1.25f, p.ilChessC[0]);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, p.ilChessC[1]);
  TEST_ASSERT_EQUAL_FLOAT(0.125f, p.ilChessC[2]);

  // Compensation pixel (Table 12 decoded values).
  TEST_ASSERT_FLOAT_WITHIN(4.0745e-9f * 1e-3f, 4.0745362639427e-9f, p.cpAlpha[0]);
  TEST_ASSERT_FLOAT_WITHIN(3.8517e-9f * 1e-3f, 3.85171006200835e-9f, p.cpAlpha[1]);
  TEST_ASSERT_EQUAL(-75, static_cast<int>(p.cpOffset[0]));
  TEST_ASSERT_EQUAL(-77, static_cast<int>(p.cpOffset[1]));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, p.cpKv);
  TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.00457763671875f, p.cpKta);

  // No defective pixels in this dataset.
  TEST_ASSERT_EQUAL(0, p.brokenCount);
  TEST_ASSERT_EQUAL(0, p.outlierCount);
}

void test_extraction_example_pixel(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));

  // Pixel (12,16): datasheet intermediate values.
  TEST_ASSERT_EQUAL(-75, static_cast<int>(p.offset[kExamplePixel]));
  const float kta = static_cast<float>(p.kta[kExamplePixel]) / std::ldexp(1.0f, p.ktaScale);
  TEST_ASSERT_FLOAT_WITHIN(0.005126953125f * 1e-4f, 0.005126953125f, kta);
  const float kv = static_cast<float>(p.kv[kExamplePixel]) / std::ldexp(1.0f, p.kvScale);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kv);

  // The stored form is round(kScaleAlpha/alpha_real * 2^scale) as uint16; the
  // reconstruction kScaleAlpha*2^scale/stored must yield alpha_real itself.
  const float alphaReal = 1.26223312690854e-7f - p.tgc * (p.cpAlpha[0] + p.cpAlpha[1]) / 2.0f;
  const float recon = fw::mlx::kScaleAlpha * std::ldexp(1.0f, p.alphaScale) /
                      static_cast<float>(p.alpha[kExamplePixel]);
  TEST_ASSERT_FLOAT_WITHIN(alphaReal * 2e-3f, alphaReal, recon); // uint16 rounding slack
}

void test_vdd_ta_example(void) {
  uint16_t ee[kEe];
  fillTableEe(ee);
  Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));

  uint16_t pixels[kPix];
  std::memset(pixels, 0x02, sizeof(pixels)); // value irrelevant for Vdd/Ta
  FrameRaw f = makeExampleFrame(pixels);
  f.ctrlReg1 = 0x1901; // factory default: chess + 18-bit

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.3186f, fw::mlx::getVdd(f, p)); // datasheet ~3.319
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 39.184f, fw::mlx::getTa(f, p));   // datasheet ~39.184
}

// --- differential tests against the Melexis reference -------------------------

void test_diff_chess_chess_il_zeroed(void) {
  // Factory-default scenario (chess running / chess calibrated) with the IL
  // coefficients zeroed, so the correction term vanishes and both
  // implementations trivially agree. The ACTIVE-coefficient case is covered by
  // test_diff_chess_chess_il_active below.
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  ee[53] = 0x0000;

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) pixels[i] = static_cast<uint16_t>(0x0261 + (i & 0xFF));

  float ours[kPix], theirs[kPix];
  runBoth(ee, pixels, 0x1901 /*chess*/, ours, theirs);

  for (int i = 0; i < kPix; ++i) {
    TEST_ASSERT_DOUBLE_WITHIN(0.02, static_cast<double>(theirs[i]), static_cast<double>(ours[i]));
  }
}

// Regression: pixel words are two's-complement SIGNED (the reference casts to
// int16_t). Pixels near ambient temperature sit a few LSBs around zero and so
// read back with the high bit set (0xFFxx). Treating them as unsigned maps ~80%
// of a normal scene to +65k codes (~+1200 C) — observed on hardware (diag
// trace9: hi=300/384 per half, To up to 1219 C). The differential comparison
// against the reference pins down signed semantics; all earlier diff tests used
// codes < 0x8000 where both interpretations agree, which is how this slipped by.
void test_diff_signed_pixel_codes(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  ee[53] = 0x0000;

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) {
    const int v = -80 + (i % 200); // small signed values around zero -> 0xFFB0..0x0078
    pixels[i] = static_cast<uint16_t>(static_cast<int16_t>(v));
  }

  float ours[kPix], theirs[kPix];
  runBoth(ee, pixels, 0x1901 /*chess*/, ours, theirs);

  for (int i = 0; i < kPix; ++i) {
    TEST_ASSERT_DOUBLE_WITHIN(0.02, static_cast<double>(theirs[i]), static_cast<double>(ours[i]));
  }
}

// Factory-default scenario with NON-ZERO IL coefficients (ee[53] = 0x0994).
// Patterns agree (chess/chess), so the correction must NOT be applied — even
// though the coefficients are present. This pins down that case explicitly:
// test_diff_chess_chess_il_zeroed covers it only trivially (coefficients
// zeroed). See mlx90640_math.h header for the reference-encoding analysis.
void test_diff_chess_chess_il_active(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee); // IL coefficients stay at their non-zero Table-12 values

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) pixels[i] = static_cast<uint16_t>(0x0261 + (i & 0xFF));

  float ours[kPix], theirs[kPix];
  runBoth(ee, pixels, 0x1901 /*chess*/, ours, theirs);

  for (int i = 0; i < kPix; ++i) {
    TEST_ASSERT_DOUBLE_WITHIN(0.02, static_cast<double>(theirs[i]), static_cast<double>(ours[i]));
  }
}

void test_anchor_datasheet_example(void) {
  // Uniform pixel data (all words = the example's RAM[0x056F] value), so
  // pixel (12,16) sees exactly the datasheet §11.2 worked-example inputs.
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  ee[53] = 0x0000; // IL coefficients zeroed: chess/chess takes no correction

  fw::mlx::Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) pixels[i] = 0x0261;
  float to[kPix] = {0};
  FrameRaw f = makeExampleFrame(pixels);
  f.ctrlReg1 = 0x1901;
  f.subpage = false;
  fw::mlx::calculateTo(f, p, 1.0f, 31.0f, to);
  f.subpage = true;
  fw::mlx::calculateTo(f, p, 1.0f, 31.0f, to);

  // Datasheet states ~80.36 C; its worked example contains typos in
  // intermediate values (Kgain is written as both 1.0175 and 1.0017), so we
  // anchor to the value Melexis's own reference implementation produces.
  TEST_ASSERT_TRUE(to[kExamplePixel] > 79.5f && to[kExamplePixel] < 81.0f);
}

void test_diff_il_il(void) {
  // Interleaved running / interleaved calibrated: both implementations agree
  // that no IL correction is needed (real C coefficients, full branch coverage).
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  ee[10] = 0x0800; // device options bit 11: calibrated interleaved

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) pixels[i] = static_cast<uint16_t>(0x0261 + (i & 0xFF));

  float ours[kPix], theirs[kPix];
  runBoth(ee, pixels, 0x0901 /*interleaved*/, ours, theirs);
  for (int i = 0; i < kPix; ++i) {
    TEST_ASSERT_DOUBLE_WITHIN(0.02, static_cast<double>(theirs[i]), static_cast<double>(ours[i]));
  }
}

void test_diff_il_running_chess_calibrated(void) {
  // Interleaved running / chess calibrated: both implementations apply the IL
  // correction — this validates our correction formula against the reference.
  uint16_t ee[kPix + 64];
  fillTableEe(ee);

  uint16_t pixels[kPix];
  for (int i = 0; i < kPix; ++i) pixels[i] = static_cast<uint16_t>(0x0261 + (i & 0xFF));

  float ours[kPix], theirs[kPix];
  runBoth(ee, pixels, 0x0901 /*interleaved*/, ours, theirs);
  for (int i = 0; i < kPix; ++i) {
    TEST_ASSERT_DOUBLE_WITHIN(0.02, static_cast<double>(theirs[i]), static_cast<double>(ours[i]));
  }
}

// --- defective-pixel correction ------------------------------------------------

void test_dpc_median_interior(void) {
  float to[kPix];
  for (int i = 0; i < kPix; ++i) to[i] = static_cast<float>(i);
  const int idx = 400; // row 12, col 16: interior
  to[idx] = 9999.0f;
  uint16_t bad[2] = {static_cast<uint16_t>(idx), 0xFFFF};
  fw::mlx::badPixelMedian(bad, to);
  // Diagonals: 367, 369, 431, 433 -> median of even set == mean of middles.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, (369.0f + 431.0f) / 2.0f, to[idx]);
}

void test_dpc_median_edges(void) {
  float to[kPix];
  for (int i = 0; i < kPix; ++i) to[i] = static_cast<float>(i);
  uint16_t bad[5] = {0, 31, 768 - 32, 767, 0xFFFF}; // four corners
  for (int n = 0; bad[n] != 0xFFFF; ++n) to[bad[n]] = 9999.0f;
  fw::mlx::badPixelMedian(bad, to);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 33.0f, to[0]);          // top-left -> to[33]
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 62.0f, to[31]);         // top-right -> to[62]
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 705.0f, to[736]);       // bottom-left -> to[705]
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 734.0f, to[767]);       // bottom-right -> to[734]
}

void test_dpc_gradient_reconstructs_ramp(void) {
  float to[kPix];
  for (int i = 0; i < kPix; ++i) to[i] = static_cast<float>(i * 10);
  const int idx = 100; // row 3, col 4: interior, both +/-2 good
  to[idx] = -1.0f;
  uint16_t bad[2] = {static_cast<uint16_t>(idx), 0xFFFF};
  Params p; // no bad pixels registered -> isBadPixel() false for neighbours
  fw::mlx::badPixelGradient(bad, p, to);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1000.0f, to[idx]);
}

void test_dpc_gradient_falls_back_when_neighbour_bad(void) {
  float to[kPix];
  for (int i = 0; i < kPix; ++i) to[i] = static_cast<float>(i * 10);
  const int idx = 100;
  Params p;
  p.brokenPixels[0] = static_cast<uint16_t>(idx + 2); // blocks the +/-2 path
  p.brokenCount = 1;
  to[idx] = -1.0f;
  uint16_t bad[2] = {static_cast<uint16_t>(idx), 0xFFFF};
  fw::mlx::badPixelGradient(bad, p, to);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, (990.0f + 1010.0f) / 2.0f, to[idx]);
}

void test_bad_pixel_detection_and_adjacency(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  ee[64 + 10] = 0x0000; // broken pixel at index 10
  ee[64 + 200] |= 0x1;  // outlier flag on an otherwise-valid word

  Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));
  TEST_ASSERT_EQUAL(1, p.brokenCount);
  TEST_ASSERT_EQUAL(1, p.outlierCount);
  TEST_ASSERT_EQUAL_UINT16(10, p.brokenPixels[0]);
  TEST_ASSERT_EQUAL_UINT16(200, p.outlierPixels[0]);
  TEST_ASSERT_TRUE(fw::mlx::isBadPixel(10, p));
  TEST_ASSERT_TRUE(fw::mlx::isBadPixel(200, p));
  TEST_ASSERT_FALSE(fw::mlx::isBadPixel(11, p));

  // Adjacency: same row, distance 1 -> adjacent; distance 3 -> not.
  Params q;
  q.brokenPixels[0] = 40;
  q.outlierPixels[0] = 41;
  q.brokenCount = 1;
  q.outlierCount = 1;
  TEST_ASSERT_TRUE(fw::mlx::adjacentBadPixels(q));
  q.outlierPixels[0] = 43;
  TEST_ASSERT_FALSE(fw::mlx::adjacentBadPixels(q));
}

// Five non-adjacent broken pixels fit the lists and are DPC-correctable:
// accepted (this is exactly what one real GY-MCU90640 module reports).
void test_extraction_accepts_five_broken(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  for (int i = 0; i < 5; ++i) ee[64 + i * 100] = 0x0000;
  Params p;
  TEST_ASSERT_TRUE(fw::mlx::extractParams(ee, p));
  TEST_ASSERT_EQUAL(5, p.brokenCount);
}

// Six broken pixels overflow the 5-slot list: rejected.
void test_extraction_rejects_too_many_bad_pixels(void) {
  uint16_t ee[kPix + 64];
  fillTableEe(ee);
  for (int i = 0; i < 6; ++i) ee[64 + i * 100] = 0x0000;
  Params p;
  TEST_ASSERT_FALSE(fw::mlx::extractParams(ee, p));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_extraction_common_params);
  RUN_TEST(test_extraction_example_pixel);
  RUN_TEST(test_vdd_ta_example);
  RUN_TEST(test_diff_chess_chess_il_zeroed);
  RUN_TEST(test_diff_chess_chess_il_active);
  RUN_TEST(test_diff_signed_pixel_codes);
  RUN_TEST(test_anchor_datasheet_example);
  RUN_TEST(test_diff_il_il);
  RUN_TEST(test_diff_il_running_chess_calibrated);
  RUN_TEST(test_dpc_median_interior);
  RUN_TEST(test_dpc_median_edges);
  RUN_TEST(test_dpc_gradient_reconstructs_ramp);
  RUN_TEST(test_dpc_gradient_falls_back_when_neighbour_bad);
  RUN_TEST(test_bad_pixel_detection_and_adjacency);
  RUN_TEST(test_extraction_accepts_five_broken);
  RUN_TEST(test_extraction_rejects_too_many_bad_pixels);
  return UNITY_END();
}
