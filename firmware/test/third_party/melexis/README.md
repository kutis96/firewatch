# Melexis MLX90640 reference driver — TEST-ONLY oracle

Vendored from <https://github.com/melexis/mlx90640-library> (Apache License 2.0,
© Melexis N.V.). See the license headers in each file.

**This code is never linked into the firmware.** It exists solely as a
differential-testing oracle for `src/camera/mlx90640_math.h`:
`test/test_mlx90640_math/` compiles `MLX90640_API.c` into the native test
binary and compares its `CalculateTo` output against our implementation on
identical inputs (scenarios chosen where their known-quirky calibration-mode
comparison behaves — see the deviation note at the top of `mlx90640_math.h`).

The I²C functions it references are stubbed in the test translation unit; only
the pure-math entry points (`MLX90640_ExtractParameters`,
`MLX90640_CalculateTo`) are exercised.
