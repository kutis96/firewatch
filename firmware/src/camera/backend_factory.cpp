// SPDX-License-Identifier: MIT
// FireWatch — compile-time camera backend selection (DESIGN.md §10 M2).
//
// Select one backend per build via build_flags in platformio.ini:
//   -D FW_BACKEND_MI48=1     (default) Waveshare MI48xx SPI module
//   -D FW_BACKEND_DUMMY=1             synthetic driver-level backend
//   -D FW_BACKEND_MLX90640=1          Melexis MLX90640 I2C sensor (32x24)
//
// The selection is a link-time constant: the unused backend's translation
// unit is excluded with build_src_filter (see [env:esp32dev_dummy]), so each
// build carries exactly one driver.

#include "camera/backend_i.h"

#if !defined(FW_BACKEND_MI48) && !defined(FW_BACKEND_DUMMY) && !defined(FW_BACKEND_MLX90640)
#define FW_BACKEND_MI48 1 // default backend when nothing is selected
#endif

#if defined(FW_BACKEND_MI48) && FW_BACKEND_MI48
#if (defined(FW_BACKEND_DUMMY) && FW_BACKEND_DUMMY) || (defined(FW_BACKEND_MLX90640) && FW_BACKEND_MLX90640)
#error "Pick exactly one backend: FW_BACKEND_MI48, FW_BACKEND_DUMMY or FW_BACKEND_MLX90640"
#endif
#include "camera/mi48.h"
ThermalBackend* createBackend() { return new MI48(); }
#elif defined(FW_BACKEND_DUMMY) && FW_BACKEND_DUMMY
#include "camera/dummy.h"
ThermalBackend* createBackend() { return new Dummy(); }
#elif defined(FW_BACKEND_MLX90640) && FW_BACKEND_MLX90640
#include "camera/mlx90640.h"
ThermalBackend* createBackend() { return new MLX90640(); }
#else
#error "No camera backend selected (define FW_BACKEND_MI48, FW_BACKEND_DUMMY or FW_BACKEND_MLX90640)"
#endif
