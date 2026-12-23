// SPDX-License-Identifier: MIT
// FireWatch — compile-time camera backend selection (DESIGN.md §10 M2).
//
// Select one backend per build via build_flags in platformio.ini:
//   -D FW_BACKEND_MI48=1   (default) Waveshare MI48xx SPI module
//   -D FW_BACKEND_DUMMY=1            synthetic driver-level backend
//
// The selection is a link-time constant: the unused backend's translation
// unit is excluded with build_src_filter (see [env:esp32dev_dummy]), so the
// dummy build carries zero MI48 driver code and vice versa.

#include "camera/backend_i.h"

#if !defined(FW_BACKEND_MI48) && !defined(FW_BACKEND_DUMMY)
#define FW_BACKEND_MI48 1 // default backend when nothing is selected
#endif

#if defined(FW_BACKEND_MI48) && FW_BACKEND_MI48
#if defined(FW_BACKEND_DUMMY) && FW_BACKEND_DUMMY
#error "Pick exactly one backend: FW_BACKEND_MI48 or FW_BACKEND_DUMMY"
#endif
#include "camera/mi48.h"
ThermalBackend* createBackend() { return new MI48(); }
#elif defined(FW_BACKEND_DUMMY) && FW_BACKEND_DUMMY
#include "camera/dummy.h"
ThermalBackend* createBackend() { return new Dummy(); }
#else
#error "No camera backend selected (define FW_BACKEND_MI48 or FW_BACKEND_DUMMY)"
#endif