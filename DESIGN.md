# FireWatch — Design Document

Status: v1 implemented and verified on hardware (ESP32-WROOM-32 + MI48 80×62) · 2026-12-19
License: MIT (see [LICENSE](LICENSE))

FireWatch is an ESP32-based thermal camera monitor. The device serves its own web
UI, REST API, and live video stream; it watches thermal frames against
configurable rules with hysteresis, and fires webhooks when thresholds are
crossed. The primary use case is unattended monitoring of equipment that may
overheat — e.g. GPU server power connectors — and triggering remote shutdown
via webhook before damage occurs.

---

## 1. Overview

### 1.1 Goals (v1)

- Stream live thermal video from a Waveshare thermal camera module to a
  self-hosted browser UI at the sensor's maximum frame rate, with frame drops
  handled gracefully (realtimeness over completeness).
- Expose an async, non-blocking REST API for the latest snapshot (stats and
  optional full frame data).
- Configurable thermal rules (threshold + hysteresis + dwell + cooldown) that
  fire webhooks (URL, HTTP method, optional payload template — all editable
  from the UI) on alarm and optional resolve events.
- A pluggable camera backend abstraction so future sensors (MLX90640/42, …)
  can be added without touching the pipeline, UI, or rule engine.
- Run entirely on-device: the ESP32 hosts web server, API, WebSocket stream,
  RTOS tasks, and storage. No external server required.

### 1.2 Non-goals (v1)

- MLX90642 backend (the MLX90640 is done, §3.5; the 90642 shares its
  protocol family and should slot into the same driver shape).
- Frame recording to SD/flash (history is a RAM ring buffer only).
- Multi-camera aggregation, cloud services, TLS everywhere, OTA updates
  (all roadmap material).
- Rate-of-rise (`°C/s`) metric — designed for, implemented in v1.1.

### 1.3 Core invariants

1. **Canonical temperature representation**: `uint16`, units of **0.1 K**
   (i.e. raw = Kelvin × 10). Every stage converts sensor-specific units into
   this canonical form exactly once, at the backend boundary. Everything
   downstream — rule evaluation, wire payload, JSON API — uses canonical
   values. Display units (°C default, K, °F) are a pure presentation concern,
   applied client-side.
2. **All wire sequence fields are circular counters** (§4.3). Never compared
   with `>`/`<`; only by unsigned difference.
3. **No request handler ever touches the camera.** All async paths communicate
   through the latest-frame slot and queues.
4. **The UI never hardcodes sensor geometry or scaling.** Width/height travel
   in every frame header; scaling is pre-baked into the canonical form by the
   backend.

---

## 2. Hardware

### 2.1 Thermal sensor: Waveshare Thermal Camera Module (44°)

The "44° variant" (standard-FOV version) is a long-wave IR microbolometer /
thermopile hybrid module. Facts verified against the
[Waveshare wiki](https://www.waveshare.com/wiki/Thermal-Camera-Module) and
its demo package (`Thermal_Camera_Hat.zip`, driver `senxor/mi48.py` — the
sensor is a **Meridian Innovation MI48xx**, "SenXor"):

| Property | Value |
|---|---|
| Array | 80 (H) × 62 (V) pixels |
| Spectral range | 8–14 µm (LWIR) |
| FOV (44° variant) | 55°(D) × 44°(H) × 35°(V); wide-angle variant is 143°/90°/66° |
| Frame rate | up to 25 FPS (register-controlled divisor) |
| NETD | 150 mK RMS @ 1 Hz refresh |
| Target range | −20 °C … 400 °C, accuracy ±2 °C |
| Shutter | shutterless, continuous streaming |
| Control | I²C (default addr 0x40, optional 0x41 via 0 R resistor) |
| Data out | SPI slave, mode 0, MSB-first, 16-bit words; `D_READY` strobe; `nRESET` |
| Power | 3.3 V or 5 V, ~20 mA @ 5 V |
| Size | 45 × 22 mm |

**Data format.** SPI emits `uint16` words where `T_K = raw / 10` — i.e.
raw is *Kelvin × 10*, exactly our canonical form (§1.3). **Verified on
hardware (2026-12-19):** the Waveshare module emits an **80-word frame
header** per frame when header mode is on: words 0–7 are the public fields
(`FRCNT, SXVDD, SXTA, TIME×2, MAXV, MINV, CRC`), words 8–79 are reserved
padding (mostly zero). All 80 must be clocked out per frame — `D_READY`
stays high until a full 5040-word frame has been read and deasserts after,
so short reads desynchronize the stream. The header CRC is
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflect, xorout 0) over
the pixel payload only — with one quirk verified against a captured frame:
each 16-bit word is fed to the CRC engine in **little-endian byte order**
(lo, hi), even though SPI transmits MSB-first. The driver auto-detects
header presence (I²C `EVK_TEST` register / `MODE` `NO_HEADER` bit) and
validates via the frame counter (monotonic +1 per frame) and CRC.

**Relevant MI48 registers** (from the demo driver): `SENXOR_POWERUP`,
`FRAME_MODE` (0xB1, continuous stream), `FRAME_RATE` (0xB4 — a *divisor*:
actual fps ≈ 25.5 / divisor), `STATUS` (0xB6, incl. `READOUT_TOO_SLOW`,
`DATA_READY`, `CAPTURE_ERROR`, `SXIF_ERROR`, `BOOTING_UP` flags),
`SENS_FACTOR` (0xC2), `EMISSIVITY` (0xCA), `OFFSET_CORR` (0xCB),
filter controls (0xD0–0xD3).

**Bring-up results** (verified on real hardware, 2026-12-19):
- SPI clock: 20 MHz works over bench jumper wires; `mi48_spi_hz` remains a
  runtime knob for noisier wiring.
- Pixel raster: row-major 80×62 confirmed (CRC validates the full payload;
  scene MAX/MIN in the header match pixel range).
- Header: present on this module (`EVK_TEST`=0xFF), always 80 words — see
  data format above. I²C works with external 4.7 k pull-ups.
- `D_READY`: one pulse per captured frame (~25.4 Hz at divisor 1); stays
  high until the full frame is clocked out, then deasserts. No pull-down
  needed (module drives it push-pull).
- Module firmware: 3.2.13 (`FW_VERSION_1` nibble-packed major.minor,
  `FW_VERSION_2` build). `STATUS.DATA_READY` polling available as an
  alternative gate (`mi48_ready_poll`).

### 2.2 MCU: ESP32-WROOM-32

Dual-core Xtensa LX6 @ 240 MHz, 520 KB SRAM, **no PSRAM** (that's the WROVER
variant). The WROOM-32 datasheet is stamped NRND (successor: WROOM-32-E);
not a blocker. Memory budget without PSRAM:

- Frame buffers: 2 × 9,920 B (double buffer) + stats — trivial.
- WS broadcast + HTTP server + TLS (if enabled): fits comfortably; keep
  WebSocket send windows small and drop for slow clients by design.

### 2.3 Strapping pins and boot safety (verified against primary sources)

Sources: [ESP32 Series Datasheet v5.3](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf)
§3 "Boot Configurations" (Tables 3-1…3-4);
[ESP32-WROOM-32 Datasheet v3.8](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf)
Tables 2–3;
[ESP32 TRM v5.9](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf)
ch. 6 (IO MUX / GPIO matrix).

There are **five strapping GPIOs**: GPIO0, GPIO2, GPIO5, GPIO12 (MTDI),
GPIO15 (MTDO). Reset defaults come from internal weak pulls:

| Pin | Default | Controls | Footgun |
|---|---|---|---|
| GPIO0 | pull-up → 1 | Boot mode: `GPIO0=1` → SPI boot; `GPIO0=0 ∧ GPIO2=0` → UART/SDIO download boot | Anything external pulling it low at reset forces download mode |
| GPIO2 | pull-down → 0 | Same boot-mode pair | Benign if left alone |
| GPIO12 (MTDI) | pull-down → 0 | VDD_SDIO internal LDO voltage: high at boot = 1.8 V rail | Never let anything drive it high during sampling |
| GPIO15 (MTDO) | pull-up → 1 | U0TXD boot-log printing (low = disabled) + SDIO-slave edge timing with GPIO5 | Low disables console at boot |
| GPIO5 | pull-up → 1 | SDIO-slave timing only | Harmless; avoided anyway |

Sampling happens in a **t_H ≥ 1 ms hold window after EN rises** — i.e. while
the camera module's rail is also coming up. **Cardinal wiring rule: no camera
signal touches a strapping pin.** Then boot behavior is fully determined by
the board and immune to whatever the camera does at power-on.

Other verified constraints:

- **GPIO6–GPIO11**: wired to the in-module SPI flash on WROOM-32 — off-limits.
- **GPIO1/GPIO3**: UART0 — boot log + flashing. Keep on the USB-serial path.
- **GPIO34–GPIO39**: input-only; no output driver, no internal pulls (TRM
  ch. 6). The TRM interrupt-status register map (`GPIO_STATUS1`,
  `GPIO_PINn_INT_ENA/_TYPE`) covers the 32–39 range, so edge interrupts on
  these pins should work; the capture task still gets a polling fallback
  (25 Hz polling is free).
- **GPIO4 discrepancy**: the TRM's `GPIO_STRAP_REG` description lists six
  bits (`MTDI, GPIO0, GPIO2, GPIO4, MTDO, GPIO5`), while both datasheets
  consistently say five strapping pins and never list GPIO4. Could not reach
  the errata sheet to resolve. **We simply don't use GPIO4** — zero-cost
  insurance given the pin surplus.

### 2.4 Wiring table (ESP32-WROOM-32 dev board ↔ Waveshare module)

Every camera signal lands on a pin that is not strapping, not flash-connected,
not UART0:

| Waveshare module pin | Direction (ESP32 view) | GPIO | Notes |
|---|---|---|---|
| VCC (3.3 V/5 V) | power | dev board **3V3** | ~20 mA; keeps all logic at 3.3 V — no level shifting |
| GND | — | GND | common ground |
| CLK | out | **GPIO18** | clean; also VSPI SCK default |
| MISO | in (camera drives) | **GPIO19** | clean; VSPI MISO default |
| MOSI | out (drive low) | **GPIO23** | connect anyway — don't float a CMOS input |
| SS (CS) | out | **GPIO21** | clean (the "natural" CS, GPIO5, is strapping — avoided) |
| D_READY | in | **GPIO34** | input-only: can't be misconfigured as output; camera drives it, so no pull needed. Optional 100 k pull-down if ESP32 may run without camera powered |
| nRESET | out | **GPIO25** | ESP32 GPIOs are Hi-Z at power-on → **external 10 k pull-up to 3V3** keeps the module out of reset during ESP32 boot; firmware pulses low deliberately at init |
| SDA | bidirectional | **GPIO32** | add **4.7 k pull-ups to 3V3** unless the HAT has them (wiki mentions none; ESP32 internal ~45 k pulls are weak for 400 kHz) |
| SCL | bidirectional | **GPIO33** | ditto; module I²C addr defaults to 0x40 |
| *(user button)* | in | **GPIO13** | factory-reset / re-provision button to GND; internal pull-up, no external parts (§8.1) |

Deliberately untouched: GPIO0/2/5/12/15 (strapping), 6–11 (flash), 1/3
(UART0), 4 (TRM discrepancy), 35–39 (spare input-only, available for future
add-ons such as fan tach or door switches).

EN/CHIP_PU must never float (dev boards provide a pull-up + button).

---

## 3. Firmware architecture

### 3.1 Toolchain

- PlatformIO, `platform = espressif32`, `board = esp32dev`,
  `framework = arduino` (arduino-esp32 core; FreeRTOS underneath, so the task
  model in §3.2 maps 1:1 onto FreeRTOS tasks).
- External dependencies (PlatformIO registry, version-pinned in
  platformio.ini): `esp32async/ESPAsyncWebServer` (REST + WebSocket) and
  `bblanchon/ArduinoJson`. Everything else — `Preferences` (NVS), SPI/Wire,
  LittleFS, mDNS, SNTP, HTTPClient — ships with the arduino-esp32 core.
- Source files carry `// SPDX-License-Identifier: MIT` headers.

### 3.2 Task model

```
 D_READY (GPIO ISR) ──► camera_capture_task          [core 1, high prio]
 I²C (cfg)      ◄──      · SPI master burst-reads frame
                          · header auto-detect, CRC check
                          · frame counter, stats
                                │
                                ▼  double buffer + generation counter
                          ┌─────────────────────────────┐
                          │ FrameHub (latest-frame slot)│
                          └───┬──────────┬─────────┬────┘
                              ▼          ▼         ▼
                     ws_broadcaster   snapshot   rule_engine_task
                     (drops for slow   _store     (timer-driven,
                      clients)          (stats +   configurable
                                        history     cadence)
                                        ring)          │ alarm/resolve
                                                      ▼
                                              webhook_queue (bounded)
                                                      ▼
                                              webhook_worker_task
                                              (retry/backoff, never blocks)
      esp_http_server tasks (REST + WS accept) run independently;
      no request path ever touches the camera or blocks a producer.
```

- **camera_capture_task**: waits on a GPIO ISR notification (edge on D_READY),
  with a polling fallback timer. Reads the full frame via SPI burst, validates
  (header FRCNT monotonicity, CRC-16/CCITT-FALSE when present), computes
  ROI-relevant stats, publishes to FrameHub. Supervises the sensor: CRC-error
  storms, D_READY stalls, and `READOUT_TOO_SLOW`/`CAPTURE_ERROR` status flags
  trigger a graceful re-init sequence before considering a full reboot.
- **FrameHub**: double-buffered latest-frame slot with a generation counter
  (seqlock-style). Writers publish by swapping the active buffer and bumping
  the generation; readers retry on torn reads. Allocation-free, no mutex
  contention in the hot path. "Latest wins" is the backpressure policy: slow
  consumers simply see fewer frames.
- **ws_broadcaster_task**: sends envelope+payload to all connected WS
  clients; per-client send failures drop that client's frame (never blocks
  others). Optional server-side fps cap independent of sensor rate.
- **snapshot_store**: latest frame + metadata; history ring buffer (per rule
  evaluation tick: max/mean of full frame) powering the UI sparkline and
  `GET /api/history`.
- **rule_engine_task**: evaluates rules at the configured cadence (§5.3).
- **webhook_worker_task**: bounded queue, retry with exponential backoff,
  per-rule last-error tracking, event log ring buffer.
- Task WDT enabled on all blocking tasks; reset cause logged to the event log.

### 3.3 Camera backend abstraction

Device-agnostic by construction; the canonical form (§1.3) is the contract. As built
(`camera/backend_i.h`):

```cpp
struct CameraCaps {                 // sensor geometry + source style
  const char* name; uint16_t width, height; float max_fps; bool push_source;
};
struct FilterCfg {                  // generic filtering request (§3.4)
  bool temporal_enable; uint16_t temporal_strength;
  bool rollavg_enable; uint8_t rollavg_frames;
  bool median_enable;  uint8_t median_kernel;
};
struct BackendCfg { float fps_target, emissivity, offset_corr_c; /* + sensor-specific knobs */ };

class ThermalBackend {
  virtual bool begin(const BackendCfg& cfg) = 0;   // non-blocking after return
  virtual bool setFps(float fps) = 0;              // best effort; report actual
  virtual bool setFilters(const FilterCfg& f);     // default: no-op (unsupported)
  virtual bool setEmissivity(float e);             // live apply, default: unsupported
  virtual bool setOffsetC(float c);                // live apply, default: unsupported
  virtual bool setTuning(const BackendCfg& cfg);   // sensor-specific knobs, default: unsupported
  virtual bool readFrame(uint16_t* out, uint32_t timeout_ms) = 0; // canonical K×10
  virtual float actualFps() const;
  virtual uint32_t sourceEdges() const;            // D_READY ISR count (bring-up aid)
  virtual const CameraCaps& caps() const = 0;
};
ThermalBackend* createBackend();    // registry / factory
```

- A registry + factory selects the backend (v1: compile-time per build env,
  `FW_BACKEND_MI48` / `FW_BACKEND_MLX90640` / `FW_BACKEND_DUMMY`; NVS
  selection is roadmap).
- **Scaling is pre-baked inside each backend**: MI48 raw is already K×10; the
  MLX90640 backend applies its object-temperature formula and normalizes to
  the same canonical `uint16` K×10. The pipeline, rule engine, wire protocol,
  and UI never learn which sensor is attached.
- Two acquisition styles are supported: PUSH (MI48: D_READY interrupt → SPI
  burst) and POLLED (MLX90640: I²C data-ready polling; capture task runs on a
  timer). FrameHub and everything downstream are identical for both.
- `GET /api/cameras` exposes caps; the UI sizes its canvas from them.

### 3.4 MI48 backend specifics

- I²C init sequence mirroring the Waveshare/pysenxor demo: power-up,
  continuous frame mode (`FRAME_MODE`), frame-rate divisor register,
  emissivity/offset per config.
- SPI master, mode 0; read frames as a byte stream and combine MSB-first
  `uint16` pairs in software (portable across core transfer widths; the
  module's word framing is a master-side convention).
- Header auto-detect + CRC validation per §2.1; `flags.crc_error` on the wire
  reflects it.
- Frame rate: `set_fps(f)` maps to divisor `round(25.5 / f)`; actual fps is
  reported back via `/api/status`.
- Error states (`READOUT_TOO_SLOW`, `CAPTURE_ERROR`, `SXIF_ERROR`,
  `BOOTING_UP`) feed the capture task's recovery state machine.
- Sensor filtering is exposed through the generic backend interface
  (`FilterCfg` in `backend_i.h`; `setFilters()` is a best-effort virtual):
  temporal filter enable + 16-bit strength, rolling-average enable + frame
  count N, median enable + kernel size. MI48 maps this onto `FILTER_CONTROL`
  (0xD0), `FILTER_SETTING_1` (0xD1–0xD2, LSB-first) and `FILTER_SETTING_2`
  (0xD3). The datasheet requires the `TEMPORAL_INIT` bit to be raised
  whenever a new temporal strength is written (the module auto-clears it
  after ~40 ms of filter re-initialisation). Settings are NVS-persisted and
  applied live from the UI (PUT /api/config, no reboot).

### 3.5 MLX90640 backend specifics

- I²C-polled driver (`camera/mlx90640.cpp`) on top of pure, host-tested
  calibration math (`camera/mlx90640_math.h`, differential-tested against the
  vendored Melexis reference under `test/third_party/melexis/`).
- Continuous measurement (TV) mode: one subpage lands in RAM every 1/RR s;
  a composited full frame refreshes at RR/2. The readout must fit inside ONE
  subpage period, so the refresh rate is capped at 32 Hz subpage (~16 fps
  full-frame) by I²C bus timing — `setFps()` targets the full-frame rate and
  programs ~2× it.
- Pixel codes are two's-complement **signed** 16-bit values (reference casts
  `int16_t`); ambient pixels sit a few LSBs around zero. Reading them
  unsigned maps most of a normal scene to +65k codes (~+1200 °C) — regression
  tested.
- Ta refreshes at half the subpage rate: the math core updates only the fresh
  pixel half on a persistent buffer and carries the other over (same scheme as
  Melexis's GetImage/CalculateTo pair).
- DPC: EE-flagged bad pixels plus per-frame out-of-spec outliers are median-
  corrected; systemic garbage (>32 outliers) discards the frame. Toggleable
  live (`mlx_dpc_enabled`).
- **Filtering is implemented in software** (the sensor has no built-in
  filters): `camera/mlx90640_filter.h` maps the same `FilterCfg` contract onto
  on-device processing — temporal strength → per-pixel EMA with
  α = exp(−strength/300), anchored so tens ≈ mild, hundreds ≈ strong (a
  MI48-like feel; an earlier /4096 anchor left the low end effectively raw);
  rolling average N → EMA with α = 2/(N+1) (the standard exponential
  approximation of an N-frame moving average, chosen so memory stays flat
  regardless of N); both active → the cascade's dominant time constant is its
  slower stage (α_eq = min — i.e. the stronger stage masks the weaker one).
  Median enable + kernel → spatial median with clamp-to-edge neighbourhoods.
  One persistent state buffer per pixel (768 px), seeded from unfiltered data
  on boot/filter change; applied after DPC so dead pixels never feed the
  filter state.
- Tuning knobs (`BackendCfg`, NVS-persisted, live-applied via `setTuning()`):
  read pattern (auto = calibration default / chess / interleaved — ctrl1 bit
  12), DPC on/off, Tr offset vs ambient (reflected-temperature model term,
  Melexis example: Ta − 8 °C). Emissivity and whole-frame offset apply from
  the next frame via `setEmissivity()` / `setOffsetC()`.
- Bring-up diagnostics: bus scan, device-ID words, double-read calibration
  dump comparison (bus integrity), torn-frame guard on decoded Ta/Vdd,
  per-event raw/decoded logging — all behind `FW_LOG_LEVEL`.

---

## 4. Data model and wire protocol

### 4.1 Canonical temperature representation

`uint16`, units of 0.1 K (Kelvin × 10). Range 0…6553.5 K covers −273.15 °C
and far beyond the sensor's target range. Thresholds entered by users are
converted to canonical form **once, at save time**; all comparisons happen in
canonical form. Display units (°C default / K / °F) are applied client-side
only. JSON carries canonical integers; wall-clock time appears in JSON as
epoch (number) — JSON numbers have no 16-bit squeeze, so unbounded values
live there, never in the binary header.

### 4.2 Frame envelope (WS binary, little-endian, no padding)

| Offset | Type | Field | Notes |
|---|---|---|---|
| 0 | u16 | `magic` = 0x4657 ("WF") | |
| 2 | u16 | `proto_version` = 1 | format versioning; bump on any change |
| 4 | u16 | `width` | travels with every frame |
| 6 | u16 | `height` | travels with every frame |
| 8 | u16 | `frame_index` | **circular** (§4.3) |
| 10 | u32 | `timestamp_ms` | device uptime since boot, **circular** |
| 14 | u16 | `max_raw` | canonical stats over full frame |
| 16 | u16 | `min_raw` | |
| 18 | u16 | `mean_raw` | |
| 20 | u8 | `flags` | bit0: sensor header CRC error; bits1–7 reserved |
| 21 | u8 | reserved (0) | |
| 22 | u16 | reserved (0) | header rounds to 24 B |
| 24 | u16 × (width·height) | payload, raw canonical counts | row-major |

No `scale`/`offset` fields: scaling is pre-baked into the canonical form by
the backend (§1.3), so the protocol fixes it — 100 mK per count, zero offset.
`proto_version` exists for future changes. Header overhead: 24 B/frame ≈
600 B/s at 25 fps — negligible against the 9,920 B payload.

No payload CRC in v1 (short internal wiring; stats allow sanity checks);
the sensor's own header CRC is surfaced via `flags`.

### 4.3 Circular counter rules (protocol invariant)

1. All wire sequence/timestamp fields are unsigned modular counters.
2. "A newer than B" ⇔ `diff = (A − B) mod 2^N` lies in `(0, 2^(N−1))`.
   Never use `>`/`<` on these values.
3. C: `uint16_t diff = (uint16_t)(curr - prev);` — wraps for free.
4. JS: `const diff = (curr - prev) & 0xFFFF;` (u16) / `(curr - prev) >>> 0`
   (u32).
5. Gap accounting: `diff − 1` frames dropped between consecutive received
   frames; `diff == 0` = duplicate.
6. `diff ≥ 2^(N−1)` is the **discontinuity** signal (half-range stall or
   device reboot): UI resets drop accounting and confirms via `/api/status`
   (uptime, total frames — unbounded JSON numbers).

Chosen widths: `frame_index` u16 (wraps ~43.7 min at 25 fps; half-range
ambiguity window ~21.8 min — in practice only a reboot exceeds it, which is
exactly what we want flagged). `timestamp_ms` u32 uptime (wraps ~49.7 days),
same rules. The UI uses the circular uptime purely for stream timing and its
own `performance.now()` for user-facing time; the two bases never mix.

### 4.4 WebSocket

- `GET /ws/live` → binary frames per §4.2, broadcast to all clients.
- Latest-wins per client: a slow client's pending frame is replaced, never
  queued unboundedly.
- Optional server-side throttle (config) independent of sensor fps.
- Auth (when enabled): token via `?token=` query param or
  `Sec-WebSocket-Protocol` (browsers cannot set WS headers).

### 4.5 REST API

| Endpoint | Method | Purpose |
|---|---|---|
| `/api/snapshot` | GET | latest frame stats + meta; `?full=1` appends the full canonical matrix; `?grid=WxH` downsampled matrix |
| `/api/status` | GET | uptime, heap, WiFi RSSI, fps target/actual, frames rx/dropped, CRC errors, rule states, reset cause |
| `/api/history` | GET | ring-buffer history (metric, limit) for sparklines |
| `/api/rules` | GET/POST | list rules (GET), or fetch one with `?id=`; create via POST |
| `/api/rules?id=…` | PUT/DELETE | replace / remove a rule |
| `/api/rules/test?id=…` | POST | fire a synthetic test event to the rule's webhook |
| `/api/config` | GET/PUT | fps, check cadence, emissivity/offset, sensor `filters` block (applied live), hostname, token, WiFi |
| `/api/cameras` | GET | active backend caps (drives UI canvas sizing) |
| `/api/events` | GET | webhook event log ring buffer |
| `/api/ota` | POST | A/B firmware upload: POST the raw `firmware.bin`; the device writes the idle slot, verifies, flips the boot target and reboots (§10 M3) |
| `/` | GET | UI (LittleFS) |

All `/api/*` and WS require `Authorization: Bearer <token>` when a token is
configured (default: none, LAN-first — see §8).

> Note: ESPAsyncWebServer v3 has no `:id` wildcard routes (URI matching is
> exact/prefix/regex only), so rule identity travels as a query parameter.

---

## 5. Rule engine

### 5.1 Rule model (NVS-persisted, JSON)

```jsonc
{
  "id": "gpu-connector",          // stable slug, used in URLs
  "name": "GPU connector max temp",
  "enabled": true,
  "metric": "max",                 // v1: "max" | "mean" over ROI; "rise" in v1.1
  "roi": { "x": 0, "y": 0, "w": 1, "h": 1 },   // normalized 0..1 → resolution-independent
  "threshold_hi": 85.0,            // °C as entered by user; stored canonical at save time
  "threshold_lo": 80.0,            // hysteresis low bound (default band: 5 K)
  "dwell_ms": 500,                 // must exceed hi for this long before firing
  "cooldown_ms": 60000,            // min interval between repeated ALARM firings
  "fire_on_resolve": true,         // send RESOLVE webhook when dropping ≤ lo
  "webhook": {
    "url": "http://host/api/shutdown",
    "method": "POST",              // v1: GET|POST|PUT|PATCH (core HTTPClient has no DELETE/HEAD)
    "body_template": "{\"temp\": {{value}} ...}",  // optional; empty = default schema
    "headers": { "Authorization": "Bearer …" }      // optional
  }
}
```

ROI in **normalized coordinates** so rules survive backend/sensor swaps and
any resolution change.

### 5.2 State machine (per rule)

```
        temp ≥ threshold_hi sustained dwell_ms
NORMAL ───────────────────────────────────────► ALARM
   ▲                                             │ fire webhook(s),
   │        temp ≤ threshold_lo                    │ start cooldown
   └───────────────────────────────────────────────┘
        (fire RESOLVE webhook if fire_on_resolve)
```

- **Hysteresis**: two thresholds (Schmitt pattern) — no flapping at the edge.
- **Dwell**: filters single-frame glitches.
- **Cooldown**: bounds repeated ALARM notifications while hot.
- **Resolve**: optional all-clear notification (lets a shutdown controller
  know when it is safe to power back on).

### 5.3 Evaluation cadence

Global config: `check_interval_ms` (default 500) and/or
`check_every_frames` (default 0 = timer-only). Whichever is configured wins;
both may be set (earlier trigger fires). The evaluator reads a consistent
snapshot of the current frame + ROI statistics — it never blocks the capture
path. ROI max/mean over ≤ 4,960 pixels is trivial compute.

### 5.4 Persistence and validation

Rules stored as a JSON blob in NVS (namespace `rules`), validated on load
(and on every API write): sane threshold ordering (lo < hi), dwell/cooldown
bounds, URL scheme http/https, template placeholder syntax. Corrupt NVS →
fall back to defaults and log.

---

## 6. Webhooks

### 6.1 Configurable from the UI

Per rule: **URL, HTTP method, optional body payload template, optional
headers** — all edited in the rule editor UI, plus a "Test" button that fires
a synthetic `test` event. Multiple rules → multiple destinations; per-rule
single destination in v1 (fan-out is a roadmap item).

### 6.2 Body templates

A template is text with `{{placeholder}}` substitution (default body when
none is given: the standard JSON schema below). Placeholders:

| Placeholder | Meaning |
|---|---|
| `{{device_id}}` | stable device id (default: MAC-derived, configurable) |
| `{{rule_id}}`, `{{rule_name}}` | rule identity |
| `{{event}}` | `alarm` \| `resolve` \| `test` |
| `{{state}}`, `{{prev_state}}` | NORMAL/ALARM transition context |
| `{{metric}}`, `{{value}}` | metric name and observed canonical value (rendered in the configured display unit for human-facing templates; raw canonical in the default schema) |
| `{{threshold_hi}}`, `{{threshold_lo}}` | rule thresholds |
| `{{max}}`, `{{min}}`, `{{mean}}` | full-frame canonical stats |
| `{{frame_index}}`, `{{ts_uptime_ms}}`, `{{ts_epoch_s}}` | frame/wall-clock context |
| `{{roi}}` | normalized ROI as entered |

GET requests send no body (embed query parameters in the URL itself).
Unknown placeholders render empty.

### 6.3 Delivery

- Bounded global queue (depth 8, drop-oldest with overflow counter exposed in
  `/api/status`).
- Retry with exponential backoff (default 3 attempts: 1 s, 5 s, 30 s),
  connect/read timeouts (5 s / 10 s).
- `https://` supported via esp-tls (heap cost noted; HTTP recommended on LAN).
- Every attempt (success and failure) appends to the in-RAM event log ring
  (64 entries), exposed via `/api/events` and shown in the UI.

---

## 7. Web UI (vanilla JS, no build step)

Served from LittleFS at `/`. Single page of vanilla JS (`data/app.js`), no
frameworks, no build step:

- **Live view**: WS binary → `Uint16Array` view over the frame → palette LUT
  (256 entries × RGB; ironbow default, plus jet/grayscale) → offscreen canvas
  at sensor resolution (dims read from the frame header) → nearest-neighbor
  `drawImage` upscale. Auto range (per frame) or fixed range. **Rotation
  0/90/180/270° and mirroring** are display-only (sensor placement in the
  real world); the canvas axes swap for 90/270 and the blit transform
  matches the hit-test mapping exactly, so overlays and drawn ROIs stay
  glued to sensor pixels under any rotation/mirror combination.
- **Pointer interaction** (all stored/handled in sensor space, so it survives
  rotation changes and sensor swaps):
  - hover tooltip: temperature (current display unit) + sensor pixel coords;
  - click to add / click again to remove **persistent markers** (localStorage),
    each drawn as a crosshair with a live temperature label;
  - **drag to draw a rule ROI**: on mouse-up the rule form's ROI fields
    (new-rule or edit-in-progress) are filled in — no guess-and-verify loop.
- **Stats panel**: max/min/mean, received fps, drop counter (circular-counter
  math per §4.3).
- **Rules editor**: form per §5.1 incl. webhook URL/method/body/headers and
  Test button.
- **Config panel**: fps, check cadence, emissivity/offset, sensor filtering
  controls (§3.4), MLX90640 tuning — read pattern / DPC / Tr offset (§3.5,
  shown only when that backend is running), hostname, LED, auth token, WiFi
  provisioning.
- **Event log**: recent webhook firings with state.
- Everything degrades gracefully: a backgrounded tab simply stops consuming;
  latest-wins handles it server-side.

---

## 8. Configuration, network, security

- **Config store**: NVS via `Preferences`; namespaces: `fw` (system),
  `fwifi` (WiFi credentials — deliberately *not* `"wifi"`, which is the
  Arduino core's own persistent-store namespace), `rules` (JSON). Every key is
  self-healed against the current schema at load (missing/oversized → default,
  logged); corrupt config → factory defaults + logged warning.
- **WiFi**: never hardcoded; explicitly provisioned per §8.1. Network mode
  (STA vs. self-hosted AP) is a user-selected, persistent state; status
  indicated per §8.2.
- **Time**: SNTP when WiFi is up; wall-clock timestamps in JSON/webhooks;
  uptime circular counter is the stream-time base.
- **Auth**: optional bearer token for `/api/*` and WS (default: none —
  LAN-first). Threat model note: an unauthenticated LAN client can read
  snapshots and (via rules) trigger shutdown webhooks; keep the device on a
  trusted segment or set a token. Webhook HMAC signing is roadmap (v1.1).
- **Partitions**: custom `partitions.csv` — single factory app + LittleFS
  storage. OTA is roadmap.

### 8.1 WiFi provisioning and network modes

Credentials are never hardcoded in firmware, and **the device never changes
network mode on its own** — every transition is a deliberate act (button,
UI, or API). Power can drop on the router and the device alike, and the
ESP32 may wake faster than the AP; an automatic "no AP → portal" rule would
misfire on every cold boot and mask genuine misconfiguration. All paths
converge on NVS:

1. **First boot / no credentials → AP mode.** The device opens an open
   SoftAP `firewatch-<mac-suffix>` (2.4 GHz only — the classic ESP32 has no
   5 GHz radio). A minimal DNS responder (`net/captive_dns.cpp`, AP mode
   only) answers **every** query on UDP/53 with the gateway IP, and the OS
   connectivity probes (Android `/generate_204`, Apple `/hotspot-detect.html`,
   MS `/connecttest.txt`) deliberately **fail** (redirect to `/`) so the
   network reads as *captive* rather than *validated*. Whether the OS actually
   pops a prompt is client-side policy and varies by OS version/OEM — recent
   Android often probes over HTTPS, where a TLS failure to us merely reads as
   "connected, no internet" with no prompt — so the manual path is the
   guaranteed fallback: `http://192.168.4.1`, or `firewatch.local` via mDNS
   (advertised on both interfaces). The setup form collects SSID +
   password (free text, so hidden networks work) and attempts association
   with a timeout, reporting success/failure live before the device reboots
   into STA mode. Password semantics are three-way and explicit: a typed
   password is stored and used; an empty password with the already-stored
   SSID means "keep the stored credential"; an explicit open-network flag
   (UI checkbox → `"open": true` in the API) forces a passwordless join.
   `GET /api/config` exposes `wifi.pass_set` so the UI can render the
   stored-credential state.
2. **Association failure in STA mode never changes mode.** The device keeps
   retrying with exponential backoff and blinks angry (§8.2) until
   explicitly re-provisioned. Re-provisioning is a physical act:
   - **GPIO13 button, hold ≥ 3 s → WiFi reset**: clears stored credentials,
     switches to AP mode. Rules and other settings survive — the "reuse after
     network change" path.
   - **GPIO13 button, hold ≥ 10 s → full factory reset**: wipes all NVS
     namespaces → defaults, AP mode (fresh deployment / hand-over).
   - Software equivalents (token-protected when auth is enabled):
     `PUT /api/config` accepts new WiFi credentials with apply-with-revert
     (on failure the old credentials are restored and the error reported),
     and `POST /api/config/factory-reset` mirrors the 10 s action.
3. **AP mode is a first-class, persistent operating mode**, not merely a
   provisioning artifact: for portable deployments with no router around, the
   device streams video and serves the full UI to anyone joined to its own
   AP. The STA↔AP toggle lives in the UI's config page and the API; the
   toggle preserves credentials. Note the practical SoftAP client limit — the
   ESP32 comfortably serves a handful of heavy streaming clients.

The GPIO13 button is a regular GPIO (not strapping, not flash, not UART0;
internal pull-up, button to GND, zero external parts; software debounce via
GPIO ISR + `esp_timer` hold measurement) and is the guaranteed recovery path
even if the auth token is forgotten or the network is unreachable. (The
board's onboard BOOT/GPIO0 button remains available as forced download mode
for recovery flashing — holding it at power-on intentionally enters UART
download boot per §2.3.)

The AP network is open by design — proximity is the authorization for
provisioning, and portable use implies a direct physical tether. The API
bearer token still guards `/api/*` and WS when configured, in any mode.

### 8.2 Status LED

Most ESP32 dev boards carry a user LED on GPIO2. The LED driver takes a
configurable GPIO and polarity (`led_gpio`, default 2; `led_active_low`);
patterns are generated non-blocking from `esp_timer`:

| Pattern | Meaning |
|---|---|
| Solid on | STA mode: associated, IP obtained, working normally |
| Angry 5 Hz blink (100 ms on/off) | STA mode: connection error — association or IP failure; retrying with backoff until explicitly re-provisioned (3 s button hold) |
| Slow 0.5 Hz blink (1 s on/off) | AP mode: self-hosted network (first-boot setup, or portable operation) |
| Alarm doublet (two 100 ms flashes every 1.6 s) | One or more rules in ALARM state — outranks every network pattern, so a fire warning is never hidden behind a "working normally" LED |

The web UI mirrors the same semantics: a global alarm banner lives in the
sticky header (visible on every page) and pulses on the same 1.6 s cadence;
it is driven by the per-rule live `state` field from `GET /api/rules`
(polled every 3 s), and clicking it jumps to the events log.

GPIO2 is a strapping pin, but is safe for post-boot LED use: strapping is
latched only at reset — when the pin is Hi-Z with the board's own pulls —
and GPIO2 accepts "any value" for SPI boot (§2.3). If a board's LED hangs
off another pin or is inverted, both are configurable.

---

## 9. Repository layout

```
firewatch/
├── LICENSE              # MIT
├── README.md            # overview, wiring, quickstart
├── DESIGN.md            # this document
├── .gitignore
├── firmware/            # PlatformIO project (arduino framework)
│   ├── platformio.ini
│   ├── partitions.csv
│   ├── src/
│   │   ├── fw.h         # pin map + shared constants (strapping analysis)
│   │   ├── main.cpp     # boot + task map
│   │   ├── camera/      # backend_i.h (interface), mi48.{h,cpp}
│   │   ├── core/        # framehub, history, rules, webhooks
│   │   ├── net/         # wifi_manager, device_ui (LED + button)
│   │   ├── web/         # ESPAsyncWebServer front end + REST handlers
│   │   └── config/      # NVS schema, defaults, validation
│   └── data/            # web UI assets (LittleFS image)
└── docs/                # supplementary docs (bring-up notes, etc.)
```

---

## 10. Roadmap (v1.1+)

Milestones below are agreed (user-confirmed 2026-12); order is deliberate —
each one is independently shippable.

- **M1 — Native unit tests + logic extraction.** `env:native`
  (platform=native, Unity via `pio test -e native`), tests in `test/`.
  Heavy logic lives in Arduino-free headers (`core/rule_logic.h`,
  `core/crc16.h`, `core/template.h`, `camera/mi48_filter.h`) so it compiles
  and runs on the host; the Arduino code stays a thin shell. Coverage targets:
  rule state machine (hysteresis/dwell/cooldown), CRC-16/CCITT-FALSE (checked
  against the datasheet check value 0x29B1), webhook body-template rendering,
  filter control-byte packing, ROI clamping.
- **M2 — Backend selection + dummy backend + envs. DONE (2026-12).**
  Compile-time selection in `camera/backend_factory.cpp`
  (`FW_BACKEND_MI48` default | `FW_BACKEND_DUMMY`); envs `esp32dev` (default),
  `esp32dev_dummy`, later `esp32dev_mlx90640`. The dummy backend is a purely
  synthetic *driver-level* implementation of the same interface as MI48
  (32×24 @ ~8.7 fps — deliberately unlike the 80×62 @ 25.5 MI48, so any
  resolution/fps assumption in the pipeline shows up immediately): ambient
  gradient + drifting Gaussian hotspot + cool blob + deterministic LCG noise,
  canonical K×10. Scene synthesis (`fw::dummyScene`) is a pure function of the
  frame counter, so `test/test_dummy_backend` doubles as the executable
  contract test for `ThermalBackend` — a future MLX90640 backend is validated
  by reusing that suite.
- **M3 — OTA, A/B. DONE (2026-12).** Two app slots + otadata
  (`partitions.csv`: ota_0/ota_1, 0x1B0000 each); `POST /api/ota` writes the
  idle slot behind the bearer token, verifies and flips the boot target;
  app-level rollback (`main.cpp` otaBootGuard) after 3 unconfirmed boots,
  verified on hardware with a crash-looping build. Re-flashing via USB after
  an OTA needs an otadata erase (§12).
  **Build option:** the OTA endpoint and boot guard compile in only with
  `FW_ENABLE_OTA=1` (env `esp32dev_ota`); default envs exclude them (the
  route answers 501). On an untrusted LAN the OTA endpoint is the largest
  attack surface, so it is opt-in per build; the A/B partition layout is
  kept in every env so images stay USB-interchangeable.
- **M4 — Captive portal. DONE (2026-12).** AP-mode-only DNS responder
  (`net/captive_dns.cpp` + pure `net/dns_packet.h`, host-tested) answers all
  queries with 192.168.4.1; the connectivity probes deliberately fail so
  phones/OSes pop the setup page without knowing the IP.
- **M5 — HTTPS/wss — deferred** to a hardware revision with more headroom
  (~40–60 KB heap vs ~70 KB free on the current build; user decision 2026-12).
  Webhook HMAC signing is the better value-per-KB interim step.
- **M6 — CI.** GitHub Actions: build all envs + `pio test -e native`.

Later (no order committed):

- MLX90642 backend (the 90640 already exercises the POLLED source path, §3.5).
- Rate-of-rise metric (`°C/s`) — likely the stronger early-warning signal for
  connector failures.
- Webhook HMAC signing; multi-destination fan-out per rule.
- Frame recording to SD (80×62 @ 25 fps ≈ 250 KB/s — feasible).
- Multi-camera aggregation on a host server (the WS/JSON protocol is designed
  to be forwarded as-is).

---

## 11. References

- Waveshare wiki: https://www.waveshare.com/wiki/Thermal-Camera-Module
- Waveshare demo package: https://files.waveshare.com/wiki/Thermal_Camera_Module/Thermal_Camera_Hat.zip
  (pysenxor / MI48 driver — protocol source of truth for the bring-up)
- ESP32 Series Datasheet v5.3: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf
- ESP32-WROOM-32 Datasheet v3.8: https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf
- ESP32 TRM v5.9: https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf
- ESPAsyncWebServer (ESP32Async fork): https://github.com/ESP32Async/ESPAsyncWebServer
- ArduinoJson: https://arduinojson.org/
- MI48x3 Datasheet v3.1.3: https://files.waveshare.com/wiki/Thermal-Camera-HAT/MI48x3--Datasheet--v3.1.3..pdf

---

## 12. Bring-up findings (verified against source / hardware)

Traps hit during v1 bring-up, recorded so future sensor/backend work doesn't
rediscover them:

1. **`Preferences::put*` return semantics are inverted** from intuition: the
   Arduino core returns `strlen(value)` (or 1) on *success* and `0` on
   *failure*. An `== 0` check therefore treats every successful write as a
   failure. Write unconditionally and verify via `isKey()` after the fact.
2. **NVS is type-strict per key.** Writing a rule with `putString` and reading
   it with `getBytes` fails silently (type mismatch → default). Keep write and
   read accessors symmetric.
3. **WiFi power save throttles the WebSocket stream** to ~3 fps in STA mode.
   `WiFi.setSleep(false)` on both STA connect paths restores full rate.
4. **`WiFi.macAddress()` returns all zeroes before the first connection**
   (known core bug). Use `Network.macAddress()` (base MAC) for a stable
   device identity at boot.
5. **`pio run` alone does not rebuild the LittleFS image** when `data/`
   changes. Use `pio run -t buildfs` / `-t uploadfs` (or wipe `.pio` and
   rebuild).
6. **MI48 frame format**: when the header is present it is always 80 words
   (8 documented + 72 reserved); every word must be clocked out per frame or
   D_READY never deasserts. Temperatures are natively Kelvin×10 — i.e. already
   the canonical form (§4.1); the backend does no conversion for this sensor.
7. **ESPAsyncWebServer v3 has no URI wildcards** (`:id`); rule identity
   travels as a query parameter (§4.5).
8. **Strapping-pin discipline pays off**: keeping GPIO0/2/5/12/15, GPIO6–11
   and UART0 clear of camera signals (§2.3/§2.4) meant zero boot-mode surprises.
9. **`Update.errorString()` returns `const char*`**, not `String` — no
   `.c_str()` on it (compile error otherwise).
10. **esptool v5 does not combine `erase_region` and `write_flash`** in one
    invocation; run them as two commands. After any OTA, re-flashing via USB
    must erase the otadata region (`0xE000`, `0x2000`) as well, or the
    bootloader keeps booting the OTA slot and the fresh flash looks dead.
11. **Host-side tests catch byte-level bugs before hardware does**: the DNS
    response builder's capacity check was wrong (bounded by the query length
    instead of the buffer capacity) — `test/test_dns_packet` pinned it in
    seconds. Keep pure protocol logic in Arduino-free headers (§3.3 pattern).
12. **OTA rollback is app-level, not bootloader-level**: Arduino builds ship
    without `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, so `main.cpp` counts
    unconfirmed boots in NVS and flips the boot partition after 3 (§10 M3).
    Verified on hardware with a deliberately crash-looping build.