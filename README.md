# FireWatch

ESP32-served thermal camera monitor: streams live thermal video from a
[Waveshare thermal camera module](https://www.waveshare.com/wiki/Thermal-Camera-Module)
to a self-hosted browser UI, exposes a JSON snapshot API, and fires webhooks
when temperatures cross configurable thresholds — with hysteresis, so it never
spams. Built to watch things that shouldn't get hot (GPU power connectors,
anybody?) and remotely shut them down before they catch fire.

- **Live view**: raw thermal frames over WebSocket (no JPEG — the array is
  80×62, raw binary is ~250 KB/s and the browser does the colorizing),
  rendered to canvas with selectable palettes and 0/90/180/270° rotation.
  Dropped frames are a design feature: latest-wins, realtimeness first.
- **Interactive analysis** (all in the browser, sensor-space so it survives
  rotation): hover for the temperature under the cursor, click to pin
  persistent markers with live temperature labels, drag to draw a rule ROI
  straight into the rule form.
- **API**: async, non-blocking. `GET /api/snapshot` for the last-read data,
  rules CRUD, status, history, webhook event log.
- **Rules**: threshold + hysteresis band + dwell + cooldown, ROI in normalized
  coordinates, evaluated at a configurable cadence.
- **Webhooks**: per-rule URL, HTTP method, optional payload template,
  optional headers — all configurable from the UI, with a test button.
- **Sensor filtering controls**: temporal / rolling-average / median filters
  are exposed in the UI (enable + strength/frame-count/kernel), NVS-persisted
  and applied live — no reboot. MI48 uses its hardware filter registers;
  the MLX90640 has none, so the same controls drive on-device software
  smoothing (EMA temporal stages + spatial median) with identical semantics.
- **Pluggable camera backends**: ships the Waveshare module (Meridian MI48xx,
  80×62 LWIR, up to 25 fps) and the Melexis MLX90640 (32×24 LWIR, I²C,
  ~16 fps composited); one backend per build env, selected at compile time —
  the pipeline, UI, and rule engine never learn which sensor is attached.
- **Vanilla JS UI**, served from the device. No build step, no framework.

## Hardware

| Part | Notes |
|---|---|
| ESP32 dev board (ESP32-WROOM-32) | any board exposing the GPIOs below |
| Waveshare Thermal Camera Module (44°) | 80×62 LWIR, SPI/I²C, up to 25 fps (`esp32dev` build) |
| GY-MCU90640 breakout (Melexis MLX90640) | 32×24 LWIR, I²C only; PS pin tied low so the on-board MCU stays out of the bus (`esp32dev_mlx` build) |
| 10 kΩ resistor | pull-up on `nRESET` (keeps camera out of reset while ESP32 boots) |
| 2× 4.7 kΩ resistors | I²C pull-ups, if your camera HAT lacks them |
| Tactile button | factory reset / WiFi re-provisioning (GPIO13 → GND, internal pull-up — no external parts needed) |
| USB-serial adapter | if your board has no native USB |

### Wiring

Strapping pins (GPIO0/2/5/12/15), flash pins (GPIO6–11), and UART0 (GPIO1/3)
are deliberately untouched — see [DESIGN.md §2.3](DESIGN.md) for the verified
boot-safety analysis.

| Camera module | ESP32 GPIO | | Camera module | ESP32 GPIO |
|---|---|---|---|---|
| CLK  | GPIO18 | | D_READY | GPIO34 |
| MISO | GPIO19 | | nRESET | GPIO25 (+10 k pull-up to 3V3) |
| MOSI | GPIO23 | | SDA | GPIO32 (+4.7 k pull-up) |
| SS   | GPIO21 | | SCL | GPIO33 (+4.7 k pull-up) |
| VCC  | 3V3 | | GND | GND |

**MLX90640 (GY-MCU90640 breakout)**: I²C only — SDA → GPIO32, SCL →
GPIO33 (same bus pins as the MI48), VCC/GND; no SPI lines. The PS pin must
be tied low so the breakout's on-board MCU does not share the bus.

WiFi credentials are never hardcoded, and the device never changes network
mode on its own. First boot opens an open access point `firewatch-xxxx` —
some OSes pop the setup page automatically (Android/iOS captive-portal
prompts are OS- and version-specific; recent Android may just say "no
internet"), so the reliable path is to browse `http://192.168.4.1` or
`firewatch.local`.
After a router change, hold the GPIO13 button for 3 s to re-provision
(10 s = full factory reset).

Status LED: **solid on** = connected and working; **angry 5 Hz blink** =
WiFi connection error (retrying; re-provision with the button); **slow
0.5 Hz blink** = self-hosted AP mode — which is also a first-class mode
for portable, router-free streaming; **alarm doublet** (flash-flash every
1.6 s) = a rule is in ALARM — it outranks every network pattern. The web UI
mirrors rule alarms with a matching global banner in the top bar (visible on
every page). See [DESIGN.md §8.1–8.2](DESIGN.md).

## Quickstart

```bash
# build & flash (PlatformIO)
pio run -t upload          # firmware
pio run -t uploadfs        # web UI assets → LittleFS

# first boot: join the "firewatch-xxxx" AP — the setup page pops up
# (or browse http://192.168.4.1) and enter your WiFi credentials

# open the monitor
# → http://firewatch.local  (mDNS; the name carries the MAC suffix)
#   or the board's IP from the serial log (pio device monitor -b 115200)
```

> Gotcha: plain `pio run` does **not** rebuild the LittleFS image when
> `data/` changes — use `pio run -t buildfs` / `-t uploadfs` (or wipe `.pio`
> and rebuild). See [DESIGN.md §12](DESIGN.md).

Firmware updates over the network (A/B slots — the device writes the idle
slot, verifies it, flips the boot target and reboots; a crash-looping update
rolls itself back after 3 boots):

```bash
curl -X POST -H "Content-Type: application/octet-stream" \
     --data-binary @.pio/build/esp32dev/firmware.bin \
     http://<device>/api/ota
```

> Gotcha: after an OTA, re-flashing over USB must erase the otadata region
> (`esptool erase_region 0xE000 0x2000`) as well, or the bootloader keeps
> booting the OTA slot and the fresh flash looks dead. See
> [DESIGN.md §12](DESIGN.md).

```bash
# unit tests (host-side, no hardware needed): rule engine state machine,
# CRC-16/CCITT-FALSE, webhook template rendering, filter-register packing,
# plus the ThermalBackend contract (exercised against the dummy backend).
# Requires a host C/C++ compiler on PATH — see docs/native-test-setup.md
# for the Windows options (MinGW-w64, or zero-install clang shims).
pio test -e native

# develop/debug the whole stack with no sensor attached: synthetic camera
# backend (32×24 @ ~8.7 fps) selected at compile time
pio run -e esp32dev_dummy

# MLX90640 build (GY-MCU90640 breakout on I²C, SDA→GPIO32 / SCL→GPIO33,
# PS tied low): same pipeline/UI/rules, different driver + frame size
pio run -e esp32dev_mlx

# OTA-enabled build: the only env that compiles in POST /api/ota and the
# A/B boot guard — off by default, because on an untrusted LAN the OTA
# endpoint is the largest attack surface (see DESIGN.md §10 M3)
pio run -e esp32dev_ota
```

## Documentation

- [DESIGN.md](DESIGN.md) — full design: architecture, wire protocol (with
  circular-counter overflow rules), rule engine, webhooks, hardware/strapping
  analysis, API reference, bring-up findings.
- `docs/pinout-review.md` — GPIO/strapping pin selection worksheet.

## Roadmap (v1.1+)

- **More sensor backends**: MLX90642 (32×32 LWIR) — the MLX90640 is done;
  the 90642 shares its protocol family and should slot into the same driver
  shape without touching the pipeline or UI.
- Rate-of-rise (°C/s) metric — often the stronger early-warning signal for
  failing connectors than absolute temperature.
- Webhook HMAC signing and multi-destination fan-out per rule.
- Frame recording to SD (80×62 @ 25 fps ≈ 250 KB/s — feasible).
- HTTPS-first deployment (deferred: heap headroom), CI (build + UI lint).

Shipped in **v0.2.0** (since v0.1.0): A/B OTA updates with app-level
rollback (`POST /api/ota`, now a compile-time build option — `esp32dev_ota`
env), captive-portal DNS for AP-mode setup, synthetic dummy camera backend
(`esp32dev_dummy` env), host-side unit tests (`pio test -e native`, 39
cases), explicit three-way WiFi password semantics, hardened credential
handling (secrets never hit the serial log), status-LED alarm doublet and a
global alarm banner in the web UI.

Full rationale and design notes: [DESIGN.md §10](DESIGN.md).

## Attribution

This project was implemented by an AI agent running on the LM Studio Bionic
harness — models **Qwen4 35B A3B** and **Qwen3.8 27B** — from initial design
through firmware, web UI, and hardware bring-up (wiring verification, flashing,
serial-log debugging against real hardware, directed by the project owner).

## License

MIT — see [LICENSE](LICENSE). Source files carry SPDX identifiers.