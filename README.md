# FireWatch

ESP32-served thermal camera monitor: streams live thermal video from a
[Waveshare thermal camera module](https://www.waveshare.com/wiki/Thermal-Camera-Module)
to a self-hosted browser UI, exposes a JSON snapshot API, and fires webhooks
when temperatures cross configurable thresholds — with hysteresis, so it never
spams. Built to watch things that shouldn't get hot (GPU power connectors,
anybody?) and remotely shut them down before they catch fire.

- **Live view**: raw thermal frames over WebSocket (no JPEG — the array is
  80×62, raw binary is ~250 KB/s and the browser does the colorizing),
  rendered to canvas with selectable palettes. Dropped frames are a design
  feature: latest-wins, realtimeness first.
- **API**: async, non-blocking. `GET /api/snapshot` for the last-read data,
  rules CRUD, status, history.
- **Rules**: threshold + hysteresis band + dwell + cooldown, ROI in normalized
  coordinates, evaluated at a configurable cadence.
- **Webhooks**: per-rule URL, HTTP method, optional payload template,
  optional headers — all configurable from the UI, with a test button.
- **Pluggable camera backends**: v1 ships the Waveshare module (Meridian
  MI48xx, 80×62 LWIR, up to 25 fps); the backend interface accommodates
  MLX90640/42-style sensors later without touching the pipeline or UI.
- **Vanilla JS UI**, served from the device. No build step, no framework.

## Hardware

| Part | Notes |
|---|---|
| ESP32 dev board (ESP32-WROOM-32) | any board exposing the GPIOs below |
| Waveshare Thermal Camera Module (44°) | 80×62 LWIR, SPI/I²C, up to 25 fps |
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

WiFi credentials are never hardcoded, and the device never changes network
mode on its own. First boot opens an open access point `firewatch-xxxx` —
the setup page pops up on your phone (or browse `http://192.168.4.1`).
After a router change, hold the GPIO13 button for 3 s to re-provision
(10 s = full factory reset).

Status LED: **solid on** = connected and working; **angry 5 Hz blink** =
WiFi connection error (retrying; re-provision with the button); **slow
0.5 Hz blink** = self-hosted AP mode — which is also a first-class mode
for portable, router-free streaming. See
[DESIGN.md §8.1–8.2](DESIGN.md).

## Quickstart

```bash
# build & flash (PlatformIO)
pio run -t upload
pio run -t uploadfs        # web UI assets → LittleFS

# first boot: join the "firewatch-xxxx" AP — the setup page pops up
# (or browse http://192.168.4.1) and enter your WiFi credentials

# open the monitor
# → http://firewatch.local  (or the board's IP from the serial log)
```

## Documentation

- [DESIGN.md](DESIGN.md) — full design: architecture, wire protocol (with
  circular-counter overflow rules), rule engine, webhooks, hardware/strapping
  analysis, API reference.
- `docs/` — bring-up notes and supplementary material.

## License

MIT — see [LICENSE](LICENSE). Source files carry SPDX identifiers.