# Pinout review — verified against primary sources

Status: reviewed 2026-12-19 · verdict: **pinout is boot-safe and module-compatible;
three documentation-level findings below (F1–F3), none functional.**

Every claim below was checked against the primary documents themselves (downloaded,
not recalled):

| Source | Version | Used for |
|---|---|---|
| [ESP32 Series Datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf) | v5.3 | strapping-pin set + reset defaults (§3, Tables 3-1…3-5), boot-mode table (3-3), input-only pins + pull strength (Appendix A notes 2, 8), IO_MUX reset-state columns |
| [ESP32-WROOM-32 Datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf) | v3.8 | module pin definitions (Table 2), flash-pin footnote, NRND stamp |
| [ESP32 TRM](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf) | v5.9 | `GPIO_STRAP_REG` bit list, `GPIO_STATUS1_REG` (GPIO 32–39 interrupts), ch. 6 IO MUX |
| [Waveshare wiki: Thermal Camera Module](https://www.waveshare.com/wiki/Thermal-Camera-Module) | live | module pinout table, SPI mode/width rules, D_READY semantics, I²C address option, power |
| [MI48x3 Datasheet](https://files.waveshare.com/wiki/Thermal_Camera_Module/MI48x3--Datasheet--v3.1.3..pdf) | v3.1.3 | sensor pin table, SPI/I²C timing tables, frame format, reset/power-up timing |
| [Thermal Camera HAT schematic](https://files.waveshare.com/wiki/Thermal_Camera_Module/Thermal_Camera_HAT_Sch.pdf) | live | onboard terminations (R1, ADDR jumper, K1), power path |
| firmware (`src/fw.h`, `src/camera/mi48.cpp`, `src/net/device_ui.cpp`) | HEAD | pin directions, SPI/I²C setup, reset pulse, LED/button |

## 1. ESP32 bootstrap requirements (the part that can brick a boot)

Datasheet §3 / Table 3-1 lists exactly **five** strapping GPIOs with these reset
defaults (all confirmed verbatim): GPIO0 pull-up→1, GPIO2 pull-down→0,
MTDI (GPIO12) pull-down→0, MTDO (GPIO15) pull-up→1, GPIO5 pull-up→1.
Sampling happens in the t_H ≥ 1 ms hold window after CHIP_PU rises (Table 3-2),
i.e. exactly while the camera module's rail is ramping — hence DESIGN.md's
cardinal rule "no camera signal touches a strapping pin" is the correct invariant,
and the wiring honours it: **none of the five strapping pins carries a camera
signal.** GPIO2 is the single strapping pin touched at all (status LED, default,
configurable via `led_gpio`), and that is provably safe:

- Table 3-3: SPI boot requires GPIO0=1, **GPIO2 = "any value"** — so whatever the
  LED wiring does to GPIO2 after the latch cannot affect boot mode.
- Datasheet §3: strapping latches sample at reset and "the pins are freed up to be
  used as regular IO pins after reset" — so GPIO2 as an output is fine post-boot.
- The only residual effect is cosmetic: on boards where the LED is wired
  active-low, GPIO2's internal pull-down holds it low during the boot window, so
  the LED glows until firmware takes over. Not a boot-mode risk.

Pins that **output at startup** (and are therefore unusable as general inputs):
GPIO1 (U0TXD — the ROM prints the boot log on it) and GPIO6–11 (wired to the
in-module SPI flash; WROOM-32 Table 2 footnote 2 says exactly this). GPIO1/3
(UART0) likewise stay reserved for flashing/console. The wiring touches none of
them. ✓

GPIO12/MTDI is left to its internal pull-down → MTDI samples 0 → VDD_SDIO =
VDD3P3_RTC = 3.3 V → the in-module flash gets its rated rail. Had any camera
signal been able to drive MTDI high during the sampling window, the flash rail
would have become 1.8 V. The wiring cannot. ✓

GPIO34–39 are input-only with **no** internal pull (datasheet Appendix A note 2;
IO_MUX rows for 25/32/33/34 show `oe=0, ie=0` with no wpu/wpd at reset). That is
what makes D_READY on GPIO34 boot-immune: it can neither be sampled for boot nor
misconfigured as an output. TRM `GPIO_STATUS1_REG` ("GPIO 32-39 interrupt status
register") confirms edge interrupts on 34 are supported, so the D_READY ISR is
legitimate (polling fallback kept anyway). ✓

## 2. Module side (Waveshare HAT / MI48x3)

| FireWatch pin | Module pin | Direction check |
|---|---|---|
| GPIO18 (SCK out) | CLK (I) | ✓ host clocks the slave |
| GPIO19 (in) | MISO = `SPI_MISO`, "Master Input Slave Output" — module drives | ✓ frame data in |
| GPIO23 (out) | MOSI = `SPI_MOSI` (I) — host→module | ✓ MI48x3 §4.6.1: host must write dummy 0x0000 words on MOSI per 2 bytes read; `mi48.cpp` `readWord()` does exactly `SPI.transfer(0x00)` twice per word |
| GPIO21 (out) | SS (I) | ✓ manual CS; datasheet allows SS to toggle between words, we hold it low per frame |
| GPIO34 (in) | DATA_READY, "Active high output" | ✓ RISING-edge ISR matches active-high; wiki: line falls only after a full frame is read out |
| GPIO25 (out) | nRESET (I, active low) | ✓ firmware pulse 20 ms low ≥ 32 µs spec (§6.2); 300 ms wait + `waitForBoot()` poll covers the 0.5 s first-image (2 s first-ever) budget (§6.2.1/6.2.2) |
| GPIO32/33 (+4.7 k) | I2C SDA/SCL | ✓ wiki default addr 0x40 = ADDR pin low at reset (MI48x3 §4.5.1); firmware uses 0x40 |
| GPIO13 (button) | — | ✓ not in either strapping list; ESP32-side only |

SPI mode 0 / MSB-first / 16-bit words: matches MI48x3 §4.6.1 and the wiki
("mode 0, MSB active, 16-bit data width"). Firmware's 20 MHz SPI clock is far
inside the module's Table 33 spec (fCLK max 100 MHz); 100 kHz I²C with 4.7 k
pull-ups satisfies Table 32 (tr ≤ 1 µs). Power: module 3.3/5 V, ~20 mA; feeding
it from the board's 3V3 keeps logic at 3.3 V — no level shifting. ✓

## 3. Findings

- **F1 — the external 10 k nRESET pull-up is redundant on the Waveshare HAT.**
  The HAT schematic already carries R1 = 10 kΩ from nRESET to 3V3 (plus K1
  tactile reset button and C4). README's hardware BOM and DESIGN.md §2.4 present
  the 10 k as required; it is only required for a bare MI48Ax carrier build.
  Harmless if fitted (ESP32 push-pull simply overrides the weak pull); either
  annotate the docs or drop it from the HAT BOM.
- **F2 — D_READY has no pull-down anywhere when the module is absent.**
  MI48x3 Table 4 *recommends* a 10 k pull-down on DATA_READY, but the HAT
  schematic does not implement one, and ESP32 GPIO34 (input-only) cannot provide
  an internal pull. With the module unplugged or unpowered, GPIO34 floats →
  spurious edges → capture-task spin and CRC-error churn. Not a boot risk (34 is
  not strapping), but DESIGN.md §2.4's "optional 100 k pull-down" should be
  **mandatory** in any deployment that may run module-less.
- **F3 — the GPIO4 strapping discrepancy is real and stays unresolved.**
  TRM v5.9 `GPIO_STRAP_REG` (0x3FF4_4038) describes six boot_sel_chip bits
  (MTDI, GPIO0, GPIO2, GPIO4, MTDO, GPIO5); both datasheets consistently say five
  strapping pins and never list GPIO4. Espressif's errata sheet could not be
  retrieved (all candidate URLs on espressif.com return the HTML 404 page). The
  design's response — never use GPIO4 — is the correct conservative call and costs
  nothing given the pin surplus. No action beyond keeping the note in §2.3.

Non-issues checked and cleared: GPIO2 LED (Table 3-3), GPIO13 button (in neither
strapping list; its post-reset weak pull-down is irrelevant since firmware sets
`INPUT_PULLUP` early), I²C address jumper (HAT ships 0x40 by default; a unit
jumped to 0x41 would fail init — bring-up note), all ten used GPIOs are bonded
out on the WROOM-32 (Table 2), and firmware pin usage is confined to `fw.h` +
the configurable `led_gpio` (clamped ≤ 39 in `config_store.cpp`).