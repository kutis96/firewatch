// SPDX-License-Identifier: MIT
#include "net/device_ui.h"

#include "fw.h"    // PIN_BTN + button hold thresholds (DESIGN.md §2.4/§8)
#include "fw_log.h"

namespace {
enum class Pattern { SOLID, BLINK_5HZ, BLINK_0P5HZ }; // DESIGN.md §8.2

Pattern patternFor(NetState s) {
  switch (s) {
    case NetState::STA_OK:        return Pattern::SOLID;       // connected + working
    case NetState::AP_MODE:       return Pattern::BLINK_0P5HZ; // self-hosted AP / setup
    default:                      return Pattern::BLINK_5HZ;   // STA connection error
  }
}

bool ledOn(Pattern p, uint32_t now) {
  switch (p) {
    case Pattern::SOLID:       return true;
    case Pattern::BLINK_5HZ:   return (now % 200) < 100;     // 5 Hz, 50% duty
    case Pattern::BLINK_0P5HZ: return (now % 2000) < 1000;   // 0.5 Hz, 50% duty
  }
  return false;
}

volatile bool btn_edge = false;
void onBtnISR() { btn_edge = true; }

struct UiArgs { ConfigStore* cfg; WifiManager* wifi; };
} // namespace

void DeviceUi::begin(ConfigStore& cfg, WifiManager& wifi) {
  const auto& sys = cfg.system();
  pinMode(sys.led_gpio, OUTPUT);

  pinMode(PIN_BTN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN), onBtnISR, CHANGE);

  static UiArgs args; // task lifetime == device lifetime
  args.cfg = &cfg;
  args.wifi = &wifi;
  xTaskCreatePinnedToCore(uiTask, "device_ui", 4096, &args, 1, nullptr, 1);
}

void DeviceUi::uiTask(void* arg) {
  auto* a = static_cast<UiArgs*>(arg);
  const int ledPin = a->cfg->system().led_gpio;
  const bool activeLow = a->cfg->system().led_active_low;

  // Button state machine: debounce ~60 ms, decide on release (DESIGN.md §8.1):
  //   hold >= 3 s and < 10 s -> WiFi reset (re-provision)
  //   hold >= 10 s           -> full factory reset + reboot
  bool pressed = false;
  int stable = 0;
  uint32_t press_start = 0;

  for (;;) {
    const uint32_t now = millis();

    // ---- status LED (DESIGN.md §8.2) ----
    const bool on = ledOn(patternFor(a->wifi->state()), now);
    digitalWrite(ledPin, activeLow ? (on ? LOW : HIGH) : (on ? HIGH : LOW));

    // ---- button ----
    if (btn_edge) {
      btn_edge = false;
      stable = 0; // restart debounce on any edge
    }
    const bool rawLow = (digitalRead(PIN_BTN) == LOW);
    if (rawLow != pressed) {
      if (++stable >= 3) { // ~60 ms of stability => real transition
        pressed = rawLow;
        stable = 0;
        if (pressed) {
          press_start = millis();
        } else {
          const uint32_t held = millis() - press_start;
          FW_LOG(FW_L_INFO, "ui", "button released after %lu ms", (unsigned long)held);
          if (held >= BTN_FACTORY_RESET_MS) {
            a->wifi->factoryReset(); // reboots into AP mode with defaults
          } else if (held >= BTN_WIFI_RESET_MS) {
            a->wifi->wifiReset();    // clears credentials -> AP mode, rules survive
          }
          // shorter presses are intentionally ignored in v1
        }
      }
    } else {
      stable = 0;
    }

    delay(20);
  }
}
