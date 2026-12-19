#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — WiFi/network mode management (DESIGN.md §8.1).
//
// The device never changes network mode on its own. Transitions are explicit:
//   - first boot / no credentials  -> AP mode (provisioning)
//   - button hold >= 3 s           -> wifiReset()  -> AP mode
//   - button hold >= 10 s          -> factoryReset() + reboot -> AP mode
//   - UI/API toggle                -> setMode(ap)
// STA association failure never changes mode: it retries with backoff and the
// status LED blinks angry (DESIGN.md §8.2).

#include <Arduino.h>
#include <WiFi.h> // used by inline rssi(); also WIFI_STA/WIFI_AP/WL_CONNECTED

#include "config/config_store.h"

enum class NetState { BOOTING, STA_CONNECTING, STA_OK, AP_MODE };

class WifiManager {
public:
  void begin(ConfigStore& cfg);   // start per stored config (no blocking)
  void setMode(bool ap);          // explicit UI/API toggle; persists + applies
  void applySync(const String& ssid, const String& pass);
                                   // PUT /api/config: SYNCHRONOUS credential attempt —
                                   // blocks the caller up to ~10 s and logs every step
                                   // in one place; reverts to the previous mode on failure
  void wifiReset();               // clear credentials -> AP mode (button >= 3 s)
  void factoryReset();            // wipe all config -> reboot into AP mode (button >= 10 s)

  NetState state() const { return state_; }
  static const char* stateName(NetState s); // short tag for serial logs / API
  String lastError() const;       // for /api/status and the UI
  bool staConnected() const { return state_ == NetState::STA_OK; }
  int8_t rssi() const { return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }

private:
  void applySta();                // (re)try STA connection, then AP fallback per config
  void enterAp();                 // self-hosted network (provisioning or portable mode)
  bool tryConnectOnce(uint32_t timeout_ms);
  static void netctlTask(void* arg);

  ConfigStore* cfg_ = nullptr;
  volatile NetState state_ = NetState::BOOTING;
  volatile bool want_ap_ = false;   // live-switch request from setMode()
  volatile bool applying_ = false;  // synchronous apply in flight (web task): netctl stands by
  String last_error_;
  SemaphoreHandle_t ctl_sem_ = nullptr;
};
