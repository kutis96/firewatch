// SPDX-License-Identifier: MIT
#include "net/wifi_manager.h"
#include "fw_log.h"

#include <ESPmDNS.h>
#include <esp_system.h> // esp_restart()
#include <time.h>

namespace {
String macSuffix() {
  const String mac = WiFi.macAddress(); // AA:BB:CC:DD:EE:FF
  String s = mac.substring(mac.lastIndexOf(':') + 1);
  s.toLowerCase(); // in-place; returns void on the core String class
  return s;
}

void startMdns(const char* host) {
  if (MDNS.begin(host)) MDNS.addService("http", "tcp", 80);
}

void startSntp() {
  setenv("TZ", "CET-1CEST,M3.5.0/2,M10.5.0/3", 1); // Europe/Budapest (client default)
  configTime(0, 0, "pool.ntp.org");
}

// Exponential backoff schedule for STA retries: 2 s -> 30 s cap.
uint32_t retryDelay(int attempt) {
  uint32_t d = 2000;
  for (int i = 1; i < attempt && d < 30000; i++) d *= 2;
  if (d > 30000) d = 30000; // std::min needs identical types; clamp manually
  return d;
}
} // namespace

const char* WifiManager::stateName(NetState s) {
  switch (s) {
    case NetState::BOOTING:        return "boot";
    case NetState::STA_CONNECTING: return "sta-err";
    case NetState::STA_OK:         return "sta-ok";
    case NetState::AP_MODE:        return "ap";
  }
  return "?";
}

void WifiManager::begin(ConfigStore& cfg) {
  cfg_ = &cfg;
  ctl_sem_ = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(netctlTask, "netctl", 6144, this, 3, nullptr, 0);

  const auto& w = cfg.wifi();
  if (w.ap_mode || w.ssid[0] == '\0') {
    // First boot / explicit portable mode: self-hosted AP (DESIGN.md §8.1).
    xSemaphoreGive(ctl_sem_); // netctl task performs enterAp() on its first wake
    want_ap_ = true;
  } else {
    state_ = NetState::STA_CONNECTING;
    xSemaphoreGive(ctl_sem_); // netctl task starts the STA retry loop
  }
}

void WifiManager::netctlTask(void* arg) {
  auto* self = static_cast<WifiManager*>(arg);
  int attempt = 0;
  for (;;) {
    if (self->ctl_sem_) xSemaphoreTake(self->ctl_sem_, portMAX_DELAY);

    // PUT /api/config: apply-with-revert of new credentials (DESIGN.md §8.1).
    if (self->have_pend_) {
      self->have_pend_ = false;
      self->doApplyCredentials();
      continue;
    }

    // Live-switch request from setMode() / wifiReset().
    if (self->want_ap_) {
      self->want_ap_ = false;
      self->enterAp();
      continue;
    }

    const auto& w = self->cfg_->wifi();
    if (w.ap_mode || w.ssid[0] == '\0') {
      self->enterAp(); // persistent AP mode: nothing to retry
      delay(500);
      continue;
    }

    // STA retry loop with backoff. Failure NEVER changes mode (DESIGN.md §8.1).
    if (self->tryConnectOnce(10000)) {
      FW_LOG(FW_L_INFO, "wifi", "STA connected: '%s' ip=%s rssi=%d",
             self->cfg_->wifi().ssid, WiFi.localIP().toString().c_str(), WiFi.RSSI());
      self->state_ = NetState::STA_OK;
      self->last_error_ = "";
      startMdns(self->cfg_->system().hostname);
      startSntp();
      attempt = 0;
    } else {
      if (self->state_ != NetState::STA_CONNECTING) self->last_error_ = "association failed";
      const uint32_t backoff = retryDelay(++attempt);
      FW_LOG_THROTTLED(0, FW_L_WARN, "wifi", "STA association failed (attempt %d); retry in %lu s (last: %s)",
                       attempt, (unsigned long)(backoff / 1000), self->lastError().c_str());
      delay(backoff); // angry LED is driven by state, not here
    }
  }
}

bool WifiManager::tryConnectOnce(uint32_t timeout_ms) {
  const auto& w = cfg_->wifi();
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg_->system().hostname);
  WiFi.persistent(false); // we own the credentials in NVS, not the SDK store
  if (w.pass[0]) WiFi.begin(w.ssid, w.pass);
  else WiFi.begin(w.ssid);

  const uint32_t t0 = millis();
  while (millis() - t0 < timeout_ms) {
    if (WiFi.status() == WL_CONNECTED) return true;
    delay(100);
  }
  last_error_ = "no IP within timeout";
  WiFi.disconnect(false, false);
  return false;
}

void WifiManager::enterAp() {
  const String ssid = String("firewatch-") + macSuffix();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid.c_str()); // open by design (DESIGN.md §8.1)
  state_ = NetState::AP_MODE;
  last_error_ = "";
  startMdns(cfg_->system().hostname);
  FW_LOG(FW_L_INFO, "wifi", "AP mode: '%s' (gateway %s)", ssid.c_str(), WiFi.softAPIP().toString().c_str());
}

void WifiManager::setMode(bool ap) {
  auto w = cfg_->wifi();
  if (w.ap_mode == ap) return;
  w.ap_mode = ap;
  cfg_->saveWifi(w);
  want_ap_ = true; // netctl task applies it (or keeps retrying STA on next wake)
  xSemaphoreGive(ctl_sem_);
}

void WifiManager::wifiReset() {
  FW_LOG(FW_L_INFO, "wifi", "WiFi reset requested (button): clearing credentials -> AP mode");
  cfg_->wifiReset(); // credentials gone -> AP mode is the only sane state
  want_ap_ = true;
  if (ctl_sem_) xSemaphoreGive(ctl_sem_);
}

void WifiManager::applyCredentials(const String& ssid, const String& pass) {
  if (ssid.length() == 0 || ssid.length() > 32) return;
  pend_ssid_ = ssid;
  pend_pass_ = pass; // empty = open network / keep current
  have_pend_ = true;
  if (ctl_sem_) xSemaphoreGive(ctl_sem_);
}

void WifiManager::doApplyCredentials() {
  const auto old = cfg_->wifi();
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg_->system().hostname);
  WiFi.persistent(false);
  if (pend_pass_.length()) WiFi.begin(pend_ssid_.c_str(), pend_pass_.c_str());
  else WiFi.begin(pend_ssid_.c_str());

  const uint32_t t0 = millis();
  bool ok = false;
  while (millis() - t0 < 10000) {
    if (WiFi.status() == WL_CONNECTED) { ok = true; break; }
    delay(100);
  }

  if (ok) {
    auto nw = old;
    strncpy(nw.ssid, pend_ssid_.c_str(), sizeof(nw.ssid) - 1);
    nw.ssid[sizeof(nw.ssid) - 1] = '\0';
    if (pend_pass_.length()) {
      strncpy(nw.pass, pend_pass_.c_str(), sizeof(nw.pass) - 1);
      nw.pass[sizeof(nw.pass) - 1] = '\0';
    }
    cfg_->saveWifi(nw); // commit only on success
    state_ = NetState::STA_OK;
    last_error_ = "";
    startMdns(cfg_->system().hostname);
    startSntp();
  } else {
    WiFi.disconnect(false, false);
    if (state_ != NetState::AP_MODE) state_ = NetState::STA_CONNECTING; // keep old creds
    last_error_ = "new credentials failed - reverted";
    FW_LOG(FW_L_WARN, "wifi", "new credentials for '%s' failed within 10 s - reverted to previous", pend_ssid_.c_str());
  }
}

void WifiManager::factoryReset() {
  FW_LOG(FW_L_WARN, "wifi", "FACTORY RESET (button): wiping all config, rebooting");
  delay(100); // let the line flush before the reboot
  cfg_->factoryReset();
  esp_restart(); // boots with defaults -> AP mode provisioning
}

String WifiManager::lastError() const { return last_error_; }
