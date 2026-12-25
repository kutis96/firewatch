// SPDX-License-Identifier: MIT
#include "net/wifi_manager.h"
#include "fw_log.h"
#include "net/captive_dns.h"

#include <ESPmDNS.h>
#include <Network.h> // Network.macAddress() -> esp_base_mac_addr_get (stable, never all-zero)
#include <esp_event.h>
#include <esp_system.h> // esp_restart()
#include <esp_wifi.h>   // WIFI_EVENT, wifi_event_sta_disconnected_t
#include <time.h>

namespace {
CaptiveDns g_dns; // AP-mode-only captive portal DNS (roadmap M4)

String macSuffix() {
  // WiFi.macAddress() returns all zeroes before any connection exists (known
  // core bug); the Network manager reads the eFuse base MAC directly.
  String mac = Network.macAddress(); // AA:BB:CC:DD:EE:FF
  String s = mac.substring(mac.lastIndexOf(':') + 1);
  s.toLowerCase(); // in-place; returns void on the core String class
  return s;
}

void startMdns(const char* host) {
  // Idempotent: called from several paths (AP enter, STA connect, apply
  // success). Re-adding the service logs "Service already exists".
  static bool begun = false;
  static bool service_added = false;
  if (!begun) {
    if (!MDNS.begin(host)) return; // not ready yet: retry on next call
    begun = true;
  }
  if (service_added) return;
  service_added = MDNS.addService("http", "tcp", 80);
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

// esp_wifi reason codes for WIFI_EVENT_STA_DISCONNECTED — the difference
// between "wrong password" and "AP not visible" is otherwise invisible.
const char* staDisconnectReason(uint8_t r) {
  switch (r) {
    case 201: return "AUTH_EXPIRE";
    case 202: return "AUTH_LEAVE";
    case 205: return "ASSOC_FAIL";
    case 206: return "ASSOC_RESP_TIMEOUT";
    case 208: return "HANDSHAKE_TIMEOUT (WPA3/enterprise?)";
    case 209: return "UNAUTH - wrong password?";
    case 210: return "AP_NOT_FOUND - SSID not visible?";
    default:  return "other";
  }
}

void fwWifiEventHandler(void* /*arg*/, esp_event_base_t base, int32_t id, void* data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED && data != nullptr) {
    const auto* d = static_cast<const wifi_event_sta_disconnected_t*>(data);
    FW_LOG(FW_L_WARN, "wifi", "STA disconnected: reason=%u (%s)",
           (unsigned)d->reason, staDisconnectReason(d->reason));
  }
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

  // Surface the REAL reason for STA failures (auth vs. visibility vs.
  // handshake). IDF event API: stable across core versions, gives us the
  // disconnect reason struct that WiFi.onEvent() does not expose here.
  esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                      &fwWifiEventHandler, nullptr, nullptr);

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
    // Finite wait: events (apply/setMode/reset) wake us immediately, but the
    // task must also keep its ongoing duties on a ~1 Hz tick. A binary
    // semaphore with portMAX_DELAY parks the task forever after the first
    // event — that was the "no STA retries / no AP revert" bug.
    if (self->ctl_sem_) xSemaphoreTake(self->ctl_sem_, pdMS_TO_TICKS(1000));

    // A synchronous apply is running in the web-task context: stand by so we
    // don't race it with our own STA attempts.
    if (self->applying_) {
      delay(200);
      continue;
    }

    // Live-switch request from setMode(true) / wifiReset().
    if (self->want_ap_) {
      self->want_ap_ = false;
      self->enterAp();
      continue;
    }

    const auto& w = self->cfg_->wifi();
    if (w.ap_mode || w.ssid[0] == '\0') {
      // Persistent AP mode: re-assert only on transition — restarting softAP
      // every tick would be disruptive. The 1 Hz tick keeps this loop alive.
      if (self->state_ != NetState::AP_MODE) self->enterAp();
      continue;
    }

    // Steady state: connected and nothing pending. Also catches a dropped
    // link (state says OK but the radio is down) -> falls through to retry.
    if (self->state_ == NetState::STA_OK && WiFi.status() == WL_CONNECTED) continue;

    // STA retry loop with backoff. Failure NEVER changes mode (DESIGN.md §8.1).
    if (self->tryConnectOnce(10000)) {
      FW_LOG(FW_L_INFO, "wifi", "STA connected: '%s' ip=%s rssi=%d",
             self->cfg_->wifi().ssid, WiFi.localIP().toString().c_str(), WiFi.RSSI());
      self->state_ = NetState::STA_OK;
      self->last_error_ = "";
      g_dns.stop(); // the user's router is the DNS server now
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
    if (WiFi.status() == WL_CONNECTED) {
      WiFi.setSleep(false); // PS mode throttles STA TCP/WS throughput; this is a mains-powered monitor
      return true;
    }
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
  g_dns.begin(); // answer every query with the gateway IP -> phones pop the setup page
  FW_LOG(FW_L_INFO, "wifi", "AP mode: '%s' (gateway %s)", ssid.c_str(), WiFi.softAPIP().toString().c_str());
}

void WifiManager::setMode(bool ap) {
  auto w = cfg_->wifi();
  FW_LOG(FW_L_INFO, "wifi", "setMode(%d): current ap_mode=%d", (int)ap, (int)w.ap_mode);
  if (w.ap_mode == ap) return;
  w.ap_mode = ap;
  const bool saved = cfg_->saveWifi(w);
  FW_LOG(FW_L_INFO, "wifi", "setMode: saveWifi=%d -> ssid='%s' pass_len=%u ap_mode=%d",
         (int)saved, w.ssid, (unsigned)strlen(w.pass), (int)w.ap_mode);
  want_ap_ = ap; // true: netctl enters AP now. false: its STA branch takes over.
  xSemaphoreGive(ctl_sem_); // wake it either way
}

void WifiManager::wifiReset() {
  FW_LOG(FW_L_INFO, "wifi", "WiFi reset requested (button): clearing credentials -> AP mode");
  cfg_->wifiReset(); // credentials gone -> AP mode is the only sane state
  want_ap_ = true;
  if (ctl_sem_) xSemaphoreGive(ctl_sem_);
}

void WifiManager::applySync(const String& ssid, const String& pass) {
  // SYNCHRONOUS provisioning (DESIGN.md §8.1 apply-with-revert): blocks the
  // caller (web-task context) for up to ~10 s and logs every step in one
  // place. No task hand-off, no pending flags — cause and effect in one thread.
  if (ssid.length() == 0 || ssid.length() > 32) {
    FW_LOG(FW_L_ERROR, "wifi", "APPLY REJECTED: ssid length %u (must be 1..32)", (unsigned)ssid.length());
    return;
  }
  // Never log the password value - length only.
  FW_LOG(FW_L_INFO, "wifi", "APPLY begin: ssid='%s' pass_len=%u",
         ssid.c_str(), (unsigned)pass.length());
  {
    const auto& cur = cfg_->wifi();
    FW_LOG(FW_L_INFO, "wifi", "APPLY: currently stored ssid='%s' pass_len=%u ap_mode=%d", cur.ssid, (unsigned)strlen(cur.pass), (int)cur.ap_mode);
  }
  const auto old = cfg_->wifi();
  applying_ = true; // netctl stands by

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg_->system().hostname);
  WiFi.persistent(false);
  FW_LOG(FW_L_INFO, "wifi", "APPLY: mode=WIFI_STA set; WiFi.begin('%s' %s)", ssid.c_str(), pass.length() ? "with pass" : "open");
  if (pass.length()) WiFi.begin(ssid.c_str(), pass.c_str());
  else WiFi.begin(ssid.c_str());

  const uint32_t t0 = millis();
  bool ok = false;
  while (millis() - t0 < 10000) {
    if (WiFi.status() == WL_CONNECTED) { ok = true; break; }
    delay(100);
  }
  if (ok) WiFi.setSleep(false); // PS mode throttles STA TCP/WS throughput
  FW_LOG(FW_L_INFO, "wifi", "APPLY: poll ended after %lu ms ok=%d wifi_status=%u",
         (unsigned long)(millis() - t0), (int)ok, (unsigned)WiFi.status());

  if (ok) {
    WifiConfig nw{};
    strncpy(nw.ssid, ssid.c_str(), sizeof(nw.ssid) - 1);
    nw.ssid[sizeof(nw.ssid) - 1] = '\0';
    if (pass.length()) {
      strncpy(nw.pass, pass.c_str(), sizeof(nw.pass) - 1);
      nw.pass[sizeof(nw.pass) - 1] = '\0';
    }
    const bool saved = cfg_->saveWifi(nw); // commit only on success
    FW_LOG(FW_L_INFO, "wifi", "APPLY: SUCCESS saveWifi=%d -> now ssid='%s' pass_len=%u ip=%s rssi=%d",
           (int)saved, cfg_->wifi().ssid, (unsigned)strlen(cfg_->wifi().pass),
           WiFi.localIP().toString().c_str(), WiFi.RSSI());
    state_ = NetState::STA_OK;
    last_error_ = "";
    startMdns(cfg_->system().hostname);
    startSntp();
    g_dns.stop(); // no captive portal in STA mode
  } else {
    WiFi.disconnect(false, false);
    last_error_ = "new credentials failed - reverted";
    FW_LOG(FW_L_WARN, "wifi", "APPLY: FAIL within 10 s - reverting (old ap_mode=%d old_ssid='%s')",
           (int)old.ap_mode, old.ssid);
    // Restore the PREVIOUS actual state:
    if (old.ap_mode || old.ssid[0] == '\0') {
      enterAp(); // was AP mode: bring the AP back up now, don't strand STA
    } else {
      state_ = NetState::STA_CONNECTING; // netctl retry loop resumes with old creds
    }
  }
  applying_ = false;
  FW_LOG(FW_L_INFO, "wifi", "APPLY end: state=%s", stateName(state_));
}

void WifiManager::factoryReset() {
  FW_LOG(FW_L_WARN, "wifi", "FACTORY RESET (button): wiping all config, rebooting");
  delay(100); // let the line flush before the reboot
  cfg_->factoryReset();
  esp_restart(); // boots with defaults -> AP mode provisioning
}

String WifiManager::lastError() const { return last_error_; }
