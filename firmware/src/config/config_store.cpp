// SPDX-License-Identifier: MIT
#include "config_store.h"

namespace {
constexpr const char* NS_SYSTEM = "fw";
constexpr const char* NS_WIFI   = "wifi";
constexpr const char* NS_RULES  = "rules";
} // namespace

void ConfigStore::clamp(SystemConfig& c) {
  if (c.hostname[0] == '\0') snprintf(c.hostname, sizeof(c.hostname), "%s", "firewatch");
  for (auto& ch : c.hostname) if (!isalnum(static_cast<unsigned char>(ch)) && ch != '-') ch = '-';
  if (c.led_gpio > 39) c.led_gpio = 2;
  if (c.token[0] == '\0') c.auth_enabled = false;
  if (c.fps_target < 1.0f) c.fps_target = 1.0f;
  if (c.fps_target > 30.0f) c.fps_target = 30.0f;
  if (c.check_interval_ms < 50) c.check_interval_ms = 50;
  if (c.check_interval_ms > 60000) c.check_interval_ms = 60000;
  if (!(c.emissivity > 0.0f && c.emissivity <= 1.0f)) c.emissivity = 0.95f;
  if (c.mi48_header_mode != -1 && c.mi48_header_mode != 1) c.mi48_header_mode = 0;
  if (c.mi48_spi_hz < 100000) c.mi48_spi_hz = 100000;
  if (c.mi48_spi_hz > 40000000) c.mi48_spi_hz = 40000000;
  if (c.mi48_ready_poll != 0 && c.mi48_ready_poll != 1) c.mi48_ready_poll = 0;
}

void ConfigStore::load() {
  Preferences p;
  if (!p.begin(NS_SYSTEM, true)) return; // NVS unavailable: run on defaults
  system_.hostname[0] = '\0';
  p.getString("host", system_.hostname, sizeof(system_.hostname));
  system_.led_gpio      = static_cast<uint8_t>(p.getUChar("ledgpio", 2));
  system_.led_active_low = p.getBool("ledlow", false);
  system_.auth_enabled   = p.getBool("authen", false);
  system_.token[0]       = '\0';
  p.getString("tok", system_.token, sizeof(system_.token));
  system_.fps_target         = p.getFloat("fps", 25.0f);
  system_.check_interval_ms  = static_cast<uint32_t>(p.getULong("chkms", 500));
  system_.check_every_frames = static_cast<uint32_t>(p.getULong("chkn", 0));
  system_.emissivity         = p.getFloat("emis", 0.95f);
  system_.offset_corr_c      = p.getFloat("offc", 0.0f);
  system_.mi48_header_mode   = p.getInt("hdrmode", 0);
  system_.mi48_spi_hz        = static_cast<uint32_t>(p.getULong("spihz", 20000000));
  system_.mi48_ready_poll    = p.getInt("rdypoll", 0);
  clamp(system_);
  p.end();

  Preferences w;
  if (!w.begin(NS_WIFI, true)) return;
  wifi_.ssid[0] = '\0';
  w.getString("ssid", wifi_.ssid, sizeof(wifi_.ssid));
  wifi_.pass[0] = '\0';
  w.getString("pass", wifi_.pass, sizeof(wifi_.pass));
  wifi_.ap_mode = w.getBool("apmode", false);
  w.end();
}

bool ConfigStore::saveSystem(const SystemConfig& c) {
  SystemConfig cc = c;
  clamp(cc);
  Preferences p;
  if (!p.begin(NS_SYSTEM, true)) return false;
  bool ok = p.putString("host", cc.hostname) == 0 &&
            p.putUChar("ledgpio", cc.led_gpio) == 0 &&
            p.putBool("ledlow", cc.led_active_low) == 0 &&
            p.putBool("authen", cc.auth_enabled) == 0 &&
            p.putString("tok", cc.token) == 0 &&
            p.putFloat("fps", cc.fps_target) == 0 &&
            p.putULong("chkms", cc.check_interval_ms) == 0 &&
            p.putULong("chkn", cc.check_every_frames) == 0 &&
            p.putFloat("emis", cc.emissivity) == 0 &&
            p.putFloat("offc", cc.offset_corr_c) == 0 &&
            p.putInt("hdrmode", cc.mi48_header_mode) == 0 &&
            p.putULong("spihz", cc.mi48_spi_hz) == 0 &&
            p.putInt("rdypoll", cc.mi48_ready_poll) == 0;
  p.end();
  if (ok) system_ = cc;
  return ok;
}

bool ConfigStore::saveWifi(const WifiConfig& w) {
  Preferences p;
  if (!p.begin(NS_WIFI, true)) return false;
  bool ok = p.putString("ssid", w.ssid) == 0 &&
            p.putString("pass", w.pass) == 0 &&
            p.putBool("apmode", w.ap_mode) == 0;
  p.end();
  if (ok) wifi_ = w;
  return ok;
}

void ConfigStore::wifiReset() {
  Preferences p;
  if (p.begin(NS_WIFI, true)) {
    p.clear(); // credentials + ap_mode flag gone -> device boots into AP mode
    p.end();
  }
  wifi_ = WifiConfig{};
}

void ConfigStore::factoryReset() {
  for (const char* ns : {NS_SYSTEM, NS_WIFI, NS_RULES}) {
    Preferences p;
    if (p.begin(ns, true)) {
      p.clear();
      p.end();
    }
  }
  system_ = SystemConfig{};
  wifi_   = WifiConfig{};
}
