// SPDX-License-Identifier: MIT
#include "config_store.h"
#include "fw_log.h"

namespace {
constexpr const char* NS_SYSTEM = "fw";
constexpr const char* NS_WIFI   = "fwifi"; // was "wifi": renamed to rule out collision
                                            // with the Arduino core's own persistent-WiFi store
constexpr const char* NS_LEGACY_WIFI = "wifi";
constexpr const char* NS_RULES  = "rules";

// Sensor-filter keys (flat, namespaced by prefix):
//   ftemp=temporal enable, tstr=temporal strength (u16),
//   ravg=rolling-average enable, ravgn=N frames, med=median enable, medk=kernel.
void writeFilters(Preferences& p, const FilterCfg& f) {
  p.putBool("ftemp", f.temporal_enable);
  p.putUShort("tstr", f.temporal_strength);
  p.putBool("ravg", f.rollavg_enable);
  p.putUChar("ravgn", f.rollavg_frames);
  p.putBool("med", f.median_enable);
  p.putUChar("medk", f.median_kernel);
}

bool filtersKeysPresent(Preferences& p) {
  return p.isKey("ftemp") && p.isKey("tstr") && p.isKey("ravg") &&
         p.isKey("ravgn") && p.isKey("med") && p.isKey("medk");
}

bool writeSystem(Preferences& p, const SystemConfig& c) {
  p.putString("host", c.hostname);
  p.putUChar("ledgpio", c.led_gpio);
  p.putBool("ledlow", c.led_active_low);
  p.putBool("authen", c.auth_enabled);
  p.putString("tok", c.token);
  p.putFloat("fps", c.fps_target);
  p.putULong("chkms", c.check_interval_ms);
  p.putULong("chkn", c.check_every_frames);
  p.putFloat("emis", c.emissivity);
  p.putFloat("offc", c.offset_corr_c);
  p.putInt("hdrmode", c.mi48_header_mode);
  p.putULong("spihz", c.mi48_spi_hz);
  p.putInt("rdypoll", c.mi48_ready_poll);
  p.putInt("mlxpat", c.mlx_read_pattern);
  p.putBool("mlxdpc", c.mlx_dpc_enabled);
  p.putFloat("mlxtr", c.mlx_tr_offset_c);
  writeFilters(p, c.filters);
  return p.isKey("host") && p.isKey("ledgpio") && p.isKey("ledlow") &&
         p.isKey("authen") && p.isKey("tok") && p.isKey("fps") &&
         p.isKey("chkms") && p.isKey("chkn") && p.isKey("emis") &&
         p.isKey("offc") && p.isKey("hdrmode") && p.isKey("spihz") &&
         p.isKey("rdypoll") && p.isKey("mlxpat") && p.isKey("mlxdpc") &&
         p.isKey("mlxtr") && filtersKeysPresent(p);
}

bool writeWifi(Preferences& p, const WifiConfig& w) {
  p.putString("ssid", w.ssid);
  p.putString("pass", w.pass);
  p.putBool("apmode", w.ap_mode);
  return p.isKey("ssid") && p.isKey("pass") && p.isKey("apmode");
}

// Self-heal one string key: absent, or stored longer than our buffer (older
// schema / foreign content in the same namespace) -> reset it to the default.
void healStr(Preferences& p, const char* ns, const char* key, size_t cap, const char* def) {
  if (!p.isKey(key)) {
    p.putString(key, def);
    return;
  }
  const size_t len = p.getStringLength(key); // includes NUL (core convention)
  if (len > cap) {
    FW_LOG(FW_L_WARN, "cfg", "%s.%s stored %u bytes > buffer %u - resetting to default", ns, key, (unsigned)len, (unsigned)cap);
    p.putString(key, def);
  }
}

// NOTE on core return semantics: Preferences::put* returns strlen(value)
// (or 1) on SUCCESS and 0 on failure — the opposite of an `== 0` check, and
// empty strings are indistinguishable from failure by return value. So: write
// unconditionally (no short-circuit!) and verify success by key presence.
} // namespace

FilterCfg ConfigStore::clampFilters(FilterCfg f) {
  if (f.rollavg_frames < 1) f.rollavg_frames = 1; // N=0 would divide by zero in the sensor's EWMA
  if (f.rollavg_frames > 255) f.rollavg_frames = 255;
  f.median_kernel = f.median_kernel ? 1 : 0;
  return f;
}

void ConfigStore::clamp(SystemConfig& c) {
  if (c.hostname[0] == '\0') snprintf(c.hostname, sizeof(c.hostname), "%s", "firewatch");
  // Sanitize only the actual string content — iterating the whole fixed buffer
  // would also 'sanitize' the NUL terminator and trailing zeros into dashes.
  for (size_t i = 0; i < strnlen(c.hostname, sizeof(c.hostname)); i++)
    if (!isalnum(static_cast<unsigned char>(c.hostname[i])) && c.hostname[i] != '-') c.hostname[i] = '-';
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
  if (c.mlx_read_pattern != -1 && c.mlx_read_pattern != 0 && c.mlx_read_pattern != 1)
    c.mlx_read_pattern = -1;
  if (!(c.mlx_tr_offset_c >= -50.0f && c.mlx_tr_offset_c <= 50.0f)) c.mlx_tr_offset_c = -8.0f;
  c.filters = clampFilters(c.filters);
}

void ConfigStore::load() {
  // Forensics: dump whatever lives in the legacy "wifi" namespace (the name
  // the Arduino core's persistent WiFi store may use) — evidence for whether
  // it ever cross-contaminated our store. Read-only observation; we never
  // write there.
  {
    Preferences legacy;
    if (legacy.begin(NS_LEGACY_WIFI, true)) {
      const bool has_ssid = legacy.isKey("ssid");
      const bool has_pass = legacy.isKey("pass");
      const bool has_ap   = legacy.isKey("apmode");
      FW_LOG(FW_L_INFO, "cfg", "legacy 'wifi' ns: ssid=%d pass=%d apmode=%d",
             (int)has_ssid, (int)has_pass, (int)has_ap);
      legacy.end();
    }
  }

  // Read-WRITE open: creates the namespace on a fresh flash instead of
  // failing NOT_FOUND (read-only opens require it to already exist).
  Preferences p;
  if (!p.begin(NS_SYSTEM, false)) return; // NVS itself unavailable: run on defaults

  // Self-heal every key against the current schema's defaults. Covers fresh
  // flashes, older schemas, and foreign content sharing this namespace —
  // after this block all reads below are guaranteed to find their keys.
  {
    SystemConfig d{};
    clamp(d);
    healStr(p, NS_SYSTEM, "host", sizeof(system_.hostname), d.hostname);
    if (!p.isKey("ledgpio")) p.putUChar("ledgpio", d.led_gpio);
    if (!p.isKey("ledlow"))  p.putBool("ledlow", d.led_active_low);
    if (!p.isKey("authen"))  p.putBool("authen", d.auth_enabled);
    healStr(p, NS_SYSTEM, "tok", sizeof(system_.token), d.token);
    if (!p.isKey("fps"))     p.putFloat("fps", d.fps_target);
    if (!p.isKey("chkms"))   p.putULong("chkms", d.check_interval_ms);
    if (!p.isKey("chkn"))    p.putULong("chkn", d.check_every_frames);
    if (!p.isKey("emis"))    p.putFloat("emis", d.emissivity);
    if (!p.isKey("offc"))    p.putFloat("offc", d.offset_corr_c);
    if (!p.isKey("hdrmode")) p.putInt("hdrmode", d.mi48_header_mode);
    if (!p.isKey("spihz"))   p.putULong("spihz", d.mi48_spi_hz);
    if (!p.isKey("rdypoll")) p.putInt("rdypoll", d.mi48_ready_poll);
    if (!p.isKey("mlxpat"))  p.putInt("mlxpat", d.mlx_read_pattern);
    if (!p.isKey("mlxdpc"))  p.putBool("mlxdpc", d.mlx_dpc_enabled);
    if (!p.isKey("mlxtr"))   p.putFloat("mlxtr", d.mlx_tr_offset_c);
    // Heal filter keys individually: only missing keys, never clobber stored ones.
    if (!p.isKey("ftemp")) p.putBool("ftemp", d.filters.temporal_enable);
    if (!p.isKey("tstr"))  p.putUShort("tstr", d.filters.temporal_strength);
    if (!p.isKey("ravg"))  p.putBool("ravg", d.filters.rollavg_enable);
    if (!p.isKey("ravgn")) p.putUChar("ravgn", d.filters.rollavg_frames);
    if (!p.isKey("med"))   p.putBool("med", d.filters.median_enable);
    if (!p.isKey("medk"))  p.putUChar("medk", d.filters.median_kernel);
  }

  system_.hostname[0] = '\0';
  p.getString("host", system_.hostname, sizeof(system_.hostname));
  FW_LOG(FW_L_INFO, "cfg", "NVS fw.host='%s'", system_.hostname); // dev: NVS content visibility
  system_.led_gpio      = static_cast<uint8_t>(p.getUChar("ledgpio", 2));
  system_.led_active_low = p.getBool("ledlow", false);
  system_.auth_enabled   = p.getBool("authen", false);
  system_.token[0]       = '\0';
  p.getString("tok", system_.token, sizeof(system_.token));
  FW_LOG(FW_L_INFO, "cfg", "NVS fw.tok_set=%d (len %u)", (int)(system_.token[0] != '\0'), (unsigned)strlen(system_.token));
  system_.fps_target         = p.getFloat("fps", 25.0f);
  system_.check_interval_ms  = static_cast<uint32_t>(p.getULong("chkms", 500));
  system_.check_every_frames = static_cast<uint32_t>(p.getULong("chkn", 0));
  system_.emissivity         = p.getFloat("emis", 0.95f);
  system_.offset_corr_c      = p.getFloat("offc", 0.0f);
  system_.mi48_header_mode   = p.getInt("hdrmode", 0);
  system_.mi48_spi_hz        = static_cast<uint32_t>(p.getULong("spihz", 20000000));
  system_.mi48_ready_poll    = p.getInt("rdypoll", 0);
  system_.mlx_read_pattern   = p.getInt("mlxpat", -1);
  system_.mlx_dpc_enabled    = p.getBool("mlxdpc", true);
  system_.mlx_tr_offset_c    = p.getFloat("mlxtr", -8.0f);
  FW_LOG(FW_L_INFO, "cfg", "NVS fw.mlx: pattern=%d dpc=%d tr_off=%.1f C",
         system_.mlx_read_pattern, (int)system_.mlx_dpc_enabled, system_.mlx_tr_offset_c);
  system_.filters.temporal_enable   = p.getBool("ftemp", true);
  system_.filters.temporal_strength = p.getUShort("tstr", 50);
  system_.filters.rollavg_enable    = p.getBool("ravg", false);
  system_.filters.rollavg_frames    = p.getUChar("ravgn", 4);
  system_.filters.median_enable      = p.getBool("med", false);
  system_.filters.median_kernel      = p.getUChar("medk", 0);
  clamp(system_);
  p.end();

  Preferences w;
  if (!w.begin(NS_WIFI, false)) return;
  {
    WifiConfig d{};
    healStr(w, NS_WIFI, "ssid", sizeof(wifi_.ssid), d.ssid);
    healStr(w, NS_WIFI, "pass", sizeof(wifi_.pass), d.pass);
    if (!w.isKey("apmode")) w.putBool("apmode", d.ap_mode);
  }

  wifi_.ssid[0] = '\0';
  w.getString("ssid", wifi_.ssid, sizeof(wifi_.ssid));
  FW_LOG(FW_L_INFO, "cfg", "NVS wifi.ssid='%s'", wifi_.ssid); // dev: NVS content visibility
  wifi_.pass[0] = '\0';
  w.getString("pass", wifi_.pass, sizeof(wifi_.pass));
  // Never log the password value itself - length only (0 = open network).
  FW_LOG(FW_L_INFO, "cfg", "NVS wifi.pass len=%u", (unsigned)strlen(wifi_.pass));
  wifi_.ap_mode = w.getBool("apmode", false);
  w.end();
}

bool ConfigStore::saveSystem(const SystemConfig& c) {
  SystemConfig cc = c;
  clamp(cc);
  Preferences p;
  if (!p.begin(NS_SYSTEM, false)) return false;
  const bool ok = writeSystem(p, cc);
  p.end();
  if (ok) system_ = cc;
  return ok;
}

bool ConfigStore::saveWifi(const WifiConfig& w) {
  FW_LOG(FW_L_INFO, "cfg", "saveWifi WRITE: ns='%s' ssid='%s' pass_len=%u ap_mode=%d",
         NS_WIFI, w.ssid, (unsigned)strlen(w.pass), (int)w.ap_mode);
  Preferences p;
  if (!p.begin(NS_WIFI, false)) { FW_LOG(FW_L_ERROR, "cfg", "saveWifi: begin FAILED"); return false; }
  const bool ok = writeWifi(p, w);
  // Read-back verification: prove what NVS actually holds after the write.
  char v_ssid[sizeof(wifi_.ssid)] = {0};
  char v_pass[sizeof(wifi_.pass)] = {0};
  p.end();
  Preferences v;
  if (v.begin(NS_WIFI, true)) {
    v.getString("ssid", v_ssid, sizeof(v_ssid));
    v.getString("pass", v_pass, sizeof(v_pass));
    v.end();
    FW_LOG(FW_L_INFO, "cfg", "saveWifi VERIFY: ns='%s' ssid='%s' pass_len=%u ok=%d",
           NS_WIFI, v_ssid, (unsigned)strlen(v_pass), (int)ok);
  }
  if (ok) wifi_ = w;
  return ok;
}

void ConfigStore::wifiReset() {
  FW_LOG(FW_L_WARN, "cfg", "wifiReset: clearing namespace '%s'", NS_WIFI);
  // Read-WRITE: nvs_erase_key needs a writable handle; read-only clear()
  // would silently fail to delete anything.
  Preferences p;
  if (p.begin(NS_WIFI, false)) {
    p.clear(); // credentials + ap_mode flag gone -> device boots into AP mode
    p.end();
  }
  wifi_ = WifiConfig{};
}

void ConfigStore::factoryReset() {
  for (const char* ns : {NS_SYSTEM, NS_WIFI, NS_RULES}) {
    Preferences p;
    if (p.begin(ns, false)) {
      p.clear();
      p.end();
    }
  }
  system_ = SystemConfig{};
  wifi_   = WifiConfig{};
}
