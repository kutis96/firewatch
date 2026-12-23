// SPDX-License-Identifier: MIT
// FireWatch — AP-mode captive portal DNS (see captive_dns.h).
//
// The whole responder is ~100 lines on purpose: it answers A queries with
// the softAP IP and everything else with NODATA. No caching, no recursion,
// no zone files — the phone is the client and it only ever asks one question.

#include "net/captive_dns.h"

#include <WiFi.h>
#include <WiFiUdp.h>

#include "fw_log.h"
#include "net/dns_packet.h" // pure, host-tested response builder

namespace {
WiFiUDP g_udp;
bool g_udp_open = false;

constexpr uint16_t kDnsPort = 53;
} // namespace

void CaptiveDns::begin() {
  if (running_) return;
  if (g_udp_open) g_udp.stop();
  g_udp_open = g_udp.begin(kDnsPort);
  if (!g_udp_open) {
    FW_LOG(FW_L_ERROR, "dns", "failed to bind UDP/%u", (unsigned)kDnsPort);
    return;
  }
  running_ = true;
  if (xTaskCreatePinnedToCore(taskFn, "capdns", 4096, this, 1, &task_, 0) != pdPASS) {
    running_ = false;
    g_udp.stop();
    g_udp_open = false;
    FW_LOG(FW_L_ERROR, "dns", "responder task create failed");
    return;
  }
  FW_LOG(FW_L_INFO, "dns", "captive-portal DNS up: UDP/%u -> %s",
         (unsigned)kDnsPort, WiFi.softAPIP().toString().c_str());
}

void CaptiveDns::stop() {
  if (!running_) return;
  running_ = false;
  // The task polls running_ every 20 ms and clears task_ before deleting
  // itself; wait for that so we never close the socket under it.
  for (int i = 0; i < 50 && task_ != nullptr; i++) delay(10);
  task_ = nullptr;
  if (g_udp_open) { g_udp.stop(); g_udp_open = false; }
  FW_LOG(FW_L_INFO, "dns", "captive-portal DNS stopped");
}

void CaptiveDns::taskFn(void* arg) {
  auto* self = static_cast<CaptiveDns*>(arg);
  while (self->running_) {
    self->serveOneQuery();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  self->task_ = nullptr;
  vTaskDelete(NULL);
}

void CaptiveDns::serveOneQuery() {
  const int n = g_udp.parsePacket();
  if (n <= 0) return;

  uint8_t pkt[300]; // DNS queries from phones are tiny; clamp anything bigger
  const int got = g_udp.read(pkt, sizeof(pkt));
  const uint32_t rip = g_udp.remoteIP();
  const uint16_t rport = g_udp.remotePort();
  g_udp.flush();

  uint8_t ip4[4] = {192, 168, 4, 1}; // fallback; normally overwritten below
  const IPAddress sip = WiFi.softAPIP();
  for (int b = 0; b < 4; b++) ip4[b] = sip[b];

  const size_t resp_len = fw::dnsBuildResponse(pkt, got, sizeof(pkt), ip4);
  if (resp_len == 0) return; // malformed: stay silent (client will retry/timeout)

  if (g_udp.beginPacket(rip, rport)) {
    g_udp.write(pkt, resp_len);
    g_udp.endPacket();
  }
}