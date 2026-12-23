#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — AP-mode captive portal DNS (DESIGN.md §8.1, roadmap M4).
//
// Minimal DNS responder: while the device is in AP mode it answers every
// query on UDP/53 with the softAP gateway IP (192.168.4.1). Phones that
// associate with the "firewatch-xxxx" AP then get bounced to the setup page
// by their own captive-portal check — no memorizing IPs required.
//
// Runs in AP mode only: in STA mode the user's router is the DNS server,
// and answering queries here would serve nothing useful.

#include <Arduino.h>

class CaptiveDns {
public:
  void begin(); // idempotent: starts the responder task + UDP/53 socket
  void stop();  // stops the task and closes the socket; no-op when idle
  bool running() const { return running_; }

private:
  static void taskFn(void* arg);
  void serveOneQuery();

  volatile bool running_ = false;
  TaskHandle_t task_ = nullptr;
};