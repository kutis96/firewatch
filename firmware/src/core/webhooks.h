#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — webhook delivery (DESIGN.md §6): bounded queue + worker task with
// retry/backoff; in-RAM event log ring for /api/events and the UI.

#include <Arduino.h>
#include "core/rules.h"

struct HookEvent {
  String rule_id;
  String rule_name;
  String event_type; // "alarm" | "resolve" | "test"
  String metric = "max";
  const char* state = "NORMAL";      // rule state after the transition
  const char* prev_state = "NORMAL"; // rule state before the transition
  int32_t value_canon = 0, thr_hi = 0, thr_lo = 0;
  uint16_t max_raw = 0, min_raw = 0, mean_raw = 0;
  float roi_x = 0, roi_y = 0, roi_w = 1, roi_h = 1; // as entered (normalized 0..1)
  uint32_t frame_index = 0;
  uint32_t ts_uptime_ms = 0;
  WebhookCfg wh{}; // destination snapshot at fire time
};

struct LogEntry {
  uint32_t ts_uptime_ms = 0;
  String rule_id, event, detail;
  bool ok = false;
};

class WebhookEngine {
public:
  static constexpr size_t QUEUE_CAP = 8;   // bounded; overflow drops oldest + counts
  static constexpr size_t LOG_CAP = 64;    // in-RAM event log (DESIGN.md §6.3)

  void begin();                            // start worker task
  bool enqueue(const HookEvent& ev);       // from rules task / test endpoint

  size_t recentLog(LogEntry* out, size_t limit) const;
  uint32_t overflowCount() const { return overflow_; }
  size_t queueDepth() const { return count_; } // for the serial heartbeat

private:
  static void workerTask(void* arg);
  bool sendWithRetry(const HookEvent& ev, String& lastDetail);
  void logResult(const HookEvent& ev, bool ok, const String& detail);

  struct Slot { bool used = false; HookEvent ev{}; };
  Slot slots_[QUEUE_CAP]{};
  size_t head_ = 0; // next pop index
  // Counters are 32-bit aligned: hardware-atomic on ESP32; every write happens
  // under mtx_. Plain types (GCC 13+ deprecates volatile ++/--).
  size_t count_ = 0;
  uint32_t overflow_ = 0;

  LogEntry log_[LOG_CAP]{};
  size_t log_head_ = 0;
  size_t log_n_ = 0;

  mutable SemaphoreHandle_t mtx_; // FreeRTOS mutex; guards slots + log
};
