#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — status LED + factory-reset button in one low-priority task
// (DESIGN.md §8.2 and the wiring table in §2.4).

#include <Arduino.h>
#include "config/config_store.h"
#include "net/wifi_manager.h"

class RulesStore; // core/rules.h — alarm state drives the LED pattern

class DeviceUi {
public:
  void begin(ConfigStore& cfg, WifiManager& wifi, RulesStore& rules); // starts the ui task

private:
  static void uiTask(void* arg);
};
