#pragma once

#include <Arduino.h>

enum class WifiTcpServerEvent : uint8_t {
  none,
  connected,
  disconnected,
  connectionTimeout
};
