#pragma once

#include <Arduino.h>

struct WifiTcpServerConfig {
  const char* ssid = nullptr;
  const char* password = nullptr;
  const char* hostname = nullptr;
  const char* serviceName = nullptr;
  uint16_t port = 0;
};
