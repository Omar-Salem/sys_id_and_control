#pragma once

#include <Arduino.h>
#include <WiFi.h>

struct WifiTcpServerConfig {
  const char* ssid = nullptr;
  const char* password = nullptr;
  const char* hostname = nullptr;
  uint16_t port = 0;
};

class WifiTcpServer final {
public:
  void begin(const WifiTcpServerConfig& serverConfig);
  void poll();
  WiFiClient available();
  bool isConnected() const;

private:
  WiFiServer server;
  WifiTcpServerConfig config;
  bool serverStarted = false;
};
