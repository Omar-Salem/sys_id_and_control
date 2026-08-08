#pragma once

#include <Arduino.h>
#include <WiFi.h>

#ifndef DC_MOTOR_WIFI_SSID
#define DC_MOTOR_WIFI_SSID ""
#endif

#ifndef DC_MOTOR_WIFI_PASSWORD
#define DC_MOTOR_WIFI_PASSWORD ""
#endif

#ifndef DC_MOTOR_WIFI_HOSTNAME
#define DC_MOTOR_WIFI_HOSTNAME "dc-motor"
#endif

#ifndef DC_MOTOR_TCP_PORT
#define DC_MOTOR_TCP_PORT 4210
#endif

struct WifiTcpServerConfig {
  const char* ssid = nullptr;
  const char* password = nullptr;
  const char* hostname = nullptr;
  uint16_t port = 0;
};

enum class WifiTcpServerEvent : uint8_t {
  none,
  connected,
  disconnected,
  connectionTimeout
};

class WifiTcpServer final {
public:
  static WifiTcpServerConfig getDefaultConfig();

  void begin(const WifiTcpServerConfig& serverConfig);
  void begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs);
  WifiTcpServerEvent poll();
  WiFiClient available();
  bool isConnected() const;
  const char* getHostname() const;
  uint16_t getPort() const;

private:
  WiFiServer server;
  WifiTcpServerConfig config;
  uint32_t connectionStartTimeMs = 0;
  uint32_t connectionTimeoutMs = 0;
  bool connectionStarted = false;
  bool serverStarted = false;
  bool mdnsStartAttempted = false;
  bool mdnsStarted = false;
  bool wasConnected = false;
  bool timeoutReported = false;

  void startMdns();
  void stopMdns();
  void stopServer();
};
