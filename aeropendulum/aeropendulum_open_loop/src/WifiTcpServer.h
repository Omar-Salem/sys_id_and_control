#pragma once

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>

#ifndef AEROPENDULUM_WIFI_SSID
#error "AEROPENDULUM_WIFI_SSID must be set from wifi_credentials.txt."
#endif

#ifndef AEROPENDULUM_WIFI_PASSWORD
#error "AEROPENDULUM_WIFI_PASSWORD must be set from wifi_credentials.txt."
#endif

#ifndef AEROPENDULUM_WIFI_HOSTNAME
#error "AEROPENDULUM_WIFI_HOSTNAME must be set from the active plant PlatformIO config."
#endif

#ifndef AEROPENDULUM_TCP_PORT
#error "AEROPENDULUM_TCP_PORT must be set from the active plant PlatformIO config."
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
  static WifiTcpServerConfig buildConfigFromDefines();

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
  bool otaStartAttempted = false;
  bool otaStarted = false;
  bool wasConnected = false;
  bool timeoutReported = false;

  void handleOta();
  void startOta();
  void stopOta();
  void startMdns();
  void stopMdns();
  void stopServer();
};
