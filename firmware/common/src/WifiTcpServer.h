#pragma once

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>

#include "WifiTcpServerConfig.h"
#include "WifiTcpServerEvent.h"

#ifndef SYS_ID_WIFI_SSID
#error "SYS_ID_WIFI_SSID must be set from wifi_credentials.txt."
#endif

#ifndef SYS_ID_WIFI_PASSWORD
#error "SYS_ID_WIFI_PASSWORD must be set from wifi_credentials.txt."
#endif

#ifndef SYS_ID_WIFI_HOSTNAME
#error "SYS_ID_WIFI_HOSTNAME must be set from the active plant PlatformIO config."
#endif

#ifndef SYS_ID_TCP_PORT
#error "SYS_ID_TCP_PORT must be set from the active plant PlatformIO config."
#endif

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
