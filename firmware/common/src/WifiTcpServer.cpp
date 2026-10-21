#include "WifiTcpServer.h"

#include <ESPmDNS.h>

namespace {
bool hasText(const char* value) {
  return value != nullptr && value[0] != '\0';
}
}

WifiTcpServerConfig WifiTcpServer::buildConfigFromDefines() {
  WifiTcpServerConfig config;
  config.ssid = SYS_ID_WIFI_SSID;
  config.password = SYS_ID_WIFI_PASSWORD;
  config.hostname = SYS_ID_WIFI_HOSTNAME;
  config.serviceName = SYS_ID_WIFI_HOSTNAME;
  config.port = static_cast<uint16_t>(SYS_ID_TCP_PORT);

  return config;
}

void WifiTcpServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t newConnectionTimeoutMs) {
  stopServer();
  stopMdns();

  config = serverConfig;
  connectionStartTimeMs = millis();
  connectionTimeoutMs = newConnectionTimeoutMs;
  connectionStarted = false;
  serverStarted = false;
  mdnsStartAttempted = false;
  mdnsStarted = false;
  otaStartAttempted = false;
  otaStarted = false;
  wasConnected = false;
  timeoutReported = false;

  if (!hasText(config.ssid)) {
    Serial.println("Wi-Fi not started: no SSID configured.");
    return;
  }

  Serial.printf("Wi-Fi connecting to: %s\n", config.ssid);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(config.hostname);
  WiFi.begin(config.ssid, config.password);

  connectionStarted = true;
}

WifiTcpServerEvent WifiTcpServer::poll() {
  if (isConnected()) {
    if (!serverStarted) {
      server.begin(config.port);
      serverStarted = true;
    }

    if (!mdnsStartAttempted) {
      startMdns();
    }

    if (!otaStartAttempted) {
      startOta();
    }

    handleOta();

    if (!wasConnected) {
      wasConnected = true;
      timeoutReported = false;
      Serial.printf("Wi-Fi connected: %s (IP: %s)\n",
        WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
      return WifiTcpServerEvent::connected;
    }

    return WifiTcpServerEvent::none;
  }

  if (wasConnected) {
    stopServer();
    stopMdns();
    stopOta();
    wasConnected = false;
    Serial.printf("Wi-Fi disconnected: %s\n", config.ssid);
    return WifiTcpServerEvent::disconnected;
  }

  if (connectionStarted &&
      !timeoutReported &&
      connectionTimeoutMs > 0 &&
      millis() - connectionStartTimeMs >= connectionTimeoutMs) {
    timeoutReported = true;
    Serial.printf("Wi-Fi connection timeout: %s after %lu ms (status: %d).\n",
      config.ssid, static_cast<unsigned long>(connectionTimeoutMs),
      static_cast<int>(WiFi.status()));
    return WifiTcpServerEvent::connectionTimeout;
  }

  return WifiTcpServerEvent::none;
}

WiFiClient WifiTcpServer::available() {
  poll();

  if (!serverStarted || !isConnected()) {
    return WiFiClient();
  }

  return server.available();
}

bool WifiTcpServer::isConnected() const {
  return WiFi.status() == WL_CONNECTED;
}

void WifiTcpServer::handleOta() {
  if (!otaStarted) {
    return;
  }

  ArduinoOTA.handle();
}

void WifiTcpServer::startOta() {
  otaStartAttempted = true;

  if (!hasText(config.hostname)) {
    return;
  }

  ArduinoOTA.setHostname(config.hostname);
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.begin();

  otaStarted = true;
}

void WifiTcpServer::stopOta() {
  if (!otaStarted) {
    otaStartAttempted = false;
    return;
  }

  ArduinoOTA.end();
  otaStartAttempted = false;
  otaStarted = false;
}

void WifiTcpServer::startMdns() {
  mdnsStartAttempted = true;

  if (!MDNS.begin(config.hostname)) {
    return;
  }

  const char* serviceName =
    hasText(config.serviceName) ? config.serviceName : config.hostname;
  MDNS.addService(serviceName, "tcp", config.port);

  mdnsStarted = true;
}

void WifiTcpServer::stopMdns() {
  if (!mdnsStarted) {
    mdnsStartAttempted = false;
    return;
  }

  MDNS.end();
  mdnsStartAttempted = false;
  mdnsStarted = false;
}

void WifiTcpServer::stopServer() {
  if (!serverStarted) {
    return;
  }

  server.stop();
  serverStarted = false;
}
