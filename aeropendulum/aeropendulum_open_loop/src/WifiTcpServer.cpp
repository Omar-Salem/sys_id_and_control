#include "WifiTcpServer.h"

#include <ESPmDNS.h>

namespace {
bool hasText(const char* value) {
  return value != nullptr && value[0] != '\0';
}
}

WifiTcpServerConfig WifiTcpServer::buildConfigFromDefines() {
  WifiTcpServerConfig config;
  config.ssid = AEROPENDULUM_WIFI_SSID;
  config.password = AEROPENDULUM_WIFI_PASSWORD;
  config.hostname = AEROPENDULUM_WIFI_HOSTNAME;
  config.port = static_cast<uint16_t>(AEROPENDULUM_TCP_PORT);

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
  wasConnected = false;
  timeoutReported = false;

  if (!hasText(config.ssid)) {
    Serial.println("WiFi SSID not configured; set AEROPENDULUM_WIFI_SSID.");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(config.hostname);
  WiFi.begin(config.ssid, config.password);

  Serial.print("Connecting to WiFi SSID: ");
  Serial.println(config.ssid);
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

    if (!wasConnected) {
      wasConnected = true;
      timeoutReported = false;
      return WifiTcpServerEvent::connected;
    }

    return WifiTcpServerEvent::none;
  }

  if (wasConnected) {
    stopServer();
    stopMdns();
    wasConnected = false;
    return WifiTcpServerEvent::disconnected;
  }

  if (connectionStarted &&
      !timeoutReported &&
      connectionTimeoutMs > 0 &&
      millis() - connectionStartTimeMs >= connectionTimeoutMs) {
    timeoutReported = true;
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

const char* WifiTcpServer::getHostname() const {
  return config.hostname;
}

uint16_t WifiTcpServer::getPort() const {
  return config.port;
}

void WifiTcpServer::startMdns() {
  mdnsStartAttempted = true;

  if (!MDNS.begin(config.hostname)) {
    Serial.print("mDNS start failed for ");
    Serial.println(config.hostname);
    return;
  }

  MDNS.addService("aeropendulum", "tcp", config.port);

  mdnsStarted = true;
  Serial.print("mDNS hostname: ");
  Serial.print(config.hostname);
  Serial.println(".local");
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
