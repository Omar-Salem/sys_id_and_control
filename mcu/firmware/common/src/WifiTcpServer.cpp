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
    Serial.println("WiFi SSID not configured; set SYS_ID_WIFI_SSID.");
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

    if (!otaStartAttempted) {
      startOta();
    }

    handleOta();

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
    stopOta();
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

void WifiTcpServer::handleOta() {
  if (!otaStarted) {
    return;
  }

  ArduinoOTA.handle();
}

void WifiTcpServer::startOta() {
  otaStartAttempted = true;

  if (!hasText(config.hostname)) {
    Serial.println("OTA hostname not configured.");
    return;
  }

  ArduinoOTA.setHostname(config.hostname);
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.onStart([]() {
    Serial.println("OTA update starting");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("OTA update complete");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("OTA progress: %u%%\r", (progress * 100u) / total);
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA error: %u\n", static_cast<unsigned int>(error));
  });
  ArduinoOTA.begin();

  otaStarted = true;
  Serial.print("OTA upload hostname: ");
  Serial.print(config.hostname);
  Serial.println(".local");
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
    Serial.print("mDNS start failed for ");
    Serial.println(config.hostname);
    return;
  }

  const char* serviceName =
    hasText(config.serviceName) ? config.serviceName : config.hostname;
  MDNS.addService(serviceName, "tcp", config.port);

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
