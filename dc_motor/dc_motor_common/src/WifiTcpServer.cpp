#include "WifiTcpServer.h"

void WifiTcpServer::begin(const WifiTcpServerConfig& serverConfig) {
  server.stop();
  config = serverConfig;
  serverStarted = false;

  if (config.ssid == nullptr || config.password == nullptr) {
    return;
  }

  WiFi.mode(WIFI_STA);

  if (config.hostname != nullptr) {
    WiFi.setHostname(config.hostname);
  }

  WiFi.begin(config.ssid, config.password);
}

void WifiTcpServer::poll() {
  if (!isConnected() || serverStarted || config.port == 0) {
    return;
  }

  server.begin(config.port);
  serverStarted = true;
}

WiFiClient WifiTcpServer::available() {
  poll();

  if (!serverStarted || !isConnected()) {
    return WiFiClient();
  }

  return server.accept();
}

bool WifiTcpServer::isConnected() const {
  return WiFi.status() == WL_CONNECTED;
}
