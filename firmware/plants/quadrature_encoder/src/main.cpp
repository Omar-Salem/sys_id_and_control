#include <Arduino.h>
#include <WiFi.h>
#include <WifiTcpServer.h>

#include <Encoder.h>

#ifndef QUADRATURE_ENCODER_ENCODER_A_PIN
#error "Encoder A pin must be set from the plant config."
#endif

#ifndef QUADRATURE_ENCODER_ENCODER_B_PIN
#error "Encoder B pin must be set from the plant config."
#endif

#ifndef QUADRATURE_ENCODER_SAMPLE_RATE_HZ
#error "Sample rate must be set from the plant config."
#endif

namespace {
constexpr uint32_t wifiConnectTimeoutMs = 15000;
constexpr uint32_t sampleIntervalMs =
  1000U / QUADRATURE_ENCODER_SAMPLE_RATE_HZ;

Encoder encoder(
  QUADRATURE_ENCODER_ENCODER_A_PIN,
  QUADRATURE_ENCODER_ENCODER_B_PIN, Encoder::Decoding::Quadrature);
WifiTcpServer tcpServer;
WiFiClient client;
}

void setup() {
  Serial.begin(115200);
  encoder.begin();
  tcpServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    wifiConnectTimeoutMs);
}

void loop() {
  tcpServer.poll();

  if (!client || !client.connected()) {
    client.stop();
    client = tcpServer.available();
  }

  static uint32_t lastSampleMs = 0;
  const uint32_t nowMs = millis();
  if (client && nowMs - lastSampleMs >= sampleIntervalMs) {
    lastSampleMs = nowMs;
    client.println(static_cast<long long>(encoder.getCount()));
  }

  delay(1);
}
