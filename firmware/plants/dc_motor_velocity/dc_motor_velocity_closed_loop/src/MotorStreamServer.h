#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WifiTcpServer.h>

#include "MotorController.h"

class MotorStreamServer final {
public:
  void begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    MotorController& controller);
  void poll();

private:
  struct RequestHeader {
    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t configBytes = 0;
    uint32_t reserved = 0;
    uint32_t endianMarker = 0;
    uint32_t schemaId = 0;
  };

  static constexpr uint32_t requestMagic = 0x434C5131;
  static constexpr uint32_t responseMagic = 0x434C5231;
  static constexpr uint32_t errorMagic = 0x434C4531;
  static constexpr uint32_t endianMarker = 0x01020304;
#ifdef DC_MOTOR_POSITION_CONTROL
  static constexpr uint32_t schemaId = 0x434C5032; // CLP2: angle, reference, PWM
#else
  static constexpr uint32_t schemaId = 0x434C4432; // CLD2: velocity, reference, PWM
#endif
  static constexpr uint16_t protocolVersion = 2;
  static constexpr uint32_t clientTimeoutMs = 5000;
  static constexpr size_t requestHeaderSize = 20;
  static constexpr size_t responseHeaderSize = 20;
  static constexpr size_t runConfigSize = sizeof(float);
  static constexpr size_t serializedResultSize = sizeof(uint32_t) + 3 * sizeof(float);
  static_assert(requestHeaderSize == 20, "Request header must stay 20 bytes");
  static_assert(responseHeaderSize == 20, "Response header must stay 20 bytes");
  static_assert(runConfigSize == 4, "Run config must stay 4 bytes");
  static_assert(serializedResultSize == 16, "Telemetry sample must stay 16 bytes");

  WifiTcpServer tcpServer;
  MotorController* motorController = nullptr;

  bool readExactly(WiFiClient& client, uint8_t* buffer, size_t byteCount);
  bool writeExactly(
    WiFiClient& client,
    const uint8_t* buffer,
    size_t byteCount);
  bool readRequestHeader(WiFiClient& client, RequestHeader& header);
  bool isValidRequestHeader(const RequestHeader& header) const;
  bool readReference(WiFiClient& client, float& reference);
  bool writeHeader(
    WiFiClient& client,
    uint32_t magic,
    uint16_t sampleBytesOrStatus,
    uint32_t resultSampleCount);
  bool writeResponseHeader(
    WiFiClient& client,
    uint32_t resultSampleCount);
  bool writeErrorHeader(WiFiClient& client);
  size_t serializeSample(
    uint8_t* buffer,
    const MotorController::Telemetry& sample) const;
  bool sendRunSamples(WiFiClient& client);
  void applyPendingReferenceUpdates(WiFiClient& client);
  void handleClient(WiFiClient& client);
};
