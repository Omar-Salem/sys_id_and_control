#pragma once

#include <Arduino.h>

#include "ExperimentRunner.h"
#include "WifiTcpServer.h"

class WifiCommandServer {
public:
  WifiCommandServer();

  void begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    ExperimentRunner& experimentRunner);
  void poll();

private:
  using Command = ResultSample::ActuatorCommand;

  static constexpr uint32_t clientTimeoutMs = 5000;
  static constexpr uint32_t requestMagic = 0x53595136;
  static constexpr uint32_t responseMagic = 0x53595236;
  static constexpr uint16_t protocolVersion = 1;
  static constexpr uint16_t supportedCommandSampleBytes = sizeof(Command);
  static constexpr uint32_t endianMarker = 0x01020304;
  static constexpr uint32_t schemaId = ResultSample::schemaId;
  static constexpr size_t requestHeaderSize = 20;
  static constexpr size_t responseHeaderSize = 20;
  static constexpr size_t commandIngressBatchCount = 128;
  static constexpr size_t resultBatchSampleCount = 32;
  static constexpr size_t serializedResultSize =
    ResultSample::serializedSize;

  static_assert(
    requestHeaderSize == 20,
    "request header must be exactly 20 bytes");
  static_assert(
    responseHeaderSize == 20,
    "response header must be exactly 20 bytes");
  static_assert(
    serializedResultSize <= UINT16_MAX,
    "serialized response sample size must fit in response header");

  struct RequestHeader {
    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t commandSampleBytes = 0;
    uint32_t commandSampleCount = 0;
    uint32_t endianMarker = 0;
    uint32_t schemaId = 0;
  };

  WifiTcpServer tcpServer;
  ExperimentRunner* experimentRunner = nullptr;

  void handleWifiEvent(WifiTcpServerEvent event);
  void printConnectionInfo() const;
  bool readExactly(WiFiClient& client, uint8_t* buffer, size_t byteCount);
  bool writeExactly(
    WiFiClient& client,
    const uint8_t* buffer,
    size_t byteCount);
  void discardAvailableInput(WiFiClient& client);
  uint16_t decodeUint16(const uint8_t* buffer) const;
  uint32_t decodeUint32(const uint8_t* buffer) const;
  size_t encodeUint16(uint8_t* buffer, size_t offset, uint16_t value) const;
  size_t encodeUint32(uint8_t* buffer, size_t offset, uint32_t value) const;
  bool readRequestHeader(WiFiClient& client, RequestHeader& header);
  bool isValidRequestHeader(const RequestHeader& header) const;
  void printRejectedRequestHeader(const RequestHeader& header) const;
  bool writeResponseHeader(WiFiClient& client, uint32_t resultCount);
  size_t serializeResult(
    uint8_t* buffer,
    const ExperimentRunner::Sample& sample);
  bool sendEmptyResponse(WiFiClient& client);
  bool readInitialCommandPrime(
    WiFiClient& client,
    const RequestHeader& header,
    Command* commandBuffer,
    size_t& initialCommandCount);
  bool readCommandIngress(
    WiFiClient& client,
    uint32_t expectedCommandCount,
    uint32_t& receivedCommandCount,
    Command* commandBuffer);
  bool sendReadableResults(
    WiFiClient& client,
    uint32_t expectedResultCount,
    uint32_t& sentResultCount);
  bool streamAcquisition(
    WiFiClient& client,
    uint32_t expectedCommandCount,
    uint32_t receivedCommandCount);
  void handleClient(WiFiClient& client);
};
