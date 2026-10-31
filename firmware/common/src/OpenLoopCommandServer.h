#pragma once

#include <Arduino.h>
#include "FirmwareLog.h"

#include "OpenLoopBinary.h"
#include "WifiTcpServer.h"

#ifndef OPEN_LOOP_COMMAND_INGRESS_BATCH_COUNT
#define OPEN_LOOP_COMMAND_INGRESS_BATCH_COUNT 128
#endif

template <typename Runner, typename ResultCodec>
class OpenLoopCommandServer final {
public:
  using Command = typename Runner::Command;
  using Sample = typename Runner::Sample;

  void begin(
      const WifiTcpServerConfig& serverConfig,
      uint32_t connectionTimeoutMs,
      Runner& runner) {
    experimentRunner = &runner;
    FirmwareLog::instance().begin(serverConfig.port);
    tcpServer.begin(serverConfig, connectionTimeoutMs);
  }

  void poll() {
    handleWifiEvent(tcpServer.poll());

    if (!tcpServer.isConnected()) {
      return;
    }

    WiFiClient client = tcpServer.available();

    if (!client) {
      return;
    }

    FirmwareLog::instance().printf("[SYSID] acquisition client accepted ip=%s port=%u\n",
      client.remoteIP().toString().c_str(), static_cast<unsigned>(client.remotePort()));
    handleClient(client);
    client.stop();
  }

private:
  static constexpr uint32_t clientTimeoutMs = 5000;
  static constexpr uint32_t requestMagic = 0x53595136;
  static constexpr uint32_t responseMagic = 0x53595236;
  static constexpr uint16_t protocolVersion = 2;
  static constexpr uint16_t supportedCommandSampleBytes = sizeof(Command);
  static constexpr uint32_t endianMarker = 0x01020304;
  static constexpr uint32_t schemaId = ResultCodec::schemaId;
  static constexpr size_t requestHeaderSize = 20;
  static constexpr size_t responseHeaderSize = 20;
  static constexpr size_t commandIngressBatchCount =
    OPEN_LOOP_COMMAND_INGRESS_BATCH_COUNT;
  static constexpr size_t resultBatchSampleCount = 32;
  static constexpr size_t serializedResultSize =
    ResultCodec::serializedResultSize;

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
  Runner* experimentRunner = nullptr;

  bool readExactly(
      WiFiClient& client,
      uint8_t* buffer,
      size_t byteCount,
      const char* phase) {
    size_t totalRead = 0;
    uint32_t lastDataTimeMs = millis();

    while (totalRead < byteCount) {
      const int availableByteCount = client.available();

      if (availableByteCount > 0) {
        const size_t remainingByteCount = byteCount - totalRead;
        const size_t requestedByteCount =
          min(static_cast<size_t>(availableByteCount), remainingByteCount);

        const int readByteCount =
          client.read(buffer + totalRead, requestedByteCount);

        if (readByteCount > 0) {
          totalRead += static_cast<size_t>(readByteCount);
          lastDataTimeMs = millis();
        }
      } else {
        if (!client.connected() || millis() - lastDataTimeMs > clientTimeoutMs) {
          FirmwareLog::instance().printf(
            "[SYSID] read failed phase=%s bytes=%u/%u connected=%d idle_ms=%lu\n",
            phase, static_cast<unsigned>(totalRead), static_cast<unsigned>(byteCount),
            client.connected(), static_cast<unsigned long>(millis() - lastDataTimeMs));
          return false;
        }

        delay(1);
      }
    }

    return true;
  }

  bool writeExactly(
      WiFiClient& client,
      const uint8_t* buffer,
      size_t byteCount) {
    size_t totalWritten = 0;
    uint32_t lastWriteTimeMs = millis();

    while (totalWritten < byteCount) {
      if (!client.connected()) {
        return false;
      }

      const size_t writtenByteCount =
        client.write(buffer + totalWritten, byteCount - totalWritten);

      if (writtenByteCount > 0) {
        totalWritten += writtenByteCount;
        lastWriteTimeMs = millis();
      } else {
        if (millis() - lastWriteTimeMs > clientTimeoutMs) {
          return false;
        }

        delay(1);
      }
    }

    return true;
  }

  void discardAvailableInput(WiFiClient& client) {
    while (client.available() > 0) {
      client.read();
    }
  }

  bool readRequestHeader(
      WiFiClient& client,
      RequestHeader& header) {
    uint8_t buffer[requestHeaderSize];

    if (!readExactly(client, buffer, sizeof(buffer), "request header")) {
      return false;
    }

    size_t offset = 0;

    header.magic = OpenLoopBinary::decodeUint32(buffer + offset);
    offset += sizeof(header.magic);
    header.version = OpenLoopBinary::decodeUint16(buffer + offset);
    offset += sizeof(header.version);
    header.commandSampleBytes = OpenLoopBinary::decodeUint16(buffer + offset);
    offset += sizeof(header.commandSampleBytes);
    header.commandSampleCount = OpenLoopBinary::decodeUint32(buffer + offset);
    offset += sizeof(header.commandSampleCount);
    header.endianMarker = OpenLoopBinary::decodeUint32(buffer + offset);
    offset += sizeof(header.endianMarker);
    header.schemaId = OpenLoopBinary::decodeUint32(buffer + offset);
    offset += sizeof(header.schemaId);

    return offset == sizeof(buffer);
  }

  bool isValidRequestHeader(const RequestHeader& header) const {
    return header.magic == requestMagic &&
      header.version == protocolVersion &&
      header.commandSampleBytes == supportedCommandSampleBytes &&
      header.commandSampleCount > 0 &&
      header.endianMarker == endianMarker &&
      header.schemaId == schemaId;
  }

  bool writeResponseHeader(
      WiFiClient& client,
      uint32_t resultCount) {
    uint8_t buffer[responseHeaderSize];
    size_t offset = 0;

    offset = OpenLoopBinary::encodeUint32(buffer, offset, responseMagic);
    offset = OpenLoopBinary::encodeUint16(buffer, offset, protocolVersion);
    offset = OpenLoopBinary::encodeUint16(
      buffer,
      offset,
      static_cast<uint16_t>(serializedResultSize));
    offset = OpenLoopBinary::encodeUint32(buffer, offset, resultCount);
    offset = OpenLoopBinary::encodeUint32(buffer, offset, endianMarker);
    offset = OpenLoopBinary::encodeUint32(buffer, offset, schemaId);

    return offset == sizeof(buffer) && writeExactly(client, buffer, sizeof(buffer));
  }

  bool sendEmptyResponse(WiFiClient& client) {
    return writeResponseHeader(client, 0);
  }

  bool readInitialCommandPrime(
      WiFiClient& client,
      const RequestHeader& header,
      Command* commandBuffer,
      size_t& initialCommandCount) {
    initialCommandCount =
      min(commandIngressBatchCount, static_cast<size_t>(header.commandSampleCount));

    return readExactly(
      client,
      reinterpret_cast<uint8_t*>(commandBuffer),
      initialCommandCount * supportedCommandSampleBytes,
      "initial command prime");
  }

  bool readCommandIngress(
      WiFiClient& client,
      uint32_t expectedCommandCount,
      uint32_t& receivedCommandCount,
      Command* commandBuffer) {
    if (receivedCommandCount >= expectedCommandCount) {
      return true;
    }

    const size_t writableCommandCount =
      experimentRunner->getWritableCommandCount();

    if (writableCommandCount == 0) {
      return true;
    }

    const int availableByteCount = client.available();

    if (availableByteCount <= 0) {
      return true;
    }

    const size_t expectedCommandRemainder =
      static_cast<size_t>(expectedCommandCount - receivedCommandCount);
    const size_t availableCommandCount =
      static_cast<size_t>(availableByteCount) / supportedCommandSampleBytes;
    const size_t requestedCommandCount =
      min(
        commandIngressBatchCount,
        min(
          writableCommandCount,
          min(expectedCommandRemainder, availableCommandCount)));

    if (requestedCommandCount == 0) {
      return true;
    }

    if (!readExactly(
          client,
          reinterpret_cast<uint8_t*>(commandBuffer),
          requestedCommandCount * supportedCommandSampleBytes,
          "stream command ingress")) {
      return false;
    }

    const size_t acceptedCommandCount =
      experimentRunner->pushCommands(commandBuffer, requestedCommandCount);

    if (acceptedCommandCount != requestedCommandCount) {
      return false;
    }

    receivedCommandCount += static_cast<uint32_t>(acceptedCommandCount);
    return true;
  }

  bool sendReadableResults(
      WiFiClient& client,
      uint32_t expectedResultCount,
      uint32_t& sentResultCount) {
    if (sentResultCount >= expectedResultCount) {
      return true;
    }

    const size_t resultCount =
      min(
        resultBatchSampleCount,
        min(
          experimentRunner->getReadableResultCount(),
          static_cast<size_t>(expectedResultCount - sentResultCount)));

    if (resultCount == 0) {
      return true;
    }

    uint8_t writeBuffer[resultBatchSampleCount * serializedResultSize];
    size_t bufferOffset = 0;

    for (size_t index = 0; index < resultCount; index++) {
      Sample sample;

      if (!experimentRunner->popResult(sample)) {
        return false;
      }

      const size_t serializedByteCount =
        ResultCodec::serializeResult(writeBuffer + bufferOffset, sample);

      if (serializedByteCount != serializedResultSize) {
        return false;
      }

      bufferOffset += serializedByteCount;
    }

    if (!writeExactly(client, writeBuffer, bufferOffset)) {
      return false;
    }

    sentResultCount += static_cast<uint32_t>(resultCount);
    return true;
  }

  void abortRun(const char* reason) {
    experimentRunner->abort();
    FirmwareLog::instance().printf("[SYSID] transport abort: %s\n", reason);
  }

  bool streamAcquisition(
      WiFiClient& client,
      uint32_t expectedCommandCount,
      uint32_t receivedCommandCount) {
    Command commandBuffer[commandIngressBatchCount];
    uint32_t sentResultCount = 0;
    uint32_t lastProgressTimeMs = millis();

    while (sentResultCount < expectedCommandCount) {
      if (!client.connected()) {
        abortRun("TCP client disconnected");
        return false;
      }

      const uint32_t previousReceivedCommandCount = receivedCommandCount;
      const uint32_t previousSentResultCount = sentResultCount;

      if (!readCommandIngress(
            client,
            expectedCommandCount,
            receivedCommandCount,
            commandBuffer)) {
        abortRun("command ingress failed");
        return false;
      }

      if (!sendReadableResults(
            client,
            expectedCommandCount,
            sentResultCount)) {
        abortRun("result transmission failed");
        return false;
      }

      if (experimentRunner->isInvalid()) {
        FirmwareLog::instance().printf("[SYSID] runner invalid after sending %u/%u samples\n",
          static_cast<unsigned>(sentResultCount), static_cast<unsigned>(expectedCommandCount));
        return false;
      }

      if (receivedCommandCount != previousReceivedCommandCount ||
          sentResultCount != previousSentResultCount) {
        lastProgressTimeMs = millis();
      } else if (millis() - lastProgressTimeMs > clientTimeoutMs) {
        abortRun("stream progress timeout");
        return false;
      }

      delay(1);
    }

    return experimentRunner->isComplete();
  }

  void handleClient(WiFiClient& client) {
    client.setNoDelay(true);

    RequestHeader requestHeader;

    if (!readRequestHeader(client, requestHeader)) {
      abortRun("request header read failed");
      discardAvailableInput(client);
      sendEmptyResponse(client);
      return;
    }

    FirmwareLog::instance().printf(
      "[SYSID] request header magic=%08lx version=%u command_bytes=%u samples=%lu endian=%08lx schema=%08lx\n",
      static_cast<unsigned long>(requestHeader.magic), requestHeader.version,
      requestHeader.commandSampleBytes, static_cast<unsigned long>(requestHeader.commandSampleCount),
      static_cast<unsigned long>(requestHeader.endianMarker), static_cast<unsigned long>(requestHeader.schemaId));
    if (!isValidRequestHeader(requestHeader)) {
      abortRun("invalid request header");
      discardAvailableInput(client);
      sendEmptyResponse(client);
      return;
    }

    Command commandBuffer[commandIngressBatchCount];
    size_t initialCommandCount = 0;

    if (!readInitialCommandPrime(
          client,
          requestHeader,
          commandBuffer,
          initialCommandCount)) {
      abortRun("initial command prime failed");
      discardAvailableInput(client);
      sendEmptyResponse(client);
      return;
    }

    if (!experimentRunner->start(
          commandBuffer,
          initialCommandCount,
          requestHeader.commandSampleCount)) {
      abortRun("runner refused start");
      sendEmptyResponse(client);
      return;
    }

    if (!writeResponseHeader(client, requestHeader.commandSampleCount)) {
      abortRun("response header write failed");
      return;
    }

    streamAcquisition(
      client,
      requestHeader.commandSampleCount,
      static_cast<uint32_t>(initialCommandCount));
  }

  void handleWifiEvent(WifiTcpServerEvent event) {
    if (event == WifiTcpServerEvent::disconnected) {
      abortRun("Wi-Fi disconnected");
    }
  }
};

template <typename Runner, typename ResultCodec>
constexpr uint32_t OpenLoopCommandServer<Runner, ResultCodec>::clientTimeoutMs;

template <typename Runner, typename ResultCodec>
constexpr uint32_t OpenLoopCommandServer<Runner, ResultCodec>::requestMagic;

template <typename Runner, typename ResultCodec>
constexpr uint32_t OpenLoopCommandServer<Runner, ResultCodec>::responseMagic;

template <typename Runner, typename ResultCodec>
constexpr uint16_t OpenLoopCommandServer<Runner, ResultCodec>::protocolVersion;

template <typename Runner, typename ResultCodec>
constexpr uint16_t OpenLoopCommandServer<
  Runner,
  ResultCodec>::supportedCommandSampleBytes;

template <typename Runner, typename ResultCodec>
constexpr uint32_t OpenLoopCommandServer<Runner, ResultCodec>::endianMarker;

template <typename Runner, typename ResultCodec>
constexpr uint32_t OpenLoopCommandServer<Runner, ResultCodec>::schemaId;

template <typename Runner, typename ResultCodec>
constexpr size_t OpenLoopCommandServer<Runner, ResultCodec>::requestHeaderSize;

template <typename Runner, typename ResultCodec>
constexpr size_t OpenLoopCommandServer<Runner, ResultCodec>::responseHeaderSize;

template <typename Runner, typename ResultCodec>
constexpr size_t OpenLoopCommandServer<
  Runner,
  ResultCodec>::commandIngressBatchCount;

template <typename Runner, typename ResultCodec>
constexpr size_t OpenLoopCommandServer<
  Runner,
  ResultCodec>::resultBatchSampleCount;

template <typename Runner, typename ResultCodec>
constexpr size_t OpenLoopCommandServer<Runner, ResultCodec>::serializedResultSize;
