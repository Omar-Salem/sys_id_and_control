#pragma once

#include <Arduino.h>
#include <cerrno>
#include <array>
#include <sys/socket.h>
#include "FirmwareLog.h"

#include "OpenLoopBinary.h"
#include <FirmwareIdentity.h>
static_assert(sizeof(firmwareBuildFingerprint)==65, "SHA-256 identity must contain 64 ASCII bytes");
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
  static constexpr uint32_t transportLogIntervalMs = 1000;
  using RequestHeader = OpenLoopBinary::RequestHeader;
  static constexpr uint16_t supportedCommandSampleBytes = sizeof(Command);
  static constexpr size_t commandIngressBatchCount =
    OPEN_LOOP_COMMAND_INGRESS_BATCH_COUNT;
  static constexpr size_t resultBatchSampleCount = 32;
  static constexpr size_t serializedResultSize =
    ResultCodec::serializedResultSize;

  static_assert(
    serializedResultSize <= UINT16_MAX,
    "serialized response sample size must fit in response header");

  WifiTcpServer tcpServer;
  Runner* experimentRunner = nullptr;
  uint32_t writeCallCount = 0;
  uint64_t totalWriteTimeUs = 0;
  uint32_t maxWriteTimeUs = 0;
  uint32_t blockedWriteCount = 0;
  uint32_t lastSuccessfulWriteMs = 0;
  int lastWriteError = 0;

  uint32_t maxWriteStartMs = 0;
  uint32_t lastIngressMs = 0;
  uint32_t ingressedCommandCount = 0;
  uint32_t maxPollGapMs = 0;
  uint32_t maxPollGapAtMs = 0;
  uint8_t pendingResults[resultBatchSampleCount * serializedResultSize];
  size_t pendingResultBytes = 0;
  size_t pendingResultOffset = 0;
  size_t pendingResultCount = 0;

  void logTransport(WiFiClient& client) {
    FirmwareLog::instance().printf(
      "[SYSID] transport uptime_ms=%lu wifi_status=%d rssi_dbm=%ld tcp_connected=%d queued_results=%u write_calls=%lu write_total_us=%llu write_max_us=%lu\n",
      static_cast<unsigned long>(millis()), static_cast<int>(WiFi.status()),
      static_cast<long>(WiFi.RSSI()), client.connected(),
      static_cast<unsigned>(experimentRunner->getReadableResultCount()),
      static_cast<unsigned long>(writeCallCount),
      static_cast<unsigned long long>(totalWriteTimeUs),
      static_cast<unsigned long>(maxWriteTimeUs));
    FirmwareLog::instance().printf(
      "[SYSID] timing uptime_ms=%lu write_max_start_ms=%lu last_ingress_ms=%lu ingressed_commands=%lu writable_commands=%u poll_gap_max_ms=%lu poll_gap_at_ms=%lu\n",
      static_cast<unsigned long>(millis()),
      static_cast<unsigned long>(maxWriteStartMs),
      static_cast<unsigned long>(lastIngressMs),
      static_cast<unsigned long>(ingressedCommandCount),
      static_cast<unsigned>(experimentRunner->getWritableCommandCount()),
      static_cast<unsigned long>(maxPollGapMs),
      static_cast<unsigned long>(maxPollGapAtMs));
    FirmwareLog::instance().printf(
      "[SYSID] result_send uptime_ms=%lu last_success_ms=%lu blocked_writes=%lu last_errno=%d pending_bytes=%u pending_offset=%u\n",
      static_cast<unsigned long>(millis()),
      static_cast<unsigned long>(lastSuccessfulWriteMs),
      static_cast<unsigned long>(blockedWriteCount), lastWriteError,
      static_cast<unsigned>(pendingResultBytes),
      static_cast<unsigned>(pendingResultOffset));
  }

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

      const uint32_t writeStartMs = millis();
      const uint32_t writeStartUs = micros();
      const size_t writtenByteCount =
        client.write(buffer + totalWritten, byteCount - totalWritten);
      const uint32_t writeTimeUs = micros() - writeStartUs;
      ++writeCallCount;
      totalWriteTimeUs += writeTimeUs;
      if (writeTimeUs > maxWriteTimeUs) {
        maxWriteTimeUs = writeTimeUs;
        maxWriteStartMs = writeStartMs;
      }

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
    uint8_t buffer[OpenLoopBinary::requestHeaderSize];
    if (!readExactly(client, buffer, sizeof(buffer), "request header")) {
      return false;
    }
    header = OpenLoopBinary::decodeRequestHeader(buffer);
    return true;
  }

  bool writeResponseHeader(
      WiFiClient& client,
      uint32_t resultCount) {
    uint8_t buffer[OpenLoopBinary::responseHeaderSize];
    const size_t encodedSize = OpenLoopBinary::encodeResponseHeader(
      buffer, serializedResultSize, resultCount, ResultCodec::schemaId);
    return encodedSize == sizeof(buffer) && writeExactly(client, buffer, sizeof(buffer));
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
    lastIngressMs = millis();
    ingressedCommandCount = receivedCommandCount;
    return true;
  }

  bool sendReadableResults(
      WiFiClient& client,
      uint32_t expectedResultCount,
      uint32_t receivedCommandCount,
      uint32_t& sentResultCount) {
    if (pendingResultBytes == 0) {
      const size_t count = min(resultBatchSampleCount,
        min(static_cast<size_t>(receivedCommandCount-sentResultCount),
            static_cast<size_t>(expectedResultCount-sentResultCount)));
      if (count == 0 || experimentRunner->getReadableResultCount() < count) return true;
      for (size_t index = 0; index < count; ++index) {
        Sample sample;
        if (!experimentRunner->popResult(sample)) return false;
        const size_t bytes = ResultCodec::serializeResult(pendingResults+pendingResultBytes,sample);
        if (bytes != serializedResultSize) return false;
        pendingResultBytes += bytes;
      }
      pendingResultCount = count;
      pendingResultOffset = 0;
    }

    // A blocking WiFiClient::write can starve command ingress for a second.
    // Preserve a partial batch and return to the same ingress loop when busy.
    const uint32_t startUs = micros();
    const int written = ::send(client.fd(),pendingResults+pendingResultOffset,
      pendingResultBytes-pendingResultOffset,MSG_DONTWAIT);
    lastWriteError = written < 0 ? errno : 0;
    const uint32_t durationUs = micros()-startUs;
    ++writeCallCount;
    totalWriteTimeUs += durationUs;
    if (durationUs > maxWriteTimeUs) {
      maxWriteTimeUs = durationUs;
      maxWriteStartMs = millis();
    }
    if (written < 0) {
      const bool retryable = lastWriteError == EAGAIN ||
        lastWriteError == EWOULDBLOCK || lastWriteError == EINTR;
      if (retryable) ++blockedWriteCount;
      return retryable;
    }
    if (written == 0) return false;
    lastSuccessfulWriteMs = millis();
    pendingResultOffset += static_cast<size_t>(written);
    if (pendingResultOffset == pendingResultBytes) {
      sentResultCount += static_cast<uint32_t>(pendingResultCount);
      pendingResultBytes = 0;
      pendingResultOffset = 0;
      pendingResultCount = 0;
    }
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
    uint32_t lastTransportLogTimeMs = millis();
    ingressedCommandCount = receivedCommandCount;
    lastIngressMs = millis();
    uint32_t previousPollMs = millis();
    logTransport(client);

    while (sentResultCount < expectedCommandCount) {
      const uint32_t pollMs = millis();
      const uint32_t pollGapMs = pollMs - previousPollMs;
      if (pollGapMs > maxPollGapMs) {
        maxPollGapMs = pollGapMs;
        maxPollGapAtMs = pollMs;
      }
      previousPollMs = pollMs;
      if (millis() - lastTransportLogTimeMs >= transportLogIntervalMs) {
        logTransport(client);
        lastTransportLogTimeMs = millis();
      }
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
            receivedCommandCount,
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

  bool writeHandshake(WiFiClient& client) {
    static constexpr uint8_t channelContract[] = {OPEN_LOOP_CHANNEL_CONTRACT_BYTES};
    static_assert(sizeof(channelContract) <= UINT16_MAX,
      "channel contract must fit in handshake length");
    uint8_t buffer[OpenLoopBinary::handshakeHeaderSize];
    const size_t encodedSize = OpenLoopBinary::encodeHandshakeHeader(
      buffer, supportedCommandSampleBytes, serializedResultSize,
      sizeof(channelContract), Runner::samplingPeriodUs);
    return encodedSize == sizeof(buffer) && writeExactly(client, buffer, sizeof(buffer)) &&
      writeExactly(client, channelContract, sizeof(channelContract)) &&
      writeExactly(client, reinterpret_cast<const uint8_t*>(firmwareBuildFingerprint),
        sizeof(firmwareBuildFingerprint)-1);
  }

  void handleClient(WiFiClient& client) {
    pendingResultBytes = 0;
    pendingResultOffset = 0;
    pendingResultCount = 0;
    writeCallCount = 0;
    totalWriteTimeUs = 0;
    maxWriteTimeUs = 0;
    blockedWriteCount = 0;
    lastSuccessfulWriteMs = 0;
    lastWriteError = 0;
    maxWriteStartMs = 0;
    lastIngressMs = 0;
    ingressedCommandCount = 0;
    maxPollGapMs = 0;
    maxPollGapAtMs = 0;
    client.setNoDelay(true);
    if (!writeHandshake(client)) {
      return;
    }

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
    if (!OpenLoopBinary::isValidRequestHeader(
          requestHeader, supportedCommandSampleBytes, ResultCodec::schemaId)) {
      abortRun("invalid request header");
      discardAvailableInput(client);
      sendEmptyResponse(client);
      return;
    }

    experimentRunner->abort();
    std::array<uint8_t,Runner::maximumCalibrationSize> calibration;
    if (requestHeader.calibrationByteCount>calibration.size() ||
        !readExactly(client,calibration.data(),requestHeader.calibrationByteCount,"input calibration") ||
        !experimentRunner->configureInput(calibration.data(),requestHeader.calibrationByteCount,requestHeader.commandSampleCount)) {
      abortRun("invalid input calibration");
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
    logTransport(client);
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
constexpr uint16_t OpenLoopCommandServer<
  Runner,
  ResultCodec>::supportedCommandSampleBytes;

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
