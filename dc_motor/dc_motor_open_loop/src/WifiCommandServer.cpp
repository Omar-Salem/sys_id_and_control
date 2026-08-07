#include "WifiCommandServer.h"

#include <cstring>

constexpr uint32_t WifiCommandServer::clientTimeoutMs;
constexpr uint32_t WifiCommandServer::requestMagic;
constexpr uint32_t WifiCommandServer::responseMagic;
constexpr uint16_t WifiCommandServer::protocolVersion;
constexpr uint16_t WifiCommandServer::supportedCommandSampleBytes;
constexpr uint32_t WifiCommandServer::endianMarker;
constexpr uint32_t WifiCommandServer::schemaId;
constexpr size_t WifiCommandServer::requestHeaderSize;
constexpr size_t WifiCommandServer::responseHeaderSize;
constexpr size_t WifiCommandServer::commandIngressBatchCount;
constexpr size_t WifiCommandServer::resultBatchSampleCount;
constexpr size_t WifiCommandServer::serializedResultSize;

WifiCommandServer::WifiCommandServer() = default;

bool WifiCommandServer::readExactly(
    WiFiClient& client,
    uint8_t* buffer,
    size_t byteCount) {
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
      if (!client.connected()) {
        return false;
      }

      if (millis() - lastDataTimeMs > clientTimeoutMs) {
        return false;
      }

      delay(1);
    }
  }

  return true;
}

bool WifiCommandServer::writeExactly(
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

void WifiCommandServer::discardAvailableInput(WiFiClient& client) {
  while (client.available() > 0) {
    client.read();
  }
}

uint16_t WifiCommandServer::decodeUint16(const uint8_t* buffer) const {
  uint16_t value = 0;

  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    value |= static_cast<uint16_t>(buffer[byteIndex]) << (8 * byteIndex);
  }

  return value;
}

uint32_t WifiCommandServer::decodeUint32(const uint8_t* buffer) const {
  uint32_t value = 0;

  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    value |= static_cast<uint32_t>(buffer[byteIndex]) << (8 * byteIndex);
  }

  return value;
}

size_t WifiCommandServer::encodeUint16(
    uint8_t* buffer,
    size_t offset,
    uint16_t value) const {
  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    buffer[offset + byteIndex] =
      static_cast<uint8_t>((value >> (8 * byteIndex)) & 0xFF);
  }

  return offset + sizeof(value);
}

size_t WifiCommandServer::encodeUint32(
    uint8_t* buffer,
    size_t offset,
    uint32_t value) const {
  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    buffer[offset + byteIndex] =
      static_cast<uint8_t>((value >> (8 * byteIndex)) & 0xFF);
  }

  return offset + sizeof(value);
}

bool WifiCommandServer::readRequestHeader(
    WiFiClient& client,
    RequestHeader& header) {
  uint8_t buffer[requestHeaderSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;

  header.magic = decodeUint32(buffer + offset);
  offset += sizeof(header.magic);
  header.version = decodeUint16(buffer + offset);
  offset += sizeof(header.version);
  header.commandSampleBytes = decodeUint16(buffer + offset);
  offset += sizeof(header.commandSampleBytes);
  header.commandSampleCount = decodeUint32(buffer + offset);
  offset += sizeof(header.commandSampleCount);
  header.endianMarker = decodeUint32(buffer + offset);
  offset += sizeof(header.endianMarker);
  header.schemaId = decodeUint32(buffer + offset);
  offset += sizeof(header.schemaId);

  return true;
}

bool WifiCommandServer::isValidRequestHeader(
    const RequestHeader& header) const {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.commandSampleBytes == supportedCommandSampleBytes &&
    header.commandSampleCount > 0 &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

void WifiCommandServer::printRejectedRequestHeader(
    const RequestHeader& header) const {
  Serial.print("rejected request header: magic=0x");
  Serial.print(header.magic, HEX);
  Serial.print(" version=");
  Serial.print(header.version);
  Serial.print(" commandSampleBytes=");
  Serial.print(header.commandSampleBytes);
  Serial.print(" commandSampleCount=");
  Serial.print(header.commandSampleCount);
  Serial.print(" endianMarker=0x");
  Serial.print(header.endianMarker, HEX);
  Serial.print(" schemaId=0x");
  Serial.println(header.schemaId, HEX);
}

bool WifiCommandServer::writeResponseHeader(
    WiFiClient& client,
    uint32_t resultCount) {
  uint8_t buffer[responseHeaderSize];
  size_t offset = 0;

  offset = encodeUint32(buffer, offset, responseMagic);
  offset = encodeUint16(buffer, offset, protocolVersion);
  offset = encodeUint16(
    buffer,
    offset,
    static_cast<uint16_t>(serializedResultSize));
  offset = encodeUint32(buffer, offset, resultCount);
  offset = encodeUint32(buffer, offset, endianMarker);
  offset = encodeUint32(buffer, offset, schemaId);

  return writeExactly(client, buffer, sizeof(buffer));
}

size_t WifiCommandServer::serializeResult(
    uint8_t* buffer,
    const ExperimentRunner::Sample& sample) {
  size_t offset = 0;

  offset = encodeUint32(buffer, offset, sample.timestampUs);
  buffer[offset] = sample.motorCommand;
  offset += sizeof(sample.motorCommand);

  uint32_t rawVelocity = 0;
  std::memcpy(&rawVelocity, &sample.velocityRadPerSec, sizeof(rawVelocity));
  offset = encodeUint32(buffer, offset, rawVelocity);

  uint32_t rawPosition = 0;
  std::memcpy(&rawPosition, &sample.positionRad, sizeof(rawPosition));
  offset = encodeUint32(buffer, offset, rawPosition);

  return offset;
}

bool WifiCommandServer::sendEmptyResponse(WiFiClient& client) {
  return writeResponseHeader(client, 0);
}

bool WifiCommandServer::readInitialCommandPrime(
    WiFiClient& client,
    const RequestHeader& header,
    uint8_t* commandBuffer,
    size_t& initialCommandCount) {
  initialCommandCount =
    min(commandIngressBatchCount, static_cast<size_t>(header.commandSampleCount));

  return readExactly(
    client,
    commandBuffer,
    initialCommandCount * header.commandSampleBytes);
}

bool WifiCommandServer::readCommandIngress(
    WiFiClient& client,
    uint32_t expectedCommandCount,
    uint32_t& receivedCommandCount,
    uint8_t* commandBuffer) {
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

  const int readByteCount =
    client.read(commandBuffer, requestedCommandCount);

  if (readByteCount < 0) {
    return false;
  }

  if (readByteCount == 0) {
    return true;
  }

  const size_t acceptedCommandCount = experimentRunner->pushCommands(
    commandBuffer,
    static_cast<size_t>(readByteCount));

  if (acceptedCommandCount != static_cast<size_t>(readByteCount)) {
    return false;
  }

  receivedCommandCount += static_cast<uint32_t>(acceptedCommandCount);
  return true;
}

bool WifiCommandServer::sendReadableResults(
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
    ExperimentRunner::Sample sample;

    if (!experimentRunner->popResult(sample)) {
      return false;
    }

    const size_t serializedByteCount =
      serializeResult(writeBuffer + bufferOffset, sample);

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

bool WifiCommandServer::streamAcquisition(
    WiFiClient& client,
    uint32_t expectedCommandCount,
    uint32_t receivedCommandCount) {
  uint8_t commandBuffer[commandIngressBatchCount];
  uint32_t sentResultCount = 0;
  uint32_t lastProgressTimeMs = millis();

  while (sentResultCount < expectedCommandCount) {
    if (!client.connected()) {
      experimentRunner->abort();
      return false;
    }

    const uint32_t previousReceivedCommandCount = receivedCommandCount;
    const uint32_t previousSentResultCount = sentResultCount;

    if (!readCommandIngress(
          client,
          expectedCommandCount,
          receivedCommandCount,
          commandBuffer)) {
      experimentRunner->abort();
      return false;
    }

    if (!sendReadableResults(
          client,
          expectedCommandCount,
          sentResultCount)) {
      experimentRunner->abort();
      return false;
    }

    if (experimentRunner->isInvalid()) {
      return false;
    }

    if (receivedCommandCount != previousReceivedCommandCount ||
        sentResultCount != previousSentResultCount) {
      lastProgressTimeMs = millis();
    } else if (millis() - lastProgressTimeMs > clientTimeoutMs) {
      experimentRunner->abort();
      return false;
    }

    delay(1);
  }

  return experimentRunner->isComplete();
}

void WifiCommandServer::handleClient(WiFiClient& client) {
  client.setNoDelay(true);

  RequestHeader requestHeader;

  if (!readRequestHeader(client, requestHeader)) {
    experimentRunner->abort();
    discardAvailableInput(client);
    sendEmptyResponse(client);
    return;
  }

  if (!isValidRequestHeader(requestHeader)) {
    experimentRunner->abort();
    discardAvailableInput(client);
    printRejectedRequestHeader(requestHeader);
    sendEmptyResponse(client);
    return;
  }

  uint8_t commandBuffer[commandIngressBatchCount];
  size_t initialCommandCount = 0;

  if (!readInitialCommandPrime(
        client,
        requestHeader,
        commandBuffer,
        initialCommandCount)) {
    experimentRunner->abort();
    discardAvailableInput(client);
    sendEmptyResponse(client);
    return;
  }

  if (!experimentRunner->start(
        commandBuffer,
        initialCommandCount,
        requestHeader.commandSampleCount)) {
    experimentRunner->abort();
    sendEmptyResponse(client);
    return;
  }

  if (!writeResponseHeader(client, requestHeader.commandSampleCount)) {
    experimentRunner->abort();
    return;
  }

  streamAcquisition(
    client,
    requestHeader.commandSampleCount,
    static_cast<uint32_t>(initialCommandCount));
}

void WifiCommandServer::printConnectionInfo() const {
  Serial.print("MCU hostname: ");
  Serial.println(tcpServer.getHostname());
  Serial.print("MCU MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.print("MCU IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("TCP command server listening on port ");
  Serial.println(tcpServer.getPort());
}

void WifiCommandServer::handleWifiEvent(WifiTcpServerEvent event) {
  if (event == WifiTcpServerEvent::connected) {
    printConnectionInfo();
    return;
  }

  if (event == WifiTcpServerEvent::disconnected) {
    Serial.print("WiFi disconnected, status: ");
    Serial.println(static_cast<int>(WiFi.status()));
    experimentRunner->abort();
    return;
  }

  if (event == WifiTcpServerEvent::connectionTimeout) {
    Serial.print("WiFi connection timed out, status: ");
    Serial.println(static_cast<int>(WiFi.status()));
  }
}

void WifiCommandServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    ExperimentRunner& runner) {
  experimentRunner = &runner;
  tcpServer.begin(serverConfig, connectionTimeoutMs);
}

void WifiCommandServer::poll() {
  handleWifiEvent(tcpServer.poll());

  if (!tcpServer.isConnected()) {
    return;
  }

  WiFiClient client = tcpServer.available();

  if (!client) {
    return;
  }

  handleClient(client);
  client.stop();
}
