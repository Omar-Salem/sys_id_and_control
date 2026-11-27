#include "AngleStreamServer.h"

#include <cstring>

constexpr uint32_t AngleStreamServer::requestMagic;
constexpr uint32_t AngleStreamServer::responseMagic;
constexpr uint32_t AngleStreamServer::errorMagic;
constexpr uint32_t AngleStreamServer::endianMarker;
constexpr uint32_t AngleStreamServer::schemaId;
constexpr uint16_t AngleStreamServer::protocolVersion;
constexpr uint32_t AngleStreamServer::clientTimeoutMs;
constexpr size_t AngleStreamServer::requestHeaderSize;
constexpr size_t AngleStreamServer::responseHeaderSize;
constexpr size_t AngleStreamServer::runConfigSize;
constexpr size_t AngleStreamServer::serializedResultSize;

namespace {
template <typename T>
T readValue(const uint8_t* buffer, size_t& offset) {
  T value{};
  std::memcpy(&value, buffer + offset, sizeof(T));
  offset += sizeof(T);
  return value;
}

template <typename T>
void writeValue(uint8_t* buffer, size_t& offset, const T& value) {
  std::memcpy(buffer + offset, &value, sizeof(T));
  offset += sizeof(T);
}
}

bool AngleStreamServer::readExactly(
    WiFiClient& client,
    uint8_t* buffer,
    size_t byteCount) {
  size_t totalRead = 0;
  uint32_t lastDataTimeMs = millis();

  while (totalRead < byteCount) {
    const int availableByteCount = client.available();

    if (availableByteCount > 0) {
      const size_t readLimit =
        min(static_cast<size_t>(availableByteCount), byteCount - totalRead);
      const int readByteCount = client.read(buffer + totalRead, readLimit);

      if (readByteCount > 0) {
        totalRead += static_cast<size_t>(readByteCount);
        lastDataTimeMs = millis();
      }
    } else {
      if (!client.connected() ||
          millis() - lastDataTimeMs > clientTimeoutMs) {
        return false;
      }

      delay(1);
    }
  }

  return true;
}

bool AngleStreamServer::writeExactly(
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
      continue;
    }

    if (millis() - lastWriteTimeMs > clientTimeoutMs) {
      return false;
    }

    delay(1);
  }

  return true;
}

bool AngleStreamServer::readRequestHeader(
    WiFiClient& client,
    RequestHeader& header) {
  uint8_t buffer[requestHeaderSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;

  header.magic = readValue<uint32_t>(buffer, offset);
  header.version = readValue<uint16_t>(buffer, offset);
  header.configBytes = readValue<uint16_t>(buffer, offset);
  header.reserved = readValue<uint32_t>(buffer, offset);
  header.endianMarker = readValue<uint32_t>(buffer, offset);
  header.schemaId = readValue<uint32_t>(buffer, offset);

  return offset == sizeof(buffer);
}

bool AngleStreamServer::isValidRequestHeader(
    const RequestHeader& header) const {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.configBytes == runConfigSize &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

bool AngleStreamServer::readReference(
    WiFiClient& client,
    float& referenceRadians) {
  uint8_t buffer[runConfigSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;
  referenceRadians = readValue<float>(buffer, offset);

  return offset == sizeof(buffer);
}

bool AngleStreamServer::writeHeader(
    WiFiClient& client,
    uint32_t magic,
    uint16_t sampleBytesOrStatus,
    uint32_t resultSampleCount) {
  uint8_t buffer[responseHeaderSize];
  size_t offset = 0;

  writeValue(buffer, offset, magic);
  writeValue(buffer, offset, protocolVersion);
  writeValue(buffer, offset, sampleBytesOrStatus);
  writeValue(buffer, offset, resultSampleCount);
  writeValue(buffer, offset, endianMarker);
  writeValue(buffer, offset, schemaId);

  if (offset != sizeof(buffer)) {
    return false;
  }

  return writeExactly(client, buffer, sizeof(buffer));
}

bool AngleStreamServer::writeResponseHeader(
    WiFiClient& client,
    uint32_t resultSampleCount) {
  return writeHeader(
    client,
    responseMagic,
    static_cast<uint16_t>(serializedResultSize),
    resultSampleCount);
}

bool AngleStreamServer::writeErrorHeader(
    WiFiClient& client) {
  return writeHeader(client, errorMagic, uint16_t{1}, 0);
}

size_t AngleStreamServer::serializeSample(
    uint8_t* buffer,
    const AngleController::Sample& sample) const {
  return ResultSampleCodec<AngleController::Sample>::serializeResult(buffer, sample);
}

bool AngleStreamServer::sendRunSamples(WiFiClient& client) {
  if (!writeResponseHeader(client, 0)) {
    angleController->stop();
    return false;
  }

  uint8_t writeBuffer[serializedResultSize];

  while (client.connected()) {
    applyPendingReferenceUpdates(client);

    if (!client.connected()) {
      angleController->stop();
      return false;
    }

    AngleController::Sample sample{};
    if (!angleController->readSample(sample)) {
      angleController->stop();
      return false;
    }
    const size_t byteCount = serializeSample(writeBuffer, sample);

    if (!writeExactly(client, writeBuffer, byteCount)) {
      angleController->stop();
      return false;
    }
  }

  angleController->stop();
  return false;
}

void AngleStreamServer::applyPendingReferenceUpdates(
    WiFiClient& client) {
  uint8_t referenceBytes[sizeof(float)];

  while (client.available() >= static_cast<int>(sizeof(referenceBytes))) {
    const int readByteCount = client.read(referenceBytes, sizeof(referenceBytes));

    if (readByteCount != static_cast<int>(sizeof(referenceBytes))) {
      return;
    }

    float newReference = 0.0f;
    std::memcpy(&newReference, referenceBytes, sizeof(newReference));
    if (!angleController->setReference(newReference)) {
      angleController->stop();
      client.stop();
      return;
    }
  }
}

void AngleStreamServer::handleClient(WiFiClient& client) {
  if (angleController == nullptr) {
    return;
  }

  angleController->stop();
  client.setNoDelay(true);

  RequestHeader header;
  if (!readRequestHeader(client, header)) {
    angleController->stop();
    return;
  }

  if (!isValidRequestHeader(header)) {
    writeErrorHeader(client);
    return;
  }

  float referenceRadians = 0.0f;
  if (!readReference(client, referenceRadians)) {
    angleController->stop();
    writeErrorHeader(client);
    return;
  }

  if (!angleController->start(referenceRadians)) {
    angleController->stop();
    writeErrorHeader(client);
    return;
  }

  sendRunSamples(client);
  angleController->stop();
}

void AngleStreamServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    AngleController& controller) {
  angleController = &controller;
  tcpServer.begin(serverConfig, connectionTimeoutMs);
}

void AngleStreamServer::poll() {
  tcpServer.poll();

  WiFiClient client = tcpServer.available();
  if (!client) {
    return;
  }

  handleClient(client);
  client.stop();
}
