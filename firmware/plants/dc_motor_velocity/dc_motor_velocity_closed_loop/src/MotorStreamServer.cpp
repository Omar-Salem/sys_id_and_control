#include "MotorStreamServer.h"

#include <cstring>

constexpr uint32_t MotorStreamServer::requestMagic;
constexpr uint32_t MotorStreamServer::responseMagic;
constexpr uint32_t MotorStreamServer::errorMagic;
constexpr uint32_t MotorStreamServer::endianMarker;
constexpr uint32_t MotorStreamServer::schemaId;
constexpr uint16_t MotorStreamServer::protocolVersion;
constexpr uint32_t MotorStreamServer::clientTimeoutMs;
constexpr size_t MotorStreamServer::requestHeaderSize;
constexpr size_t MotorStreamServer::responseHeaderSize;
constexpr size_t MotorStreamServer::runConfigSize;
constexpr size_t MotorStreamServer::serializedResultSize;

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

bool MotorStreamServer::readExactly(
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

bool MotorStreamServer::writeExactly(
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

bool MotorStreamServer::readRequestHeader(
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

bool MotorStreamServer::isValidRequestHeader(
    const RequestHeader& header) const {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.configBytes == runConfigSize &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

bool MotorStreamServer::readReference(
    WiFiClient& client,
    float& reference) {
  uint8_t buffer[runConfigSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;
  reference = readValue<float>(buffer, offset);

  return offset == sizeof(buffer);
}

bool MotorStreamServer::writeHeader(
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

bool MotorStreamServer::writeResponseHeader(
    WiFiClient& client,
    uint32_t resultSampleCount) {
  return writeHeader(
    client,
    responseMagic,
    static_cast<uint16_t>(serializedResultSize),
    resultSampleCount);
}

bool MotorStreamServer::writeErrorHeader(
    WiFiClient& client) {
  return writeHeader(client, errorMagic, uint16_t{1}, 0);
}

size_t MotorStreamServer::serializeSample(
    uint8_t* buffer,
    const MotorController::Telemetry& sample) const {
  size_t offset = 0;

  writeValue(buffer, offset, sample.timestampUs);
  writeValue(buffer, offset, sample.measurementValue);
  writeValue(buffer, offset, sample.reference);
  writeValue(buffer, offset, sample.pwmCommand);

  return offset;
}

bool MotorStreamServer::sendRunSamples(WiFiClient& client) {
  if (!writeResponseHeader(client, 0)) {
    motorController->stop();
    return false;
  }

  uint8_t writeBuffer[serializedResultSize];
  uint32_t lastTimestampUs = 0;

  while (client.connected()) {
    applyPendingReferenceUpdates(client);

    if (!client.connected()) {
      motorController->stop();
      return false;
    }

    const auto sample = motorController->readTelemetry();
    if (sample.timingFault) {
      motorController->stop();
      client.stop();
      return false;
    }
    if (sample.timestampUs == lastTimestampUs) {
      delay(1);
      continue;
    }
    lastTimestampUs = sample.timestampUs;
    const size_t byteCount = serializeSample(writeBuffer, sample);

    if (!writeExactly(client, writeBuffer, byteCount)) {
      motorController->stop();
      return false;
    }

    delay(10);
  }

  motorController->stop();
  return false;
}

void MotorStreamServer::applyPendingReferenceUpdates(
    WiFiClient& client) {
  uint8_t referenceBytes[sizeof(float)];

  while (client.available() >= static_cast<int>(sizeof(referenceBytes))) {
    const int readByteCount = client.read(referenceBytes, sizeof(referenceBytes));

    if (readByteCount != static_cast<int>(sizeof(referenceBytes))) {
      return;
    }

    float newReference = 0.0f;
    std::memcpy(&newReference, referenceBytes, sizeof(newReference));
    if (!motorController->setReference(newReference)) client.stop();
  }
}

void MotorStreamServer::handleClient(WiFiClient& client) {
  if (motorController == nullptr) {
    return;
  }

  client.setNoDelay(true);

  RequestHeader header;
  if (!readRequestHeader(client, header)) {
    motorController->stop();
    return;
  }

  if (!isValidRequestHeader(header)) {
    writeErrorHeader(client);
    return;
  }

  float reference = 0.0f;
  if (!readReference(client, reference)) {
    motorController->stop();
    writeErrorHeader(client);
    return;
  }

  if (!motorController->setReference(reference)) {
    writeErrorHeader(client);
    return;
  }

  sendRunSamples(client);
  motorController->stop();
}

void MotorStreamServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    MotorController& controller) {
  motorController = &controller;
  tcpServer.begin(serverConfig, connectionTimeoutMs);
}

void MotorStreamServer::poll() {
  tcpServer.poll();

  WiFiClient client = tcpServer.available();
  if (!client) {
    return;
  }

  handleClient(client);
  client.stop();
}
