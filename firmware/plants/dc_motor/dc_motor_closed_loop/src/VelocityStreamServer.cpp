#include "VelocityStreamServer.h"

#include <cstring>

constexpr uint32_t VelocityStreamServer::requestMagic;
constexpr uint32_t VelocityStreamServer::responseMagic;
constexpr uint32_t VelocityStreamServer::errorMagic;
constexpr uint32_t VelocityStreamServer::endianMarker;
constexpr uint32_t VelocityStreamServer::schemaId;
constexpr uint16_t VelocityStreamServer::protocolVersion;
constexpr uint32_t VelocityStreamServer::clientTimeoutMs;
constexpr size_t VelocityStreamServer::requestHeaderSize;
constexpr size_t VelocityStreamServer::responseHeaderSize;
constexpr size_t VelocityStreamServer::runConfigSize;
constexpr size_t VelocityStreamServer::serializedResultSize;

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

bool VelocityStreamServer::readExactly(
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

bool VelocityStreamServer::writeExactly(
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

bool VelocityStreamServer::readRequestHeader(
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

bool VelocityStreamServer::isValidRequestHeader(
    const RequestHeader& header) const {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.configBytes == runConfigSize &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

bool VelocityStreamServer::readReference(
    WiFiClient& client,
    float& referenceRadPerSec) {
  uint8_t buffer[runConfigSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;
  referenceRadPerSec = readValue<float>(buffer, offset);

  return offset == sizeof(buffer);
}

bool VelocityStreamServer::writeHeader(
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

bool VelocityStreamServer::writeResponseHeader(
    WiFiClient& client,
    uint32_t resultSampleCount) {
  return writeHeader(
    client,
    responseMagic,
    static_cast<uint16_t>(serializedResultSize),
    resultSampleCount);
}

bool VelocityStreamServer::writeErrorHeader(
    WiFiClient& client) {
  return writeHeader(client, errorMagic, uint16_t{1}, 0);
}

size_t VelocityStreamServer::serializeSample(
    uint8_t* buffer,
    float velocityRadPerSec) const {
  size_t offset = 0;

  writeValue(buffer, offset, velocityRadPerSec);

  return offset;
}

bool VelocityStreamServer::sendRunSamples(WiFiClient& client) {
  if (!writeResponseHeader(client, 0)) {
    velocityController->setReference(0.0f);
    return false;
  }

  uint8_t writeBuffer[serializedResultSize];

  while (client.connected()) {
    applyPendingReferenceUpdates(client);

    if (!client.connected()) {
      velocityController->setReference(0.0f);
      return false;
    }

    const float velocityRadPerSec = velocityController->readVelocity();
    const size_t byteCount = serializeSample(writeBuffer, velocityRadPerSec);

    if (!writeExactly(client, writeBuffer, byteCount)) {
      velocityController->setReference(0.0f);
      return false;
    }

    delay(10);
  }

  velocityController->setReference(0.0f);
  return false;
}

void VelocityStreamServer::applyPendingReferenceUpdates(
    WiFiClient& client) {
  uint8_t referenceBytes[sizeof(float)];

  while (client.available() >= static_cast<int>(sizeof(referenceBytes))) {
    const int readByteCount = client.read(referenceBytes, sizeof(referenceBytes));

    if (readByteCount != static_cast<int>(sizeof(referenceBytes))) {
      return;
    }

    float newReference = 0.0f;
    std::memcpy(&newReference, referenceBytes, sizeof(newReference));
    velocityController->setReference(newReference);
  }
}

void VelocityStreamServer::handleClient(WiFiClient& client) {
  if (velocityController == nullptr) {
    return;
  }

  client.setNoDelay(true);

  RequestHeader header;
  if (!readRequestHeader(client, header)) {
    velocityController->setReference(0.0f);
    return;
  }

  if (!isValidRequestHeader(header)) {
    writeErrorHeader(client);
    return;
  }

  float referenceRadPerSec = 0.0f;
  if (!readReference(client, referenceRadPerSec)) {
    velocityController->setReference(0.0f);
    writeErrorHeader(client);
    return;
  }

  velocityController->setReference(referenceRadPerSec);

  sendRunSamples(client);
  velocityController->setReference(0.0f);
}

void VelocityStreamServer::printTcpServerEvent(
    WifiTcpServerEvent event) const {
  if (event == WifiTcpServerEvent::connected) {
    Serial.print("Closed-loop server ready at ");
    Serial.print(WiFi.localIP());
    Serial.print(":");
    Serial.println(tcpServer.getPort());
    return;
  }

  if (event == WifiTcpServerEvent::disconnected) {
    Serial.println("WiFi disconnected");
    return;
  }

  if (event == WifiTcpServerEvent::connectionTimeout) {
    Serial.println("WiFi connection timed out");
  }
}

void VelocityStreamServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    VelocityController& controller) {
  velocityController = &controller;
  tcpServer.begin(serverConfig, connectionTimeoutMs);
}

void VelocityStreamServer::poll() {
  printTcpServerEvent(tcpServer.poll());

  WiFiClient client = tcpServer.available();
  if (!client) {
    return;
  }

  handleClient(client);
  client.stop();
}
