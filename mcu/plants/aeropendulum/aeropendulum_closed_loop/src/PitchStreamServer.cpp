#include "PitchStreamServer.h"

#include <cstring>

constexpr uint32_t PitchStreamServer::requestMagic;
constexpr uint32_t PitchStreamServer::responseMagic;
constexpr uint32_t PitchStreamServer::errorMagic;
constexpr uint32_t PitchStreamServer::endianMarker;
constexpr uint32_t PitchStreamServer::schemaId;
constexpr uint16_t PitchStreamServer::protocolVersion;
constexpr uint32_t PitchStreamServer::clientTimeoutMs;
constexpr size_t PitchStreamServer::requestHeaderSize;
constexpr size_t PitchStreamServer::responseHeaderSize;
constexpr size_t PitchStreamServer::runConfigSize;
constexpr size_t PitchStreamServer::serializedResultSize;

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

bool PitchStreamServer::readExactly(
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

bool PitchStreamServer::writeExactly(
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

bool PitchStreamServer::readRequestHeader(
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

bool PitchStreamServer::isValidRequestHeader(
    const RequestHeader& header) const {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.configBytes == runConfigSize &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

bool PitchStreamServer::readReference(
    WiFiClient& client,
    float& referencePitchRad) {
  uint8_t buffer[runConfigSize];

  if (!readExactly(client, buffer, sizeof(buffer))) {
    return false;
  }

  size_t offset = 0;
  referencePitchRad = readValue<float>(buffer, offset);

  return offset == sizeof(buffer);
}

bool PitchStreamServer::writeHeader(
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

bool PitchStreamServer::writeResponseHeader(
    WiFiClient& client,
    uint32_t resultSampleCount) {
  return writeHeader(
    client,
    responseMagic,
    static_cast<uint16_t>(serializedResultSize),
    resultSampleCount);
}

bool PitchStreamServer::writeErrorHeader(WiFiClient& client) {
  return writeHeader(client, errorMagic, uint16_t{1}, 0);
}

size_t PitchStreamServer::serializeSample(
    uint8_t* buffer,
    float pitchRad) const {
  size_t offset = 0;

  writeValue(buffer, offset, pitchRad);

  return offset;
}

bool PitchStreamServer::sendRunSamples(WiFiClient& client) {
  if (!writeResponseHeader(client, 0)) {
    pitchController->stop();
    return false;
  }

  uint8_t writeBuffer[serializedResultSize];

  while (client.connected()) {
    applyPendingReferenceUpdates(client);

    if (!client.connected()) {
      pitchController->stop();
      return false;
    }

    const float pitchRad = pitchController->readPitchRad();
    const size_t byteCount = serializeSample(writeBuffer, pitchRad);

    if (!writeExactly(client, writeBuffer, byteCount)) {
      pitchController->stop();
      return false;
    }

    delay(10);
  }

  pitchController->stop();
  return false;
}

void PitchStreamServer::applyPendingReferenceUpdates(WiFiClient& client) {
  uint8_t referenceBytes[sizeof(float)];

  while (client.available() >= static_cast<int>(sizeof(referenceBytes))) {
    const int readByteCount = client.read(referenceBytes, sizeof(referenceBytes));

    if (readByteCount != static_cast<int>(sizeof(referenceBytes))) {
      return;
    }

    float newReference = 0.0f;
    std::memcpy(&newReference, referenceBytes, sizeof(newReference));
    pitchController->setReference(newReference);
  }
}

void PitchStreamServer::handleClient(WiFiClient& client) {
  if (pitchController == nullptr) {
    return;
  }

  client.setNoDelay(true);

  RequestHeader header;
  if (!readRequestHeader(client, header)) {
    pitchController->stop();
    return;
  }

  if (!isValidRequestHeader(header)) {
    writeErrorHeader(client);
    return;
  }

  float referencePitchRad = 0.0f;
  if (!readReference(client, referencePitchRad)) {
    pitchController->stop();
    writeErrorHeader(client);
    return;
  }

  pitchController->setReference(referencePitchRad);

  sendRunSamples(client);
  pitchController->stop();
}

void PitchStreamServer::printTcpServerEvent(
    WifiTcpServerEvent event) const {
  if (event == WifiTcpServerEvent::connected) {
    Serial.print("Aeropendulum closed-loop server ready at ");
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

void PitchStreamServer::begin(
    const WifiTcpServerConfig& serverConfig,
    uint32_t connectionTimeoutMs,
    PitchController& controller) {
  pitchController = &controller;
  tcpServer.begin(serverConfig, connectionTimeoutMs);
}

void PitchStreamServer::poll() {
  printTcpServerEvent(tcpServer.poll());

  WiFiClient client = tcpServer.available();
  if (!client) {
    return;
  }

  handleClient(client);
  client.stop();
}
