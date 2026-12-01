#pragma once

#include <Arduino.h>

namespace OpenLoopBinary {
inline uint16_t decodeUint16(const uint8_t* buffer) {
  uint16_t value = 0;

  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    value |= static_cast<uint16_t>(buffer[byteIndex]) << (8 * byteIndex);
  }

  return value;
}

inline uint32_t decodeUint32(const uint8_t* buffer) {
  uint32_t value = 0;

  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    value |= static_cast<uint32_t>(buffer[byteIndex]) << (8 * byteIndex);
  }

  return value;
}

inline size_t encodeUint16(uint8_t* buffer, size_t offset, uint16_t value) {
  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    buffer[offset + byteIndex] =
      static_cast<uint8_t>((value >> (8 * byteIndex)) & 0xFF);
  }

  return offset + sizeof(value);
}

inline size_t encodeUint32(uint8_t* buffer, size_t offset, uint32_t value) {
  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    buffer[offset + byteIndex] =
      static_cast<uint8_t>((value >> (8 * byteIndex)) & 0xFF);
  }

  return offset + sizeof(value);
}

inline size_t encodeUint64(uint8_t* buffer, size_t offset, uint64_t value) {
  for (size_t byteIndex = 0; byteIndex < sizeof(value); byteIndex++) {
    buffer[offset + byteIndex] =
      static_cast<uint8_t>((value >> (8 * byteIndex)) & 0xFF);
  }

  return offset + sizeof(value);
}

constexpr uint32_t requestMagic = 0x53595136;
constexpr uint32_t responseMagic = 0x53595236;
constexpr uint16_t protocolVersion = 5;
constexpr uint32_t endianMarker = 0x01020304;
constexpr size_t requestHeaderSize = 22;
constexpr size_t responseHeaderSize = 20;
constexpr size_t handshakeHeaderSize = 20;

struct RequestHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t commandSampleBytes;
  uint32_t commandSampleCount;
  uint32_t endianMarker;
  uint32_t schemaId;
  uint16_t calibrationByteCount;
};

inline RequestHeader decodeRequestHeader(const uint8_t* buffer) {
  RequestHeader header;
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
  header.calibrationByteCount = decodeUint16(buffer + offset);
  return header;
}

inline bool isValidRequestHeader(
    const RequestHeader& header,
    uint16_t commandSampleBytes,
    uint32_t schemaId) {
  return header.magic == requestMagic &&
    header.version == protocolVersion &&
    header.commandSampleBytes == commandSampleBytes &&
    header.commandSampleCount > 0 &&
    header.endianMarker == endianMarker &&
    header.schemaId == schemaId;
}

inline size_t encodeResponseHeader(
    uint8_t* buffer,
    uint16_t sampleBytes,
    uint32_t resultCount,
    uint32_t schemaId) {
  size_t offset = encodeUint32(buffer, 0, responseMagic);
  offset = encodeUint16(buffer, offset, protocolVersion);
  offset = encodeUint16(buffer, offset, sampleBytes);
  offset = encodeUint32(buffer, offset, resultCount);
  offset = encodeUint32(buffer, offset, endianMarker);
  return encodeUint32(buffer, offset, schemaId);
}

inline size_t encodeHandshakeHeader(
    uint8_t* buffer,
    uint16_t commandSampleBytes,
    uint16_t sampleBytes,
    uint16_t contractBytes,
    uint32_t samplingPeriodUs) {
  size_t offset = encodeUint32(buffer, 0, responseMagic);
  offset = encodeUint16(buffer, offset, protocolVersion);
  offset = encodeUint16(buffer, offset, commandSampleBytes);
  offset = encodeUint16(buffer, offset, sampleBytes);
  offset = encodeUint16(buffer, offset, contractBytes);
  offset = encodeUint32(buffer, offset, samplingPeriodUs);
  return encodeUint32(buffer, offset, endianMarker);
}

}
