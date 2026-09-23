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
}
