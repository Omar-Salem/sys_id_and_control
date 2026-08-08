#pragma once

#include <Arduino.h>

struct ResultSample {
  static constexpr uint32_t schemaId = 0x53594435;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(uint8_t) + sizeof(float);

  uint32_t timestampUs;
  uint8_t actuatorCommand;
  float velocityRadPerSec;
};

static_assert(
  ResultSample::serializedSize == 9,
  "ResultSample packet size must be exactly 9 bytes");
