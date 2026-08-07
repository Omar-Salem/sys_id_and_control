#pragma once

#include <Arduino.h>

struct ResultSample {
  static constexpr uint32_t schemaId = 0x53594434;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(uint8_t) + (2 * sizeof(float));

  uint32_t timestampUs;
  uint8_t motorCommand;
  float velocityRadPerSec;
  float positionRad;
};

static_assert(
  ResultSample::serializedSize == 13,
  "ResultSample packet size must be exactly 13 bytes");
