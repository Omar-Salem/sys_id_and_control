#pragma once

#include <Arduino.h>

struct ResultSample {
  using ActuatorCommand = int16_t;

  static constexpr uint32_t schemaId = 0x53425431;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) +
    sizeof(ActuatorCommand) +
    sizeof(float) +
    sizeof(int64_t);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  float velocityRadPerSec;
  int64_t encoderCount;
};

static_assert(
  ResultSample::serializedSize == 18,
  "ResultSample packet size must be exactly 18 bytes");
