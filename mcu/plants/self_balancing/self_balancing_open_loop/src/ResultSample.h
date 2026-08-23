#pragma once

#include <Arduino.h>

struct ResultSample {
  using ActuatorCommand = int16_t;

  static constexpr uint32_t schemaId = 0x53594435;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + sizeof(float);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  float velocityRadPerSec;
};

static_assert(
  ResultSample::serializedSize == 10,
  "ResultSample packet size must be exactly 10 bytes");
