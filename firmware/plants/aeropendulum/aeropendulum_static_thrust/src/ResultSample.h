#pragma once

#include <Arduino.h>

struct ResultSample {
  using ActuatorCommand = uint16_t;

  static constexpr uint32_t schemaId = 0x41535431;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + sizeof(float);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  float measuredValue;
};

static_assert(
  ResultSample::serializedSize == 10,
  "ResultSample packet size must be exactly 10 bytes");
