#pragma once

#include <Arduino.h>

struct ResultSample {
  using ActuatorCommand = uint16_t;

  static constexpr uint32_t schemaId = 0x41504F32;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + sizeof(float) +
    sizeof(float);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  float rawPitchRad;
  float filteredPitchRad;
};

static_assert(
  ResultSample::serializedSize == 14,
  "ResultSample packet size must be exactly 14 bytes");
