#pragma once

#include <Arduino.h>

struct ResultSample {
  struct ActuatorCommand {
    uint16_t escPulseWidthUs;
  };

  struct OutputSample {
    float rawPitchRad;
    float filteredPitchRad;
  };

  static constexpr uint32_t schemaId = 0x41504F32;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + sizeof(OutputSample);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  OutputSample output;
};

static_assert(
  sizeof(ResultSample::ActuatorCommand) == sizeof(uint16_t),
  "Aeropendulum command packet must contain exactly one uint16 channel");

static_assert(
  sizeof(ResultSample::OutputSample) == 2 * sizeof(float),
  "Aeropendulum output packet must contain exactly two float channels");

static_assert(
  ResultSample::serializedSize == 14,
  "ResultSample packet size must be exactly 14 bytes");
