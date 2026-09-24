#pragma once

#include <Arduino.h>

struct ResultSample {
  struct ActuatorCommand {
    int16_t pwm;
  };

  struct OutputSample {
    float rawVelocityEstimateRadPerSec;
    float filteredVelocityRadPerSec;
  };

  static constexpr uint32_t schemaId = 0x53594436;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + sizeof(OutputSample);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  OutputSample output;
};

static_assert(
  sizeof(ResultSample::ActuatorCommand) == sizeof(int16_t),
  "DC motor command packet must contain exactly one int16 channel");

static_assert(
  sizeof(ResultSample::OutputSample) == 2 * sizeof(float),
  "DC motor output packet must contain exactly two float channels");

static_assert(
  ResultSample::serializedSize == 14,
  "ResultSample packet size must be exactly 14 bytes");
