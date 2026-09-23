#pragma once

#include <Arduino.h>

struct ResultSample {
  struct ActuatorCommand {
    int16_t pwm;
  };

  struct OutputSample {
    float velocityRadPerSec;
  };

  static constexpr uint32_t schemaId = 0x53594435;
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
  sizeof(ResultSample::OutputSample) == sizeof(float),
  "DC motor output packet must contain exactly one float channel");

static_assert(
  ResultSample::serializedSize == 10,
  "ResultSample packet size must be exactly 10 bytes");
