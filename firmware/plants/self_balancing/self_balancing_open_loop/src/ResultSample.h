#pragma once

#include <Arduino.h>

struct ResultSample {
  struct ActuatorCommand {
    int16_t motorA = 0;
    int16_t motorB = 0;
  };

  static constexpr uint32_t schemaId = 0x53424F31;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + sizeof(ActuatorCommand) + 3 * sizeof(float);

  uint32_t timestampUs;
  ActuatorCommand actuatorCommand;
  float motorAVelocityRadPerSec;
  float motorBVelocityRadPerSec;
  float pitchRad;
};

static_assert(
  sizeof(ResultSample::ActuatorCommand) == 4,
  "Self-balancing command packet size must be exactly 4 bytes");

static_assert(
  ResultSample::serializedSize == 20,
  "Self-balancing result packet size must be exactly 20 bytes");
