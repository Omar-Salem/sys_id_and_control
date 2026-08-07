#pragma once

#include <Arduino.h>

class PidControllerWrapper final {
public:
  static constexpr float minimumActuatorInput = 0.0f;
  static constexpr float maximumActuatorInput = 240.0f;

  void reset();
  float update(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float dtSeconds);
};
