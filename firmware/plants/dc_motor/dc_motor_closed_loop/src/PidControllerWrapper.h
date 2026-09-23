#pragma once

#include <Arduino.h>

#ifndef DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT
#error "DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT
#error "DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT must be set from the active plant config."
#endif

class PidControllerWrapper final {
public:
  static constexpr float minimumActuatorInput =
    DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT;
  static constexpr float maximumActuatorInput =
    DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT;

  void reset();
  float update(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float dtSeconds);
};
