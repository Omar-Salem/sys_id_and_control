#pragma once

#include <Arduino.h>

#include "Actuator.h"

#ifndef DC_MOTOR_ACTUATOR_INPUT_LOWER_LIMIT
#error "DC_MOTOR_ACTUATOR_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef DC_MOTOR_ACTUATOR_INPUT_UPPER_LIMIT
#error "DC_MOTOR_ACTUATOR_INPUT_UPPER_LIMIT must be set from the active plant config."
#endif

class Motor final : public Actuator {
public:
  bool begin();
  void setInput(float input) override;
  void stop() override;

private:
  static constexpr int pwmPin = 12;
  static constexpr int ain1 = 22;
  static constexpr int ain2 = 23;
  static constexpr uint8_t pwmChannel = 0;
  static constexpr uint32_t frequency = 5000;
  static constexpr uint8_t resolution = 8;
  static constexpr float minimumInput = DC_MOTOR_ACTUATOR_INPUT_LOWER_LIMIT;
  static constexpr float maximumInput = DC_MOTOR_ACTUATOR_INPUT_UPPER_LIMIT;
};
