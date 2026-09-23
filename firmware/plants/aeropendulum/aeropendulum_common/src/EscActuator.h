#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

#include "Actuator.h"

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT must be set from the active plant config."
#endif

class EscActuator final : public Actuator {
public:
  explicit EscActuator(int pulseOutputPin);

  bool begin();
  void setInput(float input) override;
  void stop() override;
  float appliedInput() const override;

private:
  static constexpr int armDelayMs = 5000;
  static constexpr int commandLowerLimitUs =
    AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT;
  static constexpr int commandUpperLimitUs =
    AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT;
  static constexpr int fullScaleLowerLimitUs =
    AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT;
  static constexpr int fullScaleUpperLimitUs =
    AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT;

  Servo esc;
  const int pulsePin;
  float currentInput = commandLowerLimitUs;
};
