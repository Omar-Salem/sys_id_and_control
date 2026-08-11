#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

#include "Actuator.h"

#ifndef AEROPENDULUM_ESC_COMMAND_LOWER_LIMIT_US
#error "AEROPENDULUM_ESC_COMMAND_LOWER_LIMIT_US must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ESC_COMMAND_UPPER_LIMIT_US
#error "AEROPENDULUM_ESC_COMMAND_UPPER_LIMIT_US must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ESC_FULL_SCALE_LOWER_LIMIT_US
#error "AEROPENDULUM_ESC_FULL_SCALE_LOWER_LIMIT_US must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ESC_FULL_SCALE_UPPER_LIMIT_US
#error "AEROPENDULUM_ESC_FULL_SCALE_UPPER_LIMIT_US must be set from the active plant config."
#endif

class EscActuator final : public Actuator {
public:
  bool begin();
  void setInput(float input) override;
  void stop() override;

private:
  static constexpr int escPin = 32;
  static constexpr int armDelayMs = 5000;
  static constexpr int commandLowerLimitUs =
    AEROPENDULUM_ESC_COMMAND_LOWER_LIMIT_US;
  static constexpr int commandUpperLimitUs =
    AEROPENDULUM_ESC_COMMAND_UPPER_LIMIT_US;
  static constexpr int fullScaleLowerLimitUs =
    AEROPENDULUM_ESC_FULL_SCALE_LOWER_LIMIT_US;
  static constexpr int fullScaleUpperLimitUs =
    AEROPENDULUM_ESC_FULL_SCALE_UPPER_LIMIT_US;

  Servo esc;
};
