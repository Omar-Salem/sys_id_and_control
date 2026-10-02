#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

#include "Actuator.h"

class EscActuator final : public Actuator {
public:
  EscActuator(
    int pulseOutputPin,
    int inputLowerLimitUs,
    int inputUpperLimitUs,
    int fullScaleLowerLimitUs,
    int fullScaleUpperLimitUs);

  bool begin();
  void setInput(float input) override;
  void stop() override;
  float appliedInput() const override;

private:
  static constexpr uint32_t armDelayMs = 5000;

  Servo esc;
  const int pulsePin;
  const int inputLowerLimitUs;
  const int inputUpperLimitUs;
  const int fullScaleLowerLimitUs;
  const int fullScaleUpperLimitUs;
  float currentInput;
};
