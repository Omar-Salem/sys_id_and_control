#pragma once

#include <Arduino.h>

#include "Actuator.h"

class Motor final : public Actuator {
public:
  Motor(
    int pwmOutputPin,
    int directionPin1,
    int directionPin2,
    uint8_t pwmOutputChannel,
    float minimumInput,
    float maximumInput);

  bool begin();
  void setInput(float input) override;
  void stop() override;

private:
  static constexpr uint32_t frequency = 5000;
  static constexpr uint8_t resolution = 8;

  const int pwmPin;
  const int ain1;
  const int ain2;
  const uint8_t pwmChannel;
  const float minimumCommand;
  const float maximumCommand;
};
