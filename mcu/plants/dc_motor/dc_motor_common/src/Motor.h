#pragma once

#include <Arduino.h>

#include "Actuator.h"

#ifndef SYS_ID_ACTUATOR_INPUT_LOWER_LIMIT
#error "SYS_ID_ACTUATOR_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef SYS_ID_ACTUATOR_INPUT_UPPER_LIMIT
#error "SYS_ID_ACTUATOR_INPUT_UPPER_LIMIT must be set from the active plant config."
#endif

class Motor final : public Actuator {
public:
  Motor();
  Motor(
    int newPwmPin,
    int newAin1,
    int newAin2,
    uint8_t newPwmChannel);

  bool begin();
  void setInput(float input) override;
  void stop() override;

private:
  static constexpr int defaultPwmPin = 12;
  static constexpr int defaultAin1 = 22;
  static constexpr int defaultAin2 = 23;
  static constexpr uint8_t defaultPwmChannel = 0;
  static constexpr uint32_t frequency = 5000;
  static constexpr uint8_t resolution = 8;
  static constexpr float minimumInput = SYS_ID_ACTUATOR_INPUT_LOWER_LIMIT;
  static constexpr float maximumInput = SYS_ID_ACTUATOR_INPUT_UPPER_LIMIT;

  const int pwmPin;
  const int ain1;
  const int ain2;
  const uint8_t pwmChannel;
};
