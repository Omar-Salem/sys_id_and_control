#include "Motor.h"

bool Motor::begin() {
  const double configuredFrequency =
    ledcSetup(pwmChannel, frequency, resolution);

  if (configuredFrequency <= 0.0) {
    return false;
  }

  ledcAttachPin(pwmPin, pwmChannel);
  return true;
}

void Motor::setInput(float input) {
  const float boundedInput = constrain(input, minimumInput, maximumInput);
  ledcWrite(pwmChannel, static_cast<uint32_t>(boundedInput));
}

void Motor::stop() {
  setInput(0.0f);
}
