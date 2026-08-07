#include "Motor.h"

bool Motor::begin() {
  return ledcAttach(pwmPin, frequency, resolution);
}

void Motor::setInput(float input) {
  const float boundedInput = constrain(input, minimumInput, maximumInput);
  ledcWrite(pwmPin, static_cast<uint32_t>(boundedInput));
}

void Motor::stop() {
  setInput(0.0f);
}
