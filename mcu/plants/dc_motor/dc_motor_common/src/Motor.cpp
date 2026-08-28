#include "Motor.h"

Motor::Motor()
  : Motor(
      defaultPwmPin,
      defaultAin1,
      defaultAin2,
      defaultPwmChannel) {}

Motor::Motor(
    int newPwmPin,
    int newAin1,
    int newAin2,
    uint8_t newPwmChannel)
  : pwmPin(newPwmPin),
    ain1(newAin1),
    ain2(newAin2),
    pwmChannel(newPwmChannel) {}

bool Motor::begin() {
  const double configuredFrequency =
    ledcSetup(pwmChannel, frequency, resolution);

  if (configuredFrequency <= 0.0) {
    return false;
  }

  ledcAttachPin(pwmPin, pwmChannel);
  pinMode(ain1, OUTPUT);
  pinMode(ain2, OUTPUT);
  stop();
  return true;
}

void Motor::setInput(float input) {
  const float boundedInput = constrain(input, minimumInput, maximumInput);
  const float dutyInput = boundedInput < 0.0f ? -boundedInput : boundedInput;

  if (boundedInput > 0.0f) {
    digitalWrite(ain1, HIGH);
    digitalWrite(ain2, LOW);
  } else if (boundedInput < 0.0f) {
    digitalWrite(ain1, LOW);
    digitalWrite(ain2, HIGH);
  } else {
    digitalWrite(ain1, LOW);
    digitalWrite(ain2, LOW);
  }

  ledcWrite(pwmChannel, static_cast<uint32_t>(dutyInput));
}

void Motor::stop() {
  setInput(0.0f);
}
