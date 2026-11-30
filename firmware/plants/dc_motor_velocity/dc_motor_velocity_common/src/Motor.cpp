#include "Motor.h"

Motor::Motor(
    int pwmOutputPin,
    int directionPin1,
    int directionPin2,
    uint8_t pwmOutputChannel,
    float minimumInput,
    float maximumInput)
  : pwmPin(pwmOutputPin),
    ain1(directionPin1),
    ain2(directionPin2),
    pwmChannel(pwmOutputChannel),
    minimumCommand(minimumInput),
    maximumCommand(maximumInput) {}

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
  const auto command = MotorDriveCommand::fromInput(input,minimumCommand,maximumCommand);

  if (command.direction > 0) {
    digitalWrite(ain1, HIGH);
    digitalWrite(ain2, LOW);
  } else if (command.direction < 0) {
    digitalWrite(ain1, LOW);
    digitalWrite(ain2, HIGH);
  } else {
    // TB6612FNG: IN1=IN2=HIGH selects short brake at either PWM level.
    digitalWrite(ain1, HIGH);
    digitalWrite(ain2, HIGH);
  }

  ledcWrite(pwmChannel, command.duty);
}

void Motor::stop() {
  setInput(0.0f);
}
