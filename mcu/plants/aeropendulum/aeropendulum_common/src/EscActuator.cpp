#include "EscActuator.h"

#include <math.h>

EscActuator::EscActuator(int pulseOutputPin)
  : pulsePin(pulseOutputPin) {}

bool EscActuator::begin() {
  esc.attach(pulsePin, fullScaleLowerLimitUs, fullScaleUpperLimitUs);
  stop();
  delay(armDelayMs);

  return true;
}

void EscActuator::setInput(float input) {
  const int requestedPulseUs = static_cast<int>(lroundf(input));
  const int boundedPulseUs = constrain(
    requestedPulseUs,
    commandLowerLimitUs,
    commandUpperLimitUs);

  esc.writeMicroseconds(boundedPulseUs);
  currentInput = boundedPulseUs;
}

void EscActuator::stop() {
  esc.writeMicroseconds(commandLowerLimitUs);
  currentInput = commandLowerLimitUs;
}

float EscActuator::appliedInput() const {
  return currentInput;
}
