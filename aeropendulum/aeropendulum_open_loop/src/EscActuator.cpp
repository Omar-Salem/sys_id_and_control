#include "EscActuator.h"

#include <math.h>

bool EscActuator::begin() {
  esc.attach(escPin, fullScaleLowerLimitUs, fullScaleUpperLimitUs);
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
}

void EscActuator::stop() {
  esc.writeMicroseconds(commandLowerLimitUs);
}
