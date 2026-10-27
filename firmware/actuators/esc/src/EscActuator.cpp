#include "EscActuator.h"

#include <math.h>

EscActuator::EscActuator(
    int pulseOutputPin,
    int newInputLowerLimitUs,
    int newInputUpperLimitUs,
    int newFullScaleLowerLimitUs,
    int newFullScaleUpperLimitUs)
  : pulsePin(pulseOutputPin),
    inputLowerLimitUs(newInputLowerLimitUs),
    inputUpperLimitUs(newInputUpperLimitUs),
    fullScaleLowerLimitUs(newFullScaleLowerLimitUs),
    fullScaleUpperLimitUs(newFullScaleUpperLimitUs),
    currentInput(static_cast<float>(newInputLowerLimitUs)) {}

bool EscActuator::begin() {
  if (pulsePin < 0 ||
      fullScaleLowerLimitUs > fullScaleUpperLimitUs ||
      inputLowerLimitUs > inputUpperLimitUs ||
      fullScaleLowerLimitUs > inputLowerLimitUs ||
      inputUpperLimitUs > fullScaleUpperLimitUs) {
    return false;
  }

  esc.setPeriodHertz(50);
  esc.attach(pulsePin, fullScaleLowerLimitUs, fullScaleUpperLimitUs);
  // attach() resets timer width. Set it afterward, before the motor-off pulse
  // and arming delay: 16 bits at 50 Hz gives 0.305 us ticks, not 19.53 us.
  esc.setTimerWidth(16);
  stop();
  delay(armDelayMs);

  return true;
}

void EscActuator::setInput(float input) {
  const int requestedPulseUs = static_cast<int>(lroundf(input));
  const int boundedPulseUs = constrain(
    requestedPulseUs,
    inputLowerLimitUs,
    inputUpperLimitUs);

  esc.writeMicroseconds(boundedPulseUs);
  currentInput = static_cast<float>(boundedPulseUs);
}

void EscActuator::stop() {
  esc.writeMicroseconds(inputLowerLimitUs);
  currentInput = static_cast<float>(inputLowerLimitUs);
}

float EscActuator::appliedInput() const {
  return currentInput;
}
