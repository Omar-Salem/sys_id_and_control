#include "AeropendulumNotchFilter.h"

void AeropendulumNotchFilter::reset() {
  x1 = 0.0f;
  x2 = 0.0f;
  y1 = 0.0f;
  y2 = 0.0f;
}

float AeropendulumNotchFilter::update(float input) {
  if (!enabled) {
    return input;
  }

  const float output = b0 * input + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
  x2 = x1;
  x1 = input;
  y2 = y1;
  y1 = output;

  return output;
}

bool AeropendulumNotchFilter::isEnabled() {
  return enabled;
}

float AeropendulumNotchFilter::frequencyHz() {
  return notchFrequencyHz;
}

float AeropendulumNotchFilter::sampleRateHz() {
  return configuredSampleRateHz;
}
