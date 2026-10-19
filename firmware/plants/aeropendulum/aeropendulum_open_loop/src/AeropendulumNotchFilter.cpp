#include "AeropendulumNotchFilter.h"

void AeropendulumNotchFilter::reset(float initialValue) {
  x1 = initialValue;
  x2 = initialValue;
  y1 = initialValue;
  y2 = initialValue;
}

float AeropendulumNotchFilter::update(float input) {
  const float output =
    b0 * input + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
  x2 = x1;
  x1 = input;
  y2 = y1;
  y1 = output;

  return output;
}
