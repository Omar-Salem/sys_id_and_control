#pragma once

#include <Arduino.h>

#include "Encoder.h"

class EncoderVelocityEstimator {
public:
  virtual ~EncoderVelocityEstimator() = default;

  virtual float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) = 0;
};
