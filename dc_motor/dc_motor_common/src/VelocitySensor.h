#pragma once

#include <Arduino.h>

struct VelocityEstimate {
  float velocityRadPerSec = 0.0f;
  float positionRad = 0.0f;
};

class VelocitySensor {
public:
  virtual ~VelocitySensor() = default;

  virtual VelocityEstimate getVelocityEstimate(uint32_t samplePeriodUs) = 0;
  virtual float getAngularVelocity(uint32_t samplePeriodUs) = 0;
};
