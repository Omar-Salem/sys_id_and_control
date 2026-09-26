#pragma once

#include <Arduino.h>

#include "Encoder.h"
#include "EncoderVelocityEstimator.h"

class TMethodEncoderVelocityEstimator final : public EncoderVelocityEstimator {
public:
  explicit TMethodEncoderVelocityEstimator(float countsPerRevolution);

  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) override;

private:
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr uint32_t stalePulsePeriodMultiplier = 4;

  const float radiansPerCount;

  static float calculateRadiansPerCount(float countsPerRevolution);
};
