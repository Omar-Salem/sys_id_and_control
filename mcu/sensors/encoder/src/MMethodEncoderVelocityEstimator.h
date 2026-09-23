#pragma once

#include <Arduino.h>

#include "Encoder.h"
#include "EncoderVelocityEstimator.h"

class MMethodEncoderVelocityEstimator final : public EncoderVelocityEstimator {
public:
  explicit MMethodEncoderVelocityEstimator(float countsPerRevolution);

  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) override;

private:
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float microsecondsPerSecond = 1000000.0f;

  const float radiansPerCount;
  int64_t lastSampleEncoderCount = 0;

  static float calculateRadiansPerCount(float countsPerRevolution);
};
