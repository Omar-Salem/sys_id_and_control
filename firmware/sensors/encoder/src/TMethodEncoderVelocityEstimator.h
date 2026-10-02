#pragma once

#include <Arduino.h>

#include "Encoder.h"
#include "EncoderVelocityEstimator.h"

class TMethodEncoderVelocityEstimator final : public EncoderVelocityEstimator {
public:
  struct Estimate {
    float velocityRadPerSec = 0.0f;
    uint32_t pulsePeriodUs = 0;
    bool valid = false;
  };

  explicit TMethodEncoderVelocityEstimator(float countsPerRevolution);

  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) override;

  Estimate estimateFromSnapshot(
    const Encoder::Snapshot& snapshot,
    uint32_t nowUs,
    uint32_t minimumStalePulseAgeUs) const;

private:
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr uint32_t stalePulsePeriodMultiplier = 4;

  const float radiansPerCount;

  static float calculateRadiansPerCount(float countsPerRevolution);
};
