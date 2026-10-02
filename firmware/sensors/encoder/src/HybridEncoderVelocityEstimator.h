#pragma once

#include <Arduino.h>

#include "EncoderVelocityEstimator.h"
#include "TMethodEncoderVelocityEstimator.h"

class HybridEncoderVelocityEstimator final : public EncoderVelocityEstimator {
public:
  explicit HybridEncoderVelocityEstimator(float countsPerRevolution);

  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) override;

private:
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr float countQuantizationUncertaintyCounts = 0.5f;
  static constexpr float pulsePeriodQuantizationUncertaintyUs = 1.0f;
  static constexpr uint32_t minimumStoppedPulseAgeUs = 100000;

  TMethodEncoderVelocityEstimator tMethodEstimator;
  const float radiansPerCount;
  int64_t lastSampleEncoderCount = 0;

  static float calculateRadiansPerCount(float countsPerRevolution);
  float estimateFromSnapshot(
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot,
    const TMethodEncoderVelocityEstimator::Estimate& periodEstimate);
  float calculateCountVelocity(
    int64_t deltaCount,
    uint32_t samplePeriodUs) const;
  float blendVelocity(
    float periodVelocityRadPerSec,
    float countVelocityRadPerSec,
    uint32_t pulsePeriodUs,
    uint32_t samplePeriodUs) const;
  float calculateCountVelocityUncertainty(uint32_t samplePeriodUs) const;
  float calculatePeriodVelocityUncertainty(uint32_t pulsePeriodUs) const;
};
