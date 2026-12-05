#pragma once

#include <Arduino.h>

#include "EncoderVelocityEstimator.h"
#include "TMethodEncoderVelocityEstimator.h"

class HybridEncoderVelocityEstimator final : public EncoderVelocityEstimator {
public:
  struct DiagnosticEstimate {
    float tMethodVelocityRadPerSec = 0.0f;
    float mMethodVelocityRadPerSec = 0.0f;
    float hybridVelocityRadPerSec = 0.0f;
    float encoderCountDelta = 0.0f;
    float encoderPulsePeriodUs = 0.0f;
    float encoderPulseAgeUs = -1.0f;
    float tMethodWeight = 0.0f;
    float mMethodWeight = 0.0f;
    float tMethodValid = 0.0f;
    float standaloneTMethodVelocityRadPerSec = 0.0f;
    TMethodEncoderVelocityEstimator::InvalidReason standaloneTInvalidReason =
      TMethodEncoderVelocityEstimator::NoPulseInterval;
    TMethodEncoderVelocityEstimator::InvalidReason hybridTInvalidReason =
      TMethodEncoderVelocityEstimator::NoPulseInterval;
    Encoder::Snapshot snapshot;
    uint32_t snapshotTimeUs = 0;
  };

  explicit HybridEncoderVelocityEstimator(float countsPerRevolution);

  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) override;
  DiagnosticEstimate estimateAngularVelocityWithDiagnostics(
    Encoder& encoder,
    uint32_t samplePeriodUs);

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
  float estimateFromEncoder(
    Encoder& encoder,
    uint32_t samplePeriodUs,
    DiagnosticEstimate* diagnostic);
  float estimateFromSnapshot(
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot,
    uint32_t nowUs,
    const TMethodEncoderVelocityEstimator::Estimate& periodEstimate,
    DiagnosticEstimate* diagnostic);
  float calculateCountVelocity(
    int64_t deltaCount,
    uint32_t samplePeriodUs) const;
  float blendVelocity(
    float periodVelocityRadPerSec,
    float countVelocityRadPerSec,
    uint32_t pulsePeriodUs,
    uint8_t pulseIntervalCounts,
    uint32_t samplePeriodUs,
    float* tMethodWeight,
    float* mMethodWeight) const;
  float calculateCountVelocityUncertainty(uint32_t samplePeriodUs) const;
  float calculatePeriodVelocityUncertainty(uint32_t pulsePeriodUs, uint8_t pulseIntervalCounts) const;
};
