#include "HybridEncoderVelocityEstimator.h"

HybridEncoderVelocityEstimator::HybridEncoderVelocityEstimator(
    float countsPerRevolution)
  : tMethodEstimator(countsPerRevolution),
    radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float HybridEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) {
  // Timestamp after the snapshot so an encoder edge cannot appear future-dated.
  const Encoder::Snapshot snapshot = encoder.readSnapshot();
  const uint32_t nowUs = micros();
  const TMethodEncoderVelocityEstimator::Estimate periodEstimate =
    tMethodEstimator.estimateFromSnapshot(
      snapshot,
      nowUs,
      minimumStoppedPulseAgeUs);
  return estimateFromSnapshot(
    samplePeriodUs,
    snapshot,
    periodEstimate);
}

float HybridEncoderVelocityEstimator::estimateFromSnapshot(
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot,
    const TMethodEncoderVelocityEstimator::Estimate& periodEstimate) {
  const int64_t deltaCount = snapshot.count - lastSampleEncoderCount;
  lastSampleEncoderCount = snapshot.count;

  if (samplePeriodUs == 0) {
    return 0.0f;
  }

  if (!periodEstimate.valid) {
    // A count delta without a pulse interval is too quantized to estimate speed.
    return 0.0f;
  }

  const float countVelocityRadPerSec =
    calculateCountVelocity(deltaCount, samplePeriodUs);
  return blendVelocity(
    periodEstimate.velocityRadPerSec,
    countVelocityRadPerSec,
    periodEstimate.pulsePeriodUs,
    samplePeriodUs);
}

float HybridEncoderVelocityEstimator::calculateCountVelocity(
    int64_t deltaCount,
    uint32_t samplePeriodUs) const {
  return static_cast<float>(deltaCount) * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float HybridEncoderVelocityEstimator::blendVelocity(
    float periodVelocityRadPerSec,
    float countVelocityRadPerSec,
    uint32_t pulsePeriodUs,
    uint32_t samplePeriodUs) const {
  const float periodUncertainty =
    calculatePeriodVelocityUncertainty(pulsePeriodUs);
  const float countUncertainty =
    calculateCountVelocityUncertainty(samplePeriodUs);
  const float periodVariance = periodUncertainty * periodUncertainty;
  const float countVariance = countUncertainty * countUncertainty;
  const float totalVariance = periodVariance + countVariance;
  const float periodWeight = countVariance / totalVariance;
  const float countWeight = periodVariance / totalVariance;

  return periodWeight * periodVelocityRadPerSec +
    countWeight * countVelocityRadPerSec;
}

float HybridEncoderVelocityEstimator::calculateCountVelocityUncertainty(
    uint32_t samplePeriodUs) const {
  return countQuantizationUncertaintyCounts * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float HybridEncoderVelocityEstimator::calculatePeriodVelocityUncertainty(
    uint32_t pulsePeriodUs) const {
  const float pulsePeriod = static_cast<float>(pulsePeriodUs);

  return pulsePeriodQuantizationUncertaintyUs * radiansPerCount *
    microsecondsPerSecond / (pulsePeriod * pulsePeriod);
}

float HybridEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}
