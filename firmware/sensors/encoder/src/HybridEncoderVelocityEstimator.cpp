#include "HybridEncoderVelocityEstimator.h"

HybridEncoderVelocityEstimator::HybridEncoderVelocityEstimator(
    float countsPerRevolution)
  : tMethodEstimator(countsPerRevolution),
    radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float HybridEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) {
  return estimateFromEncoder(
    encoder,
    samplePeriodUs,
    nullptr);
}

HybridEncoderVelocityEstimator::DiagnosticEstimate
HybridEncoderVelocityEstimator::estimateAngularVelocityWithDiagnostics(
    Encoder& encoder,
    uint32_t samplePeriodUs) {
  DiagnosticEstimate estimate;
  estimateFromEncoder(encoder, samplePeriodUs, &estimate);

  return estimate;
}

float HybridEncoderVelocityEstimator::estimateFromEncoder(
    Encoder& encoder,
    uint32_t samplePeriodUs,
    DiagnosticEstimate* diagnostic) {
  // Timestamp after the snapshot so an encoder edge cannot appear future-dated.
  const Encoder::Snapshot snapshot = encoder.readSnapshot();
  const uint32_t nowUs = micros();
  const TMethodEncoderVelocityEstimator::Estimate periodEstimate =
    tMethodEstimator.estimateFromSnapshot(
      snapshot,
      nowUs,
      minimumStoppedPulseAgeUs);

  if (diagnostic != nullptr) {
    const auto standalone = tMethodEstimator.estimateFromSnapshot(snapshot, nowUs, 0);
    diagnostic->standaloneTMethodVelocityRadPerSec = standalone.velocityRadPerSec;
    diagnostic->standaloneTInvalidReason = standalone.invalidReason;
    diagnostic->hybridTInvalidReason = periodEstimate.invalidReason;
    diagnostic->snapshot = snapshot;
    diagnostic->snapshotTimeUs = nowUs;
  }

  return estimateFromSnapshot(
    samplePeriodUs,
    snapshot,
    nowUs,
    periodEstimate,
    diagnostic);
}

float HybridEncoderVelocityEstimator::estimateFromSnapshot(
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot,
    uint32_t nowUs,
    const TMethodEncoderVelocityEstimator::Estimate& periodEstimate,
    DiagnosticEstimate* diagnostic) {
  const int64_t deltaCount = snapshot.count - lastSampleEncoderCount;
  lastSampleEncoderCount = snapshot.count;

  if (diagnostic != nullptr) {
    diagnostic->tMethodVelocityRadPerSec = periodEstimate.velocityRadPerSec;
    diagnostic->encoderCountDelta = static_cast<float>(deltaCount);
    diagnostic->encoderPulsePeriodUs = snapshot.hasPulsePeriod
      ? static_cast<float>(snapshot.lastPulsePeriodUs)
      : 0.0f;
    diagnostic->encoderPulseAgeUs = snapshot.hasLastPulseTime
      ? static_cast<float>(nowUs - snapshot.lastPulseTimeUs)
      : -1.0f;
    diagnostic->tMethodValid = periodEstimate.valid ? 1.0f : 0.0f;
  }

  if (samplePeriodUs == 0) {
    return 0.0f;
  }

  const float countVelocityRadPerSec =
    calculateCountVelocity(deltaCount, samplePeriodUs);
  if (diagnostic != nullptr) {
    diagnostic->mMethodVelocityRadPerSec = countVelocityRadPerSec;
  }

  if (!periodEstimate.valid) {
    // A count delta without a pulse interval is too quantized to estimate speed.
    return 0.0f;
  }

  float tMethodWeight = 0.0f;
  float mMethodWeight = 0.0f;
  const float velocityRadPerSec = blendVelocity(
    periodEstimate.velocityRadPerSec,
    countVelocityRadPerSec,
    periodEstimate.pulsePeriodUs,
    snapshot.pulseIntervalCounts,
    samplePeriodUs,
    diagnostic == nullptr ? nullptr : &tMethodWeight,
    diagnostic == nullptr ? nullptr : &mMethodWeight);

  if (diagnostic != nullptr) {
    diagnostic->hybridVelocityRadPerSec = velocityRadPerSec;
    diagnostic->tMethodWeight = tMethodWeight;
    diagnostic->mMethodWeight = mMethodWeight;
  }

  return velocityRadPerSec;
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
    uint8_t pulseIntervalCounts,
    uint32_t samplePeriodUs,
    float* tMethodWeight,
    float* mMethodWeight) const {
  const float periodUncertainty =
    calculatePeriodVelocityUncertainty(pulsePeriodUs, pulseIntervalCounts);
  const float countUncertainty =
    calculateCountVelocityUncertainty(samplePeriodUs);
  const float periodVariance = periodUncertainty * periodUncertainty;
  const float countVariance = countUncertainty * countUncertainty;
  const float totalVariance = periodVariance + countVariance;
  const float periodWeight = countVariance / totalVariance;
  const float countWeight = periodVariance / totalVariance;

  if (tMethodWeight != nullptr) {
    *tMethodWeight = periodWeight;
  }
  if (mMethodWeight != nullptr) {
    *mMethodWeight = countWeight;
  }

  return periodWeight * periodVelocityRadPerSec +
    countWeight * countVelocityRadPerSec;
}

float HybridEncoderVelocityEstimator::calculateCountVelocityUncertainty(
    uint32_t samplePeriodUs) const {
  return countQuantizationUncertaintyCounts * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float HybridEncoderVelocityEstimator::calculatePeriodVelocityUncertainty(
    uint32_t pulsePeriodUs, uint8_t pulseIntervalCounts) const {
  const float pulsePeriod = static_cast<float>(pulsePeriodUs);

  return pulsePeriodQuantizationUncertaintyUs * radiansPerCount * pulseIntervalCounts *
    microsecondsPerSecond / (pulsePeriod * pulsePeriod);
}

float HybridEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}
