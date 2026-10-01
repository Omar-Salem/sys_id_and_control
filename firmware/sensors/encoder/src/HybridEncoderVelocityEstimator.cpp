#include "HybridEncoderVelocityEstimator.h"

HybridEncoderVelocityEstimator::HybridEncoderVelocityEstimator(
    float countsPerRevolution)
  : radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float HybridEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) {
  // Timestamp after the snapshot so an encoder edge cannot appear future-dated.
  const Encoder::Snapshot snapshot = encoder.readSnapshot();
  return estimateFromSnapshot(
    micros(),
    samplePeriodUs,
    snapshot);
}

float HybridEncoderVelocityEstimator::estimateFromSnapshot(
    uint32_t nowUs,
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot) {
  const int64_t deltaCount = snapshot.count - lastSampleEncoderCount;
  lastSampleEncoderCount = snapshot.count;

  if (samplePeriodUs == 0) {
    return 0.0f;
  }

  const PeriodVelocity periodVelocity = calculatePeriodVelocity(
    nowUs,
    snapshot);

  if (!periodVelocity.valid) {
    // A count delta without a pulse interval is too quantized to estimate speed.
    return 0.0f;
  }

  const float countVelocityRadPerSec =
    calculateCountVelocity(deltaCount, samplePeriodUs);
  return blendVelocity(
    periodVelocity.velocityRadPerSec,
    countVelocityRadPerSec,
    snapshot.lastPulsePeriodUs,
    samplePeriodUs);
}

HybridEncoderVelocityEstimator::PeriodVelocity
HybridEncoderVelocityEstimator::calculatePeriodVelocity(
    uint32_t nowUs,
    const Encoder::Snapshot& snapshot) const {
  PeriodVelocity estimate;

  if (!snapshot.hasPulsePeriod || snapshot.lastPulsePeriodUs == 0) {
    return estimate;
  }

  const uint32_t pulseAgeUs = elapsedMicros(snapshot.lastPulseTimeUs, nowUs);
  const uint32_t staleAgeLimitUs =
    stalePulseAgeLimitUs(snapshot.lastPulsePeriodUs);

  if (pulseAgeUs > staleAgeLimitUs) {
    return estimate;
  }

  estimate.velocityRadPerSec =
    static_cast<float>(snapshot.lastPulseDirection) *
    radiansPerCount * microsecondsPerSecond /
    static_cast<float>(snapshot.lastPulsePeriodUs);
  estimate.valid = true;

  return estimate;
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

uint32_t HybridEncoderVelocityEstimator::elapsedMicros(
    uint32_t startUs,
    uint32_t endUs) {
  return endUs - startUs;
}

uint32_t HybridEncoderVelocityEstimator::stalePulseAgeLimitUs(
    uint32_t pulsePeriodUs) {
  const uint32_t scaledPulseAgeUs =
    pulsePeriodUs > (0xFFFFFFFFu / stalePulsePeriodMultiplier)
      ? 0xFFFFFFFFu
      : pulsePeriodUs * stalePulsePeriodMultiplier;

  return maximumUint32(scaledPulseAgeUs, minimumStoppedPulseAgeUs);
}

float HybridEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}

uint32_t HybridEncoderVelocityEstimator::maximumUint32(
    uint32_t firstValue,
    uint32_t secondValue) {
  if (firstValue > secondValue) {
    return firstValue;
  }

  return secondValue;
}
