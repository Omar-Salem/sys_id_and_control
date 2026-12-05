#include "TMethodEncoderVelocityEstimator.h"

TMethodEncoderVelocityEstimator::TMethodEncoderVelocityEstimator(
    float countsPerRevolution)
  : radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float TMethodEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t) {
  const Encoder::Snapshot snapshot = encoder.readSnapshot();
  const uint32_t nowUs = micros();
  const Estimate estimate = estimateFromSnapshot(snapshot, nowUs, 0);

  return estimate.velocityRadPerSec;
}

TMethodEncoderVelocityEstimator::Estimate
TMethodEncoderVelocityEstimator::estimateFromSnapshot(
    const Encoder::Snapshot& snapshot,
    uint32_t nowUs,
    uint32_t minimumStalePulseAgeUs) const {
  Estimate estimate;

  if (!snapshot.hasPulsePeriod || snapshot.lastPulsePeriodUs == 0) {
    return estimate;
  }

  const uint32_t pulseAgeUs = nowUs - snapshot.lastPulseTimeUs;
  const uint64_t scaledStalePulseAgeLimitUs = static_cast<uint64_t>(
    snapshot.lastPulsePeriodUs) * stalePulsePeriodMultiplier;
  const uint64_t stalePulseAgeLimitUs =
    scaledStalePulseAgeLimitUs > minimumStalePulseAgeUs
      ? scaledStalePulseAgeLimitUs
      : minimumStalePulseAgeUs;

  if (static_cast<uint64_t>(pulseAgeUs) > stalePulseAgeLimitUs) {
    estimate.invalidReason = StalePulse;
    return estimate;
  }

  estimate.velocityRadPerSec =
    static_cast<float>(snapshot.lastPulseDirection) * radiansPerCount * snapshot.pulseIntervalCounts *
    microsecondsPerSecond / static_cast<float>(snapshot.lastPulsePeriodUs);
  estimate.pulsePeriodUs = snapshot.lastPulsePeriodUs;
  estimate.valid = true;
  estimate.invalidReason = Valid;

  return estimate;
}

float TMethodEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}
