#include "TMethodEncoderVelocityEstimator.h"

TMethodEncoderVelocityEstimator::TMethodEncoderVelocityEstimator(
    float countsPerRevolution)
  : radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float TMethodEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t) {
  const Encoder::Snapshot snapshot = encoder.readSnapshot();

  if (!snapshot.hasPulsePeriod || snapshot.lastPulsePeriodUs == 0) {
    return 0.0f;
  }

  const uint32_t pulseAgeUs = micros() - snapshot.lastPulseTimeUs;
  const uint64_t stalePulseAgeLimitUs =
    static_cast<uint64_t>(snapshot.lastPulsePeriodUs) *
    stalePulsePeriodMultiplier;

  if (static_cast<uint64_t>(pulseAgeUs) > stalePulseAgeLimitUs) {
    return 0.0f;
  }

  return static_cast<float>(snapshot.lastPulseDirection) * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(snapshot.lastPulsePeriodUs);
}

float TMethodEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}
