#include "MMethodEncoderVelocityEstimator.h"

MMethodEncoderVelocityEstimator::MMethodEncoderVelocityEstimator(
    float countsPerRevolution)
  : radiansPerCount(calculateRadiansPerCount(countsPerRevolution)) {}

float MMethodEncoderVelocityEstimator::estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs) {
  const int64_t encoderCount = encoder.getCount();
  const int64_t deltaCount = encoderCount - lastSampleEncoderCount;
  lastSampleEncoderCount = encoderCount;

  if (samplePeriodUs == 0) {
    return 0.0f;
  }

  return static_cast<float>(deltaCount) * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float MMethodEncoderVelocityEstimator::calculateRadiansPerCount(
    float countsPerRevolution) {
  if (countsPerRevolution <= 0.0f) {
    return 0.0f;
  }

  return radiansPerRevolution / countsPerRevolution;
}
