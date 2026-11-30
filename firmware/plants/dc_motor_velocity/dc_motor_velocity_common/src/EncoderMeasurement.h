#pragma once

#include <Encoder.h>
#include <MeasurementFilter.h>
#ifndef DC_MOTOR_POSITION_CONTROL
#include <ConfiguredEncoderVelocityEstimator.h>
#endif

// One sample supplies both the operational and diagnostic output channels.
class EncoderMeasurement final {
public:
  struct Sample { float filtered; float raw; };
  explicit EncoderMeasurement(Encoder& source)
    : encoder(source)
#ifndef DC_MOTOR_POSITION_CONTROL
    , estimator(DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION)
#endif
  {}

  void prime(uint32_t periodUs) {
    const float value = readRaw(periodUs);
#ifdef DC_MOTOR_POSITION_CONTROL
    filter.reset(value);
#else
    filter.reset(0.0f);
#endif
    filter.update(value);
  }

  Sample read(uint32_t periodUs) {
    const float value = readRaw(periodUs);
    return {filter.update(value), value};
  }

private:
  Encoder& encoder;
  MeasurementFilter filter;
#ifndef DC_MOTOR_POSITION_CONTROL
  ConfiguredEncoderVelocityEstimator estimator;
#endif

  float readRaw(uint32_t periodUs) {
#ifdef DC_MOTOR_POSITION_CONTROL
    (void)periodUs;
    constexpr double radiansPerCount = 2.0 * PI / DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION;
    return static_cast<float>(static_cast<double>(encoder.getCount()) * radiansPerCount);
#else
    return estimator.estimateAngularVelocity(encoder, periodUs);
#endif
  }
};
