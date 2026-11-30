#pragma once

#if defined(__has_include)
#if __has_include(DC_MOTOR_MEASUREMENT_FILTER_HEADER)
#include DC_MOTOR_MEASUREMENT_FILTER_HEADER
#define DC_MOTOR_HAS_GENERATED_MEASUREMENT_FILTER 1
#endif
#endif

#if defined(DC_MOTOR_HAS_GENERATED_MEASUREMENT_FILTER)
#ifndef MEASUREMENT_FILTER_SAMPLE_RATE_HZ
#error "The measurement filter requires the configured sample rate."
#endif
static_assert(
  GeneratedMeasurementFilter::SampleRateHz == MEASUREMENT_FILTER_SAMPLE_RATE_HZ,
  "Measurement filter sample rate does not match the firmware.");
using MeasurementFilter = GeneratedMeasurementFilter;
#else
class MeasurementFilter final {
public:
  void reset(float) {}

  float update(float input) {
    return input;
  }
};
#endif
