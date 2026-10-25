#pragma once

#if defined(__has_include)
#if __has_include("generated_measurement_filter/GeneratedMeasurementFilter.h")
#include "generated_measurement_filter/GeneratedMeasurementFilter.h"
#define AEROPENDULUM_HAS_GENERATED_MEASUREMENT_FILTER 1
#endif
#endif

#if defined(AEROPENDULUM_HAS_GENERATED_MEASUREMENT_FILTER)
#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "The measurement filter requires the configured sample rate."
#endif
static_assert(
  GeneratedMeasurementFilter::SampleRateHz == AEROPENDULUM_CONTROL_LOOP_RATE_HZ,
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
