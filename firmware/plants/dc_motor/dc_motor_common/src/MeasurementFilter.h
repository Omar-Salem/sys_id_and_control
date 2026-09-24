#pragma once

#if defined(__has_include)
#if __has_include("generated_measurement_filter/GeneratedMeasurementFilter.h")
#include "generated_measurement_filter/GeneratedMeasurementFilter.h"
#define DC_MOTOR_HAS_GENERATED_MEASUREMENT_FILTER 1
#endif
#endif

#if defined(DC_MOTOR_HAS_GENERATED_MEASUREMENT_FILTER)
using MeasurementFilter = GeneratedMeasurementFilter;
#else
class MeasurementFilter final {
public:
  void reset() {}

  float update(float input) {
    return input;
  }
};
#endif
