#pragma once

#include <cmath>
#include <cstdint>

#if __has_include("generated_controller/aeropendulum_controller.h")
#include "generated_controller/aeropendulum_controller.h"
#include "generated_controller/aeropendulum_runtime_config.h"
#define AEROPENDULUM_CONTROLLER_AVAILABLE 1
#ifndef AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED
#define AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED 0
#endif
#else
#define AEROPENDULUM_CONTROLLER_AVAILABLE 0
#endif

// The fitted inverse and prediction model already include ESC deadzone/onset.
// Commands are absolute microseconds: adding a second deadzone offset here
// would change the identified plant and invalidate robustness evidence.
class GeneratedController final {
public:
#if AEROPENDULUM_CONTROLLER_AVAILABLE
  static constexpr float direction = AEROPENDULUM_GENERATED_DIRECTION;
  static constexpr float maximumAngle = AEROPENDULUM_GENERATED_MAXIMUM_ANGLE_RAD;
  static constexpr float maximumOvershoot = AEROPENDULUM_GENERATED_MAXIMUM_OVERSHOOT_RAD;
  static constexpr uint32_t periodUs = AEROPENDULUM_GENERATED_CONTROL_PERIOD_US;
  static_assert(direction == -1.0f || direction == 1.0f, "Invalid generated pitch direction");
  static_assert(maximumAngle > 0 && maximumAngle <= 1.5707964f, "Invalid generated angle range");
  static_assert(maximumOvershoot >= 0 && periodUs > 0, "Invalid generated protection/timing");
  static_assert(AEROPENDULUM_GENERATED_SENSOR_PERIOD_US ==
    1000000 / AEROPENDULUM_CONTROL_LOOP_RATE_HZ, "Generated sensor clock mismatch");
  static_assert(AEROPENDULUM_GENERATED_LOWER_US == AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT,
    "Generated ESC lower limit mismatch");
  static_assert(AEROPENDULUM_GENERATED_UPPER_US == AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT,
    "Generated ESC upper limit mismatch");
  static bool available() {
    return AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED == 1 &&
      std::isfinite(AEROPENDULUM_GENERATED_DEADZONE_US) &&
      AEROPENDULUM_GENERATED_DEADZONE_US >= AEROPENDULUM_GENERATED_LOWER_US &&
      AEROPENDULUM_GENERATED_DEADZONE_US < AEROPENDULUM_GENERATED_UPPER_US;
  }
  void reset(float baseline) { aeropendulum_controller_reset(baseline); }
  float update(float reference, float pitch) {
    return static_cast<float>(aeropendulum_controller_update(reference, pitch));
  }
#else
  // A transport/sensor build without a qualified controller cannot energize.
  static constexpr float direction = -1.0f;
  static constexpr float maximumAngle = 1.57079632679f;
  static constexpr float maximumOvershoot = 0.0872664626f;
  static constexpr uint32_t periodUs = 20000;
  static bool available() { return false; }
  void reset(float) {}
  float update(float, float) { return AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT; }
#endif
};
