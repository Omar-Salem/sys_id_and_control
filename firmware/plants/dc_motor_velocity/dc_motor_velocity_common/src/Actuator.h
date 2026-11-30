#pragma once

class Actuator {
public:
  virtual ~Actuator() {}

  virtual void setInput(float input) = 0;
  virtual void stop() = 0;
};

// Exact signed command and integer duty conversion used by the motor driver.
#include <cmath>
#include <cstdint>
struct MotorDriveCommand {
  float input;
  int direction;
  uint32_t duty;
  static MotorDriveCommand fromInput(float value,float minimum,float maximum) {
    const float bounded = value<minimum ? minimum : (value>maximum ? maximum : value);
    return {bounded,(bounded>0.0f)-(bounded<0.0f),static_cast<uint32_t>(std::fabs(bounded))};
  }
};
