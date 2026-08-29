#pragma once

#include <Bmi160AngleSensor.h>

#include "Actuator.h"

#ifndef AEROPENDULUM_HORIZON_CUTOFF_ANGLE_RAD
#error "AEROPENDULUM_HORIZON_CUTOFF_ANGLE_RAD must be set from the active plant config."
#endif

class HorizonProtectedActuator final : public Actuator {
public:
  HorizonProtectedActuator(Actuator& actuator, Bmi160AngleSensor& angleSensor);

  void setInput(float input) override;
  void stop() override;
  float appliedInput() const override;

private:
  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;
  bool horizonProtectionTripped = false;

  bool isPastHorizon(float pitchRad) const;
};
