#pragma once

#include <Bmi160AngleSensor.h>

#include "Actuator.h"

#ifndef AEROPENDULUM_HORIZON_SIGN_CHANGE_DEADBAND_RAD
#error "AEROPENDULUM_HORIZON_SIGN_CHANGE_DEADBAND_RAD must be set from the active plant config."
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
  int horizonReferenceSign = 0;

  bool isPastHorizon(float pitchRad);
};
