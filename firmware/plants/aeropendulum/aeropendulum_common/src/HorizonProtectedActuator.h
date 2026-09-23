#pragma once

#include <Bmi160AngleSensor.h>

#include "Actuator.h"

class HorizonProtectedActuator final : public Actuator {
public:
  HorizonProtectedActuator(
    Actuator& actuator,
    Bmi160AngleSensor& angleSensor,
    float horizonThresholdRad);

  void setInput(float input) override;
  void stop() override;
  float appliedInput() const override;

private:
  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;
  const float horizonThresholdRad;
  bool horizonProtectionTripped = false;
  int horizonReferenceSign = 0;

  bool crossedHorizonDeadband(float pitchRad);
};
