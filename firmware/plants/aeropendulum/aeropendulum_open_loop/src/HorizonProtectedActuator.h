#pragma once

#include <Actuator.h>
#include <Bmi160AngleSensor.h>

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
  bool protectionTripped = false;
  int referencePitchSign = 0;

  bool crossedHorizonDeadband(float pitchRad);
};
