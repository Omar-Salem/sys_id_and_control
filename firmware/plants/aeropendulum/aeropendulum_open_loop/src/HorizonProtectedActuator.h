#pragma once

#include <Actuator.h>

class HorizonProtectedActuator final : public Actuator {
public:
  HorizonProtectedActuator(
    Actuator& actuator,
    float horizonThresholdRad);

  void observePitch(float filteredPitchRad);
  void setInput(float input) override;
  void stop() override;
  float appliedInput() const override;

private:
  Actuator& actuator;
  const float horizonThresholdRad;
  bool protectionTripped = false;
  int referencePitchSign = 0;

  bool crossedHorizonDeadband(float pitchRad);
};
