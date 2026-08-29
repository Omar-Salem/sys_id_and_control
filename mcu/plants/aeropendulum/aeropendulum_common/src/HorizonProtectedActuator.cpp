#include "HorizonProtectedActuator.h"

HorizonProtectedActuator::HorizonProtectedActuator(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void HorizonProtectedActuator::setInput(float input) {
  if (horizonProtectionTripped || isPastHorizon(angleSensor.readPitchRad())) {
    horizonProtectionTripped = true;
    actuator.stop();
    return;
  }

  actuator.setInput(input);
}

void HorizonProtectedActuator::stop() {
  horizonProtectionTripped = false;
  actuator.stop();
}

float HorizonProtectedActuator::appliedInput() const {
  return actuator.appliedInput();
}

bool HorizonProtectedActuator::isPastHorizon(float pitchRad) const {
  constexpr float horizonCutoffAngleRad = AEROPENDULUM_HORIZON_CUTOFF_ANGLE_RAD;

  if (horizonCutoffAngleRad < 0.0f) {
    return pitchRad <= horizonCutoffAngleRad;
  }

  return pitchRad >= horizonCutoffAngleRad;
}
