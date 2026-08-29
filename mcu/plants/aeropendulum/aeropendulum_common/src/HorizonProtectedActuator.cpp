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
  return pitchRad >= AEROPENDULUM_HORIZON_CUTOFF_ANGLE_RAD;
}
