#include "HorizonProtectedActuator.h"

#include <cmath>

namespace {
int pitchSignOutsideDeadband(float pitchRad) {
  constexpr float deadbandRad =
      AEROPENDULUM_HORIZON_SIGN_CHANGE_DEADBAND_RAD;
  if (std::fabs(pitchRad) <= deadbandRad) {
    return 0;
  }

  return pitchRad > 0.0F ? 1 : -1;
}
}  // namespace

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
  horizonReferenceSign = 0;
  actuator.stop();
}

float HorizonProtectedActuator::appliedInput() const {
  return actuator.appliedInput();
}

bool HorizonProtectedActuator::isPastHorizon(float pitchRad) {
  const int pitchSign = pitchSignOutsideDeadband(pitchRad);
  if (pitchSign == 0) {
    return horizonReferenceSign != 0;
  }

  if (horizonReferenceSign == 0) {
    horizonReferenceSign = pitchSign;
    return false;
  }

  return pitchSign != horizonReferenceSign;
}
