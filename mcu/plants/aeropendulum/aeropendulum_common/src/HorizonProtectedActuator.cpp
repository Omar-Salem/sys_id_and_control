#include "HorizonProtectedActuator.h"

#include <cmath>

namespace {
int pitchSignOutsideHorizonDeadband(
    float pitchRad,
    float horizonThresholdRad) {
  if (std::fabs(pitchRad) <= horizonThresholdRad) {
    return 0;
  }

  return pitchRad > 0.0F ? 1 : -1;
}
}  // namespace

HorizonProtectedActuator::HorizonProtectedActuator(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor,
    float newHorizonThresholdRad)
  : actuator(newActuator),
    angleSensor(newAngleSensor),
    horizonThresholdRad(newHorizonThresholdRad) {}

void HorizonProtectedActuator::setInput(float input) {
  if (horizonProtectionTripped ||
      crossedHorizonDeadband(angleSensor.readPitchRad())) {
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

bool HorizonProtectedActuator::crossedHorizonDeadband(float pitchRad) {
  const int pitchSign = pitchSignOutsideHorizonDeadband(
    pitchRad,
    horizonThresholdRad);
  if (pitchSign == 0) {
    return false;
  }

  if (horizonReferenceSign == 0) {
    horizonReferenceSign = pitchSign;
    return false;
  }

  return pitchSign != horizonReferenceSign;
}
