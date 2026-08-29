#include "HorizonProtectedActuator.h"

#include <cmath>

namespace {
int pitchSignOutsideHorizonThreshold(float pitchRad) {
  constexpr float horizonThresholdRad = AEROPENDULUM_HORIZON_THRESHOLD_RAD;
  if (std::fabs(pitchRad) <= horizonThresholdRad) {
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
  const int pitchSign = pitchSignOutsideHorizonThreshold(pitchRad);
  if (pitchSign == 0) {
    return horizonReferenceSign != 0;
  }

  if (horizonReferenceSign == 0) {
    horizonReferenceSign = pitchSign;
    return false;
  }

  return pitchSign != horizonReferenceSign;
}
