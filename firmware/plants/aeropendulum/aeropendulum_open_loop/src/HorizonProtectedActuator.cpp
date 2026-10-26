#include "HorizonProtectedActuator.h"

#include <math.h>

namespace {
int pitchSignOutsideHorizonDeadband(
    float pitchRad,
    float horizonThresholdRad) {
  if (fabsf(pitchRad) <= horizonThresholdRad) {
    return 0;
  }

  return pitchRad > 0.0f ? 1 : -1;
}
}

HorizonProtectedActuator::HorizonProtectedActuator(
    Actuator& newActuator,
    float newHorizonThresholdRad)
  : actuator(newActuator),
    horizonThresholdRad(newHorizonThresholdRad) {}

void HorizonProtectedActuator::observePitch(float filteredPitchRad) {
  if (protectionTripped) {
    return;
  }

  if (!isfinite(filteredPitchRad) || crossedHorizonDeadband(filteredPitchRad)) {
    protectionTripped = true;
    actuator.stop();
  }
}

void HorizonProtectedActuator::setInput(float input) {
  if (!protectionTripped && referencePitchSign != 0) {
    actuator.setInput(input);
  }
}

void HorizonProtectedActuator::stop() {
  protectionTripped = false;
  referencePitchSign = 0;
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

  if (referencePitchSign == 0) {
    referencePitchSign = pitchSign;
    return false;
  }

  return pitchSign != referencePitchSign;
}
