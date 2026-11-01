#include "ExperimentRunner.h"
#include <math.h>

#ifndef AEROPENDULUM_MAXIMUM_ANGLE_RAD
#error "Plant maximum angle must be configured."
#endif

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void ExperimentRunner::begin() {
  const float initialPitchRad = angleSensor.readPitchRad();
  measurementFilter.reset(initialPitchRad);
  hangingPitchRad = measurementFilter.update(initialPitchRad);
  Base::begin();
}

void ExperimentRunner::primeSensor(uint32_t) {
  const float initialPitchRad = angleSensor.readPitchRad();
  measurementFilter.reset(initialPitchRad);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command,
    uint32_t) {
  const float rawPitchAngleRad = angleSensor.readPitchRad();
  const float filteredPitchAngleRad = measurementFilter.update(rawPitchAngleRad);
  const Sample sample = {
    timestampUs,
    { static_cast<uint16_t>(actuator.appliedInput()) },
    { filteredPitchAngleRad, rawPitchAngleRad }
  };

  const float displacement = filteredPitchAngleRad - hangingPitchRad;
  const float excursion = fabsf(atan2f(sinf(displacement), cosf(displacement)));
  const bool powered = actuator.appliedInput() > AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT;
  if (protectionTripped || (powered && (!isfinite(hangingPitchRad) || !isfinite(filteredPitchAngleRad) ||
      excursion >= AEROPENDULUM_MAXIMUM_ANGLE_RAD))) {
    protectionTripped = true;
    abort();
    FirmwareLog::instance().printf(
      "[aeropendulum] PROTECTION latched motor-off filtered_rad=%.6f baseline_rad=%.6f; reboot required\n",
      filteredPitchAngleRad, hangingPitchRad);
  }
  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  if (protectionTripped) {
    actuator.stop();
    return;
  }
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
