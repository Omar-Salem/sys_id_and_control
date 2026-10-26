#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    HorizonProtectedActuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void ExperimentRunner::primeSensor(uint32_t) {
  const float initialPitchRad = angleSensor.readPitchRad();
  measurementFilter.reset(initialPitchRad);
  actuator.observePitch(measurementFilter.update(initialPitchRad));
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

  // Echo the command applied during the measured interval, before any cutoff.
  actuator.observePitch(filteredPitchAngleRad);
  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
