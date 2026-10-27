#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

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

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
