#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void ExperimentRunner::primeSensor(uint32_t) {
  pitchNotchFilter.reset(angleSensor.readPitchRad());
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command,
    uint32_t) {
  const float rawPitchAngleRad = angleSensor.readPitchRad();
  const float filteredPitchAngleRad =
    pitchNotchFilter.update(rawPitchAngleRad);
  const Sample sample = {
    timestampUs,
    { static_cast<uint16_t>(actuator.appliedInput()) },
    { rawPitchAngleRad, filteredPitchAngleRad }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
