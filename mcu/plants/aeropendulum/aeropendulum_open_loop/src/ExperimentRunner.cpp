#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  static_cast<void>(loopPeriodUs);
  notchFilter.reset();
  static_cast<void>(angleSensor.readPitchRad());
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  static_cast<void>(sampledCommand);
  static_cast<void>(elapsedSinceLastTickUs);
  const float rawPitchRad = angleSensor.readPitchRad();
  const float filteredPitchRad = notchFilter.update(rawPitchRad);
  const Sample sample = {
    timestampUs,
    { static_cast<uint16_t>(actuator.appliedInput()) },
    {
      rawPitchRad,
      filteredPitchRad
    }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command.escPulseWidthUs));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
