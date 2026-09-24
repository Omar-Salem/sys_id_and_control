#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(Actuator& newActuator)
  : actuator(newActuator) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  static_cast<void>(loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  static_cast<void>(sampledCommand);
  static_cast<void>(elapsedSinceLastTickUs);
  const Sample sample = {
    timestampUs,
    { static_cast<uint16_t>(actuator.appliedInput()) },
    { 0.0F, 0.0F }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
