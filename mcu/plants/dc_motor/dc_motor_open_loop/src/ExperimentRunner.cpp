#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Encoder& newEncoder)
  : actuator(newActuator),
    encoder(newEncoder) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  encoder.getAngularVelocity(loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  const float velocityRadPerSec =
    encoder.getAngularVelocity(elapsedSinceLastTickUs);
  const Sample sample = {
    timestampUs,
    sampledCommand,
    velocityRadPerSec
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
