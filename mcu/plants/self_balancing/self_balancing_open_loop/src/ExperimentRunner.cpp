#include "ExperimentRunner.h"

#include <VelocityEstimate.h>

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Encoder& newEncoder)
  : actuator(newActuator),
    encoder(newEncoder) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  encoder.getVelocityEstimate(loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  const VelocityEstimate velocityEstimate =
    encoder.getVelocityEstimate(elapsedSinceLastTickUs);
  const Sample sample = {
    timestampUs,
    sampledCommand,
    velocityEstimate.velocityRadPerSec,
    encoder.getCount()
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
