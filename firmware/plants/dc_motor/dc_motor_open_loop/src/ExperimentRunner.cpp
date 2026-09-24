#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Encoder& newEncoder)
  : actuator(newActuator),
    encoder(newEncoder),
    velocityEstimator(DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  measurementFilter.reset();
  measurementFilter.update(
    velocityEstimator.estimateAngularVelocity(
      encoder,
      loopPeriodUs));
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  const float estimatedVelocityRadPerSec =
    velocityEstimator.estimateAngularVelocity(
      encoder,
      elapsedSinceLastTickUs);
  const float filteredVelocityRadPerSec =
    measurementFilter.update(estimatedVelocityRadPerSec);
  const Sample sample = {
    timestampUs,
    sampledCommand,
    { filteredVelocityRadPerSec, estimatedVelocityRadPerSec }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
