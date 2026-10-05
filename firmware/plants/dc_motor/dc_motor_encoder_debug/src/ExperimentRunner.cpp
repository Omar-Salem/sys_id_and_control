#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Encoder& newEncoder)
  : actuator(newActuator),
    encoder(newEncoder),
    velocityEstimator(DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  velocityEstimator.estimateAngularVelocityWithDiagnostics(
    encoder,
    loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  const HybridEncoderVelocityEstimator::DiagnosticEstimate estimate =
    velocityEstimator.estimateAngularVelocityWithDiagnostics(
      encoder,
      elapsedSinceLastTickUs);
  const Sample sample = {
    timestampUs,
    sampledCommand,
    {
      estimate.tMethodVelocityRadPerSec,
      estimate.mMethodVelocityRadPerSec,
      estimate.hybridVelocityRadPerSec,
      estimate.encoderCountDelta,
      estimate.encoderPulsePeriodUs,
      estimate.encoderPulseAgeUs,
      estimate.tMethodWeight,
      estimate.mMethodWeight,
      estimate.tMethodValid
    }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
