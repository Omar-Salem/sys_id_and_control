#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Encoder& newEncoder)
  : actuator(newActuator),
    encoder(newEncoder),
    velocityEstimator(DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  measurementFilter.reset(0.0f);
  tMethodFilter.reset(0.0f);
  mMethodFilter.reset(0.0f);
  const auto estimate = velocityEstimator.estimateAngularVelocityWithDiagnostics(encoder, loopPeriodUs);
  measurementFilter.update(estimate.hybridVelocityRadPerSec);
  tMethodFilter.update(estimate.standaloneTMethodVelocityRadPerSec);
  mMethodFilter.update(estimate.mMethodVelocityRadPerSec);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t actualSampleIntervalUs) {
  const auto estimate = velocityEstimator.estimateAngularVelocityWithDiagnostics(encoder, nominalLoopPeriodUs);
  const auto& snapshot = estimate.snapshot;
  const uint64_t countBits = static_cast<uint64_t>(snapshot.count);
  return {timestampUs, sampledCommand, {
    measurementFilter.update(estimate.hybridVelocityRadPerSec),
    estimate.hybridVelocityRadPerSec,
    tMethodFilter.update(estimate.standaloneTMethodVelocityRadPerSec),
    mMethodFilter.update(estimate.mMethodVelocityRadPerSec),
    estimate.standaloneTMethodVelocityRadPerSec,
    estimate.mMethodVelocityRadPerSec,
    estimate.tMethodVelocityRadPerSec,
    estimate.encoderCountDelta, estimate.encoderPulsePeriodUs, estimate.encoderPulseAgeUs,
    estimate.tMethodWeight, estimate.mMethodWeight,
    static_cast<float>(estimate.standaloneTInvalidReason),
    static_cast<float>(estimate.hybridTInvalidReason),
    static_cast<float>(actualSampleIntervalUs), static_cast<float>(nominalLoopPeriodUs),
    static_cast<float>(snapshot.lastPulseDirection),
    snapshot.hasLastPulseTime ? 1.0f : 0.0f, snapshot.hasPulsePeriod ? 1.0f : 0.0f,
    static_cast<float>(countBits & 0xffff),
    static_cast<float>((countBits >> 16) & 0xffff),
    static_cast<float>((countBits >> 32) & 0xffff),
    static_cast<float>((countBits >> 48) & 0xffff),
    static_cast<float>(estimate.snapshotTimeUs & 0xffff),
    static_cast<float>(estimate.snapshotTimeUs >> 16)
  }};
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
