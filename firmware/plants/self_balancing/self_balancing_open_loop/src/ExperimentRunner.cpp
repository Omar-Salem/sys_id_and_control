#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Motor& newMotorA,
    Motor& newMotorB,
    Encoder& newEncoderA,
    Encoder& newEncoderB,
    Bmi160AngleSensor& newAngleSensor)
  : motorA(newMotorA),
    motorB(newMotorB),
    encoderA(newEncoderA),
    encoderB(newEncoderB),
    angleSensor(newAngleSensor),
    motorAVelocityEstimator(
      SELF_BALANCING_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION),
    motorBVelocityEstimator(
      SELF_BALANCING_OUTPUT_2_ENCODER_COUNTS_PER_REVOLUTION) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  motorAVelocityEstimator.estimateAngularVelocity(
    encoderA,
    loopPeriodUs);
  motorBVelocityEstimator.estimateAngularVelocity(
    encoderB,
    loopPeriodUs);
#if SELF_BALANCING_ENABLE_BMI160
  angleSensor.readPitchRad();
#endif
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  const float motorAVelocityRadPerSec =
    motorAVelocityEstimator.estimateAngularVelocity(
      encoderA,
      elapsedSinceLastTickUs);
  const float motorBVelocityRadPerSec =
    motorBVelocityEstimator.estimateAngularVelocity(
      encoderB,
      elapsedSinceLastTickUs);
  float pitchRad = 0.0f;
#if SELF_BALANCING_ENABLE_BMI160
  pitchRad = angleSensor.readPitchRad();
#endif

  const Sample sample = {
    timestampUs,
    sampledCommand,
    {
      motorAVelocityRadPerSec,
      motorBVelocityRadPerSec,
      pitchRad
    }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  motorA.setInput(static_cast<float>(command[0]));
  motorB.setInput(static_cast<float>(command[1]));
}

void ExperimentRunner::stopActuator() {
  motorA.stop();
  motorB.stop();
}
