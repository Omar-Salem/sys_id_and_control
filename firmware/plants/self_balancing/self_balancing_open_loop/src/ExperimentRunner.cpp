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
  motorAFilter.reset(0.0f);
  motorBFilter.reset(0.0f);
  motorAFilter.update(motorAVelocityEstimator.estimateAngularVelocity(encoderA, loopPeriodUs));
  motorBFilter.update(motorBVelocityEstimator.estimateAngularVelocity(encoderB, loopPeriodUs));
#if SELF_BALANCING_ENABLE_BMI160
  angleSensor.readPitchRad();
#endif
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t) {
  const float motorAVelocityRadPerSec =
    motorAVelocityEstimator.estimateAngularVelocity(
      encoderA,
      nominalLoopPeriodUs);
  const float motorBVelocityRadPerSec =
    motorBVelocityEstimator.estimateAngularVelocity(
      encoderB,
      nominalLoopPeriodUs);
  const float filteredMotorAVelocityRadPerSec = motorAFilter.update(motorAVelocityRadPerSec);
  const float filteredMotorBVelocityRadPerSec = motorBFilter.update(motorBVelocityRadPerSec);
  float pitchRad = 0.0f;
#if SELF_BALANCING_ENABLE_BMI160
  pitchRad = angleSensor.readPitchRad();
#endif

  const Sample sample = {
    timestampUs,
    sampledCommand,
    {
      filteredMotorAVelocityRadPerSec,
      filteredMotorBVelocityRadPerSec,
      pitchRad,
      motorAVelocityRadPerSec,
      motorBVelocityRadPerSec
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
