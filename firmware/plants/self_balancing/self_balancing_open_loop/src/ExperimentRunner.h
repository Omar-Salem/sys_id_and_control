#pragma once

#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <Encoder.h>
#include <ConfiguredEncoderVelocityEstimator.h>
#include <Motor.h>
#include <MeasurementFilter.h>
#include <OpenLoopExperimentRunner.h>

#include <ResultSample.h>

#ifndef SELF_BALANCING_CONTROL_LOOP_RATE_HZ
#error "SELF_BALANCING_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

#ifndef SELF_BALANCING_ENABLE_BMI160
#define SELF_BALANCING_ENABLE_BMI160 1
#endif

using ExperimentResultSample = ResultSample<int16_t, 2, 5>;

class ExperimentRunner final
  : public OpenLoopExperimentRunner<
      ExperimentRunner,
      ExperimentResultSample::Input,
      ExperimentResultSample,
      SELF_BALANCING_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<
    ExperimentRunner,
    ExperimentResultSample::Input,
    ExperimentResultSample,
    SELF_BALANCING_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(
    Motor& motorA,
    Motor& motorB,
    Encoder& encoderA,
    Encoder& encoderB,
    Bmi160AngleSensor& angleSensor);

private:
  friend Base;

  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t nominalLoopPeriodUs =
    timerBaseClockHz / SELF_BALANCING_CONTROL_LOOP_RATE_HZ;

  Motor& motorA;
  Motor& motorB;
  Encoder& encoderA;
  Encoder& encoderB;
  Bmi160AngleSensor& angleSensor;
  ConfiguredEncoderVelocityEstimator motorAVelocityEstimator;
  ConfiguredEncoderVelocityEstimator motorBVelocityEstimator;
  MeasurementFilter motorAFilter;
  MeasurementFilter motorBFilter;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t);
  void applyCommand(Command command);
  void stopActuator();
};
