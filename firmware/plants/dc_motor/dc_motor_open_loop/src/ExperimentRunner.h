#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Encoder.h>
#include <ConfiguredEncoderVelocityEstimator.h>
#include <MeasurementFilter.h>
#include <OpenLoopExperimentRunner.h>

#include <ResultSample.h>

#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

using ExperimentResultSample = ResultSample<int16_t, 1, 2>;

class ExperimentRunner final
  : public OpenLoopExperimentRunner<
      ExperimentRunner,
      ExperimentResultSample::Input,
      ExperimentResultSample,
      DC_MOTOR_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<
    ExperimentRunner,
    ExperimentResultSample::Input,
    ExperimentResultSample,
    DC_MOTOR_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(Actuator& actuator, Encoder& encoder);

private:
  friend Base;

  Actuator& actuator;
  Encoder& encoder;
  ConfiguredEncoderVelocityEstimator velocityEstimator;
  MeasurementFilter measurementFilter;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
};
