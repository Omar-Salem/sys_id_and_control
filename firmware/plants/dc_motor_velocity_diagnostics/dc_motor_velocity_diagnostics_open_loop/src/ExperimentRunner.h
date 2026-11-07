#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Encoder.h>
#include <HybridEncoderVelocityEstimator.h>
#include <MeasurementFilter.h>
#include <OpenLoopExperimentRunner.h>

#include <ResultSample.h>

#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

using ExperimentResultSample = ResultSample<int16_t, 1, 25>;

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

  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t nominalLoopPeriodUs =
    timerBaseClockHz / DC_MOTOR_CONTROL_LOOP_RATE_HZ;

  Actuator& actuator;
  Encoder& encoder;
  HybridEncoderVelocityEstimator velocityEstimator;
  MeasurementFilter measurementFilter;
  MeasurementFilter tMethodFilter;
  MeasurementFilter mMethodFilter;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t);
  void applyCommand(Command command);
  void stopActuator();
};
