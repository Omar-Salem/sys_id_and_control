#pragma once

#include <Actuator.h>
#include <Bmi160AngleSensor.h>
#include <OpenLoopExperimentRunner.h>
#include <ResultSample.h>

#include "AeropendulumNotchFilter.h"

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

using ExperimentResultSample = ResultSample<uint16_t, 1, 2>;

class ExperimentRunner final
  : public OpenLoopExperimentRunner<
      ExperimentRunner,
      ExperimentResultSample::Input,
      ExperimentResultSample,
      AEROPENDULUM_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<
    ExperimentRunner,
    ExperimentResultSample::Input,
    ExperimentResultSample,
    AEROPENDULUM_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(Actuator& actuator, Bmi160AngleSensor& angleSensor);

private:
  friend Base;

  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;
  AeropendulumNotchFilter pitchNotchFilter;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
};
