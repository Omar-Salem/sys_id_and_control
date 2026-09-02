#pragma once

#include <Arduino.h>
#include <OpenLoopExperimentRunner.h>

#include "Actuator.h"
#include "Bmi160AngleSensor.h"
#include "ResultSample.h"
#include "generated_notch_filter/AeropendulumNotchFilter.h"

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

class ExperimentRunner final
  : public OpenLoopExperimentRunner<
      ExperimentRunner,
      ResultSample::ActuatorCommand,
      ResultSample,
      AEROPENDULUM_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<
    ExperimentRunner,
    ResultSample::ActuatorCommand,
    ResultSample,
    AEROPENDULUM_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(Actuator& actuator, Bmi160AngleSensor& angleSensor);

private:
  friend Base;

  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;
  AeropendulumNotchFilter notchFilter;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
};
