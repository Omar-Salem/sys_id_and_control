#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Hx711LoadCellSensor.h>
#include <OpenLoopExperimentRunner.h>
#include <ResultSample.h>
#include <VoltageDividerSensor.h>

#ifndef THRUST_STAND_CONTROL_LOOP_RATE_HZ
#error "THRUST_STAND_CONTROL_LOOP_RATE_HZ must be set from the thrust-stand config."
#endif

using ExperimentResultSample = ResultSample<uint16_t, 1, 2>;

class ExperimentRunner final
  : public OpenLoopExperimentRunner<
      ExperimentRunner,
      ExperimentResultSample::Input,
      ExperimentResultSample,
      THRUST_STAND_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<
    ExperimentRunner,
    ExperimentResultSample::Input,
    ExperimentResultSample,
    THRUST_STAND_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(
      Actuator& actuator,
      Hx711LoadCellSensor& loadCell,
      VoltageDividerSensor& voltageDivider);

private:
  friend Base;

  Actuator& actuator;
  Hx711LoadCellSensor& loadCell;
  VoltageDividerSensor& voltageDivider;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
};
