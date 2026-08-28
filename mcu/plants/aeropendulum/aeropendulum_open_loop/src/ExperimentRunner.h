#pragma once

#include <Arduino.h>
#include <OpenLoopExperimentRunner.h>

#include "Actuator.h"
#include "Bmi160AngleSensor.h"
#include "ResultSample.h"

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT
#error "AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_HORIZON_ANGLE_RAD
#error "AEROPENDULUM_HORIZON_ANGLE_RAD must be set from the active plant config."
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
  Command lastActuatorCommand =
    static_cast<Command>(AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT);
  bool horizonProtectionTripped = false;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
  Command protectedCommand(Command requestedCommand) const;
  bool isPastHorizon(float pitchRad) const;
};
