#pragma once

#include <Bmi160AngleSensor.h>
#include <Ina226Sensor.h>
#include <Actuator.h>
#include <OpenLoopExperimentRunner.h>
#include <ResultSample.h>

#include <MeasurementFilter.h>

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

using ExperimentResultSample = ResultSample<uint16_t, 1, 4>;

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

  ExperimentRunner(Actuator& actuator, Bmi160AngleSensor& angleSensor,
                   Ina226Sensor& electricalSensor);
  void begin();

private:
  friend Base;

  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;
  Ina226Sensor& electricalSensor;
  MeasurementFilter measurementFilter;
  float hangingPitchRad = 0.0f;
  bool protectionTripped = false;
  struct SamplingTiming {
    uint32_t samples = 0;
    uint32_t maximumReadUs = 0;
    uint32_t maximumReadAtUs = 0;
    uint32_t maximumIntervalUs = 0;
    uint32_t maximumIntervalAtUs = 0;
    uint32_t precedingReadUs = 0;
    uint32_t lastReadUs = 0;
  };
  portMUX_TYPE timingMux = portMUX_INITIALIZER_UNLOCKED;
  SamplingTiming samplingTiming;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs);
  void applyCommand(Command command);
  void stopActuator();
};
