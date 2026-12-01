#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Encoder.h>
#include <EncoderMeasurement.h>
#include <MotorFrictionCompensation.h>
#include <memory>
#include <OpenLoopExperimentRunner.h>

#include <ResultSample.h>

#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

using ExperimentResultSample = ResultSample<int16_t, 1, 3>;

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
#ifdef DC_MOTOR_POSITION_CONTROL
  using Friction = MotorFrictionCompensation<true>;
#else
  using Friction = MotorFrictionCompensation<false>;
#endif
  static constexpr size_t maximumCalibrationSize = sizeof(uint32_t)+sizeof(Friction::Parameters);
  bool configureInput(const uint8_t* bytes,size_t size,size_t commandCount);

  ExperimentRunner(Actuator& actuator, Encoder& encoder);

private:
  friend Base;

  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t nominalLoopPeriodUs =
    timerBaseClockHz / DC_MOTOR_CONTROL_LOOP_RATE_HZ;

  Actuator& actuator;
  EncoderMeasurement measurement;
  std::unique_ptr<Friction> friction;
  portMUX_TYPE frictionMux = portMUX_INITIALIZER_UNLOCKED;
  float appliedPwm = 0.0f;

  void primeSensor(uint32_t loopPeriodUs);
  Sample readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t);
  void applyCommand(Command command);
  void stopActuator();
};
