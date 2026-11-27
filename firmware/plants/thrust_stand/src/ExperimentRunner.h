#pragma once

#include <Actuator.h>
#include <Ina226Sensor.h>
#include <OpenLoopExperimentRunner.h>
#include <ResultSample.h>
#include <math.h>

using ExperimentResultSample = ResultSample<uint16_t, 1, 2>;

class ExperimentRunner final
  : public OpenLoopExperimentRunner<ExperimentRunner, ExperimentResultSample::Input,
      ExperimentResultSample, THRUST_STAND_CONTROL_LOOP_RATE_HZ> {
public:
  using Base = OpenLoopExperimentRunner<ExperimentRunner, ExperimentResultSample::Input,
    ExperimentResultSample, THRUST_STAND_CONTROL_LOOP_RATE_HZ>;
  using Command = Base::Command;
  using Sample = Base::Sample;

  ExperimentRunner(Actuator& newActuator, Ina226Sensor& newSensor)
    : actuator(newActuator), sensor(newSensor) {}

private:
  friend Base;
  Actuator& actuator;
  Ina226Sensor& sensor;
  bool sensorFault = false;

  void primeSensor(uint32_t) {}

  Sample readSample(uint32_t timestampUs, Command sampledCommand, uint32_t) {
    const float voltage = sensor.readBusVoltageVolts();
    const float current = sensor.readCurrentMilliamps();
    if (!isfinite(voltage) || !isfinite(current)) {
      sensorFault = true;
      actuator.stop();
    }
    return {timestampUs, sampledCommand, {voltage, current}};
  }

  void applyCommand(Command command) {
    if (sensorFault) actuator.stop();
    else actuator.setInput(static_cast<float>(command[0]));
  }

  void stopActuator() { actuator.stop(); }
};
