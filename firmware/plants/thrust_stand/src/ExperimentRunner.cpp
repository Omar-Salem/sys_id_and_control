#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    VoltageDividerSensor& newVoltageDivider)
  : actuator(newActuator),
    voltageDivider(newVoltageDivider) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  static_cast<void>(loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t) {
  const float supplyVoltage = voltageDivider.readSourceVoltageVolts();
  const Sample sample = {
    timestampUs,
    sampledCommand,
    { supplyVoltage }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
