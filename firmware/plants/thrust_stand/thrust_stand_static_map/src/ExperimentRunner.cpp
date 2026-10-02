#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Hx711LoadCellSensor& newLoadCell,
    VoltageDividerSensor& newVoltageDivider)
  : actuator(newActuator),
    loadCell(newLoadCell),
    voltageDivider(newVoltageDivider) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  static_cast<void>(loopPeriodUs);
  loadCell.update();
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  static_cast<void>(elapsedSinceLastTickUs);
  loadCell.update();
  const float thrust = loadCell.readCalibratedValue();
  const float supplyVoltage = voltageDivider.readSourceVoltageVolts();
  const Sample sample = {
    timestampUs,
    sampledCommand,
    { thrust, supplyVoltage }
  };

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
