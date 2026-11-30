#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(Actuator& newActuator, Encoder& newEncoder)
  : actuator(newActuator), measurement(newEncoder) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  measurement.prime(loopPeriodUs);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs, Command sampledCommand, uint32_t) {
  const auto value = measurement.read(nominalLoopPeriodUs);
  return {timestampUs, sampledCommand, {value.filtered, value.raw}};
}

void ExperimentRunner::applyCommand(Command command) {
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
}
