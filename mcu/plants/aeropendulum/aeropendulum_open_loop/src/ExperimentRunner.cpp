#include "ExperimentRunner.h"

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  static_cast<void>(loopPeriodUs);
  const float pitchRad = angleSensor.readPitchRad();
  horizonProtectionTripped = isPastHorizon(pitchRad);
  lastActuatorCommand =
    static_cast<Command>(AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command sampledCommand,
    uint32_t elapsedSinceLastTickUs) {
  static_cast<void>(sampledCommand);
  static_cast<void>(elapsedSinceLastTickUs);
  const float pitchRad = angleSensor.readPitchRad();
  const Sample sample = {
    timestampUs,
    lastActuatorCommand,
    pitchRad
  };

  if (isPastHorizon(pitchRad)) {
    horizonProtectionTripped = true;
    stopActuator();
  }

  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  lastActuatorCommand = protectedCommand(command);
  actuator.setInput(static_cast<float>(lastActuatorCommand));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
  lastActuatorCommand =
    static_cast<Command>(AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT);
}

ExperimentRunner::Command ExperimentRunner::protectedCommand(
    Command requestedCommand) const {
  if (horizonProtectionTripped) {
    return static_cast<Command>(AEROPENDULUM_ACTUATOR_INPUT_LOWER_LIMIT);
  }

  return requestedCommand;
}

bool ExperimentRunner::isPastHorizon(float pitchRad) const {
  constexpr float horizonAngleRad = AEROPENDULUM_HORIZON_ANGLE_RAD;

  if (horizonAngleRad < 0.0f) {
    return pitchRad <= horizonAngleRad;
  }

  return pitchRad >= horizonAngleRad;
}
