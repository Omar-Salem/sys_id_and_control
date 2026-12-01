#include "ExperimentRunner.h"
#include <cstring>
#include <new>

ExperimentRunner::ExperimentRunner(Actuator& newActuator, Encoder& newEncoder)
  : actuator(newActuator), measurement(newEncoder) {}

void ExperimentRunner::primeSensor(uint32_t loopPeriodUs) {
  measurement.prime(loopPeriodUs);
  OpenLoopCriticalSection lock(frictionMux);
  if (friction) friction->reset();
}

bool ExperimentRunner::configureInput(const uint8_t* bytes,size_t size,size_t commandCount) {
  std::unique_ptr<Friction> next;
  if (size!=0) {
    if (size!=maximumCalibrationSize) return false;
    uint32_t window;
    Friction::Parameters parameters;
    static_assert(sizeof(parameters)==8*sizeof(float),"Calibration contains eight float parameters");
    std::memcpy(&window,bytes,sizeof(window));
    std::memcpy(&parameters,bytes+sizeof(window),sizeof(parameters));
    if (window==0 || window>commandCount) return false;
    for (float value : {parameters.stoppedMotion,parameters.angleQuantum}) {
      if (!std::isfinite(value) || value<=0.0f) return false;
    }
    const bool forwardEnabled = DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT>0;
    for (float value : {parameters.forwardBreakaway,parameters.forwardHold,parameters.minimumForwardMotion}) {
      if (!std::isfinite(value) || (forwardEnabled ? value<=0.0f : value!=0.0f)) return false;
    }
    const bool reverseEnabled = DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT<0;
    for (float value : {parameters.reverseBreakaway,parameters.reverseHold,parameters.minimumReverseMotion}) {
      if (!std::isfinite(value) || (reverseEnabled ? value<=0.0f : value!=0.0f)) return false;
    }
    if (parameters.forwardHold>parameters.forwardBreakaway || parameters.reverseHold>parameters.reverseBreakaway ||
        parameters.forwardBreakaway>DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT ||
        parameters.reverseBreakaway>-DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT) return false;
    next.reset(new(std::nothrow) Friction(parameters,window));
    if (!next || !next->configured()) return false;
  }
  {
    OpenLoopCriticalSection lock(frictionMux);
    friction.swap(next);
    appliedPwm = 0.0f;
  }
  return true;
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs, Command sampledCommand, uint32_t) {
  const auto value = measurement.read(nominalLoopPeriodUs);
  OpenLoopCriticalSection lock(frictionMux);
  if (friction) friction->observe(value.filtered,timestampUs);
  return {timestampUs, sampledCommand, {value.filtered, value.raw, appliedPwm}};
}

void ExperimentRunner::applyCommand(Command command) {
  float effort = static_cast<float>(command[0]);
  {
    OpenLoopCriticalSection lock(frictionMux);
    if (friction) effort = friction->conditionEffort(effort);
    const auto drive = MotorDriveCommand::fromInput(effort,DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT,DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT);
    effort = drive.input;
    appliedPwm = static_cast<float>(drive.direction)*drive.duty;
  }
  actuator.setInput(effort);
}

void ExperimentRunner::stopActuator() {
  {
    OpenLoopCriticalSection lock(frictionMux);
    appliedPwm = 0.0f;
  }
  actuator.stop();
}
