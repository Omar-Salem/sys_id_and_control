#include "PidControllerWrapper.h"

extern "C" {
#include "src/generated_pid_controller/pid_controller_codegen_step.h"
#include "src/generated_pid_controller/pid_controller_codegen_step_initialize.h"
}

void PidControllerWrapper::reset() {
  pid_controller_codegen_step_initialize();
}

float PidControllerWrapper::update(
  float referenceRadPerSec,
  float velocityRadPerSec,
  float dtSeconds) {
  (void)dtSeconds;
  const float output = pid_controller_codegen_step(
    referenceRadPerSec,
    velocityRadPerSec);

  return constrain(output, minimumActuatorInput, maximumActuatorInput);
}
