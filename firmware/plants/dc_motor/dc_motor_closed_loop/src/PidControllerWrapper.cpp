#include "PidControllerWrapper.h"

extern "C" {
#include "generated_pid_controller/pid_controller_generated_api.h"
}

void PidControllerWrapper::reset() {
  pid_controller_generated_reset();
}

float PidControllerWrapper::update(
  float referenceRadPerSec,
  float velocityRadPerSec,
  float dtSeconds) {
  (void)dtSeconds;
  return pid_controller_generated_update(
    referenceRadPerSec,
    velocityRadPerSec,
    minimumActuatorInput,
    maximumActuatorInput);
}
