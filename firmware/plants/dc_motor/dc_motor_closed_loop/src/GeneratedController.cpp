#include "GeneratedController.h"

extern "C" {
#include "generated_controller/controller_generated_api.h"
}

void GeneratedController::reset() {
  controller_generated_reset();
}

float GeneratedController::update(
  float referenceRadPerSec,
  float velocityRadPerSec,
  float dtSeconds) {
  (void)dtSeconds;
  return controller_generated_update(
    referenceRadPerSec,
    velocityRadPerSec,
    minimumActuatorInput,
    maximumActuatorInput);
}
