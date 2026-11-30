#include "GeneratedController.h"

#if __has_include(<controller_generated_api.h>)
extern "C" {
#include <controller_generated_api.h>
}

void GeneratedController::reset() {
  controller_generated_reset();
}

float GeneratedController::update(
  float reference,
  float measurement,
  float dtSeconds) {
  (void)dtSeconds;
  return controller_generated_update(
    reference,
    measurement,
    minimumActuatorInput,
    maximumActuatorInput);
}

#else
#error "Run this plant's hardware identification to generate its verified controller before building closed-loop firmware."
#endif
