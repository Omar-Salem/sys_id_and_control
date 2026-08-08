/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * pid_controller_codegen_step.c
 *
 * Code generation for function 'pid_controller_codegen_step'
 *
 */

/* Include files */
#include "pid_controller_codegen_step.h"
#include "pid_controller_codegen_step_data.h"
#include "pid_controller_codegen_step_initialize.h"
#include <math.h>

/* Variable Definitions */
static float controllerState;

/* Function Definitions */
void c_pid_controller_codegen_step_i(void)
{
  controllerState = 0.0F;
}

float pid_controller_codegen_step(float reference, float velocity)
{
  float output;
  float y;
  if (!isInitialized_pid_controller_codegen_step) {
    pid_controller_codegen_step_initialize();
  }
  output = (reference - velocity) * 0.019298615F;
  y = controllerState + output;
  controllerState = output - (-y);
  return fminf(fmaxf(y, 0.0F), 240.0F);
}

/* End of code generation (pid_controller_codegen_step.c) */
