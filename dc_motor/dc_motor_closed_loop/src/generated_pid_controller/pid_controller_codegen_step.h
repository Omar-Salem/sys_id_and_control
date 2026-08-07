/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * pid_controller_codegen_step.h
 *
 * Code generation for function 'pid_controller_codegen_step'
 *
 */

#ifndef PID_CONTROLLER_CODEGEN_STEP_H
#define PID_CONTROLLER_CODEGEN_STEP_H

/* Include files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void c_pid_controller_codegen_step_i(void);

extern float pid_controller_codegen_step(float reference, float velocity);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (pid_controller_codegen_step.h) */
