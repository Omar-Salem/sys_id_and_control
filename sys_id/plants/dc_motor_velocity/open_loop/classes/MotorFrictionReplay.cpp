#include "mex.h"
#include "MotorFrictionCompensation.h"

void mexFunction(int outputs, mxArray* result[], int inputs, const mxArray* arguments[]) {
  if (inputs != 5 || outputs != 3) {
    mexErrMsgIdAndTxt("MotorFriction:Arguments", "Expected measurements, references, effort, parameters and timestamps; returns controller effort, motion and conditioned experiment effort.");
  }
  const std::size_t count = mxGetNumberOfElements(arguments[0]);
  if (!mxIsSingle(arguments[0]) || !mxIsSingle(arguments[1]) || !mxIsSingle(arguments[2]) ||
      !mxIsSingle(arguments[3]) || mxGetNumberOfElements(arguments[1]) != count ||
      mxGetNumberOfElements(arguments[2]) != count || mxGetNumberOfElements(arguments[3]) != 8) {
    mexErrMsgIdAndTxt("MotorFriction:Shape", "Single-precision vectors must have matching lengths and eight calibration parameters.");
  }
  using Friction = MotorFrictionCompensation<POSITION_CONTROL>;
  const float* parameters = mxGetSingles(arguments[3]);
  Friction friction({parameters[0],parameters[1],parameters[2],parameters[3],parameters[4],
    parameters[5],parameters[6],parameters[7]},MOTION_WINDOW_SAMPLES);
  if (!friction.configured()) mexErrMsgIdAndTxt("MotorFriction:Memory","Cannot allocate the measured motion window.");
  if (!mxIsUint32(arguments[4]) || mxGetNumberOfElements(arguments[4]) != count) {
    mexErrMsgIdAndTxt("MotorFriction:Timestamps", "Recorded timestamps must be uint32 and match the measurements.");
  }
  const uint32_t* time = mxGetUint32s(arguments[4]);
  result[0] = mxCreateNumericMatrix(count,1,mxSINGLE_CLASS,mxREAL);
  result[1] = mxCreateNumericMatrix(count,1,mxSINGLE_CLASS,mxREAL);
  result[2] = mxCreateNumericMatrix(count,1,mxSINGLE_CLASS,mxREAL);
  float* effort = mxGetSingles(result[0]);
  float* motion = mxGetSingles(result[1]);
  float* conditioned = mxGetSingles(result[2]);
  const float* measured = mxGetSingles(arguments[0]);
  const float* reference = mxGetSingles(arguments[1]);
  const float* input = mxGetSingles(arguments[2]);
  for (std::size_t index=0; index<count; ++index) {
    friction.observe(measured[index],time[index]);
    effort[index] = friction.apply(reference[index],measured[index],input[index]);
    motion[index] = friction.measuredMotion();
    conditioned[index] = friction.conditionEffort(input[index]);
  }
}
