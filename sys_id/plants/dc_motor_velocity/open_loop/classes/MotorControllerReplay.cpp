#include "mex.h"
#include "GeneratedController.h"
#include "MotorControlRuntime.h"

void mexFunction(int outputs,mxArray* result[],int inputs,const mxArray* args[]) {
  if (inputs!=3 || outputs!=1 || !mxIsSingle(args[0]) || mxGetN(args[0])!=2 ||
      !mxIsUint32(args[1]) || !mxIsLogical(args[2]) || mxGetN(args[2])!=3) {
    mexErrMsgIdAndTxt("MotorController:ReplayInputs","Expected N-by-2 single reference/measurement, uint32 timestamps, N-by-3 logical command/stop/interlock events, using the compiled calibration.");
  }
  const mwSize count=mxGetM(args[0]);
  if (mxGetNumberOfElements(args[1])!=count || mxGetM(args[2])!=count) {
    mexErrMsgIdAndTxt("MotorController:ReplayCount","Replay inputs must have matching sample counts.");
  }
  using Runtime=MotorControlRuntime<POSITION_CONTROL,MOTION_WINDOW_SAMPLES,GeneratedController>;
  GeneratedController controller;
  Runtime runtime(controller,Runtime::configuredFriction(),
    GeneratedController::minimumActuatorInput,GeneratedController::maximumActuatorInput);
  Runtime::State state;
  const float* samples=mxGetSingles(args[0]);
  const uint32_t* time=mxGetUint32s(args[1]);
  const mxLogical* events=mxGetLogicals(args[2]);
  result[0]=mxCreateNumericMatrix(count,9,mxSINGLE_CLASS,mxREAL);
  float* values=mxGetSingles(result[0]);
  for (mwSize index=0;index<count;++index) {
    if (events[index+count]) state.stop();
    if (events[index]) state.setReference(samples[index]);
    const auto snapshot=state.snapshot();
    const auto tick=runtime.update(snapshot,samples[index+count],time[index],SAMPLE_TIME_SECONDS);
    if (!tick.valid) state.stop();
    if (events[index+2*count]) state.stop();
    const auto drive=runtime.commit(tick,state.isEnabled());
    values[index]=tick.pid;
    values[index+count]=tick.compensated;
    values[index+2*count]=drive.input;
    values[index+3*count]=static_cast<float>(drive.duty);
    values[index+4*count]=static_cast<float>(drive.direction);
    values[index+5*count]=tick.motion;
    values[index+6*count]=snapshot.enabled;
    values[index+7*count]=snapshot.shouldResetController && snapshot.enabled;
    values[index+8*count]=tick.valid;
  }
}
