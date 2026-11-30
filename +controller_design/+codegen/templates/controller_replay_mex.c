#include "mex.h"
#include "controller_generated_api.h"

/* Replay the firmware API, including its reset, with the same four input ports. */
void mexFunction(int outputCount, mxArray *outputs[], int inputCount,
                 const mxArray *inputs[])
{
    if (inputCount != 3 || outputCount != 1 || !mxIsSingle(inputs[0]) ||
        mxIsComplex(inputs[0]) || mxGetN(inputs[0]) != 4 || !mxIsLogical(inputs[1]) || !mxIsLogical(inputs[2]) ||
        mxGetNumberOfElements(inputs[1]) != mxGetM(inputs[0]) || mxGetNumberOfElements(inputs[2]) != mxGetM(inputs[0])) {
        mexErrMsgIdAndTxt("ControllerVerification:ReplayInputs",
                         "Expected N-by-4 single inputs and matching logical enabled/reset vectors.");
    }
    const mwSize count = mxGetM(inputs[0]);
    const float *samples = mxGetSingles(inputs[0]);
    outputs[0] = mxCreateNumericMatrix(count, 1, mxSINGLE_CLASS, mxREAL);
    float *command = mxGetSingles(outputs[0]);
    const mxLogical *enabled = mxGetLogicals(inputs[1]);
    const mxLogical *reset = mxGetLogicals(inputs[2]);
    controller_generated_reset();
    for (mwSize index = 0; index < count; ++index) {
        if (!enabled[index]) { command[index] = 0.0f; continue; }
        if (reset[index]) controller_generated_reset();
        command[index] = controller_generated_update(
            samples[index], samples[index + count],
            samples[index + 2 * count], samples[index + 3 * count]);
    }
}
