#include "mex.h"
#include "controller_generated_api.h"

/* Replay the firmware API, including its reset, with the same four input ports. */
void mexFunction(int outputCount, mxArray *outputs[], int inputCount,
                 const mxArray *inputs[])
{
    if (inputCount != 1 || outputCount != 1 || !mxIsSingle(inputs[0]) ||
        mxIsComplex(inputs[0]) || mxGetN(inputs[0]) != 4) {
        mexErrMsgIdAndTxt("ControllerVerification:ReplayInputs",
                         "Expected one real single N-by-4 input and one output.");
    }
    const mwSize count = mxGetM(inputs[0]);
    const float *samples = mxGetSingles(inputs[0]);
    outputs[0] = mxCreateNumericMatrix(count, 1, mxSINGLE_CLASS, mxREAL);
    float *command = mxGetSingles(outputs[0]);
    controller_generated_reset();
    for (mwSize index = 0; index < count; ++index) {
        command[index] = controller_generated_update(
            samples[index], samples[index + count],
            samples[index + 2 * count], samples[index + 3 * count]);
    }
}
