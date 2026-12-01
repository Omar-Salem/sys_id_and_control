#include "mex.h"
#include "QuadratureDecoder.h"

void mexFunction(int outputs, mxArray* result[], int inputs, const mxArray* arguments[]) {
  if (inputs != 3 || outputs != 4 || !mxIsUint8(arguments[0]) || !mxIsUint32(arguments[1]) ||
      !mxIsLogicalScalar(arguments[2]) ||
      mxGetNumberOfElements(arguments[0]) == 0 ||
      mxGetNumberOfElements(arguments[0]) != mxGetNumberOfElements(arguments[1])) {
    mexErrMsgIdAndTxt("EncoderReplay:Contract", "Supply recorded uint8 A/B states, uint32 timestamps and a logical quadrature selection; request count, period, validity and direction.");
  }
  const auto* states = static_cast<const uint8_t*>(mxGetData(arguments[0]));
  const auto* timestamps = static_cast<const uint32_t*>(mxGetData(arguments[1]));
  const size_t count = mxGetNumberOfElements(arguments[0]);
  result[0] = mxCreateNumericMatrix(count, 1, mxINT64_CLASS, mxREAL);
  result[1] = mxCreateNumericMatrix(count, 1, mxUINT32_CLASS, mxREAL);
  result[2] = mxCreateLogicalMatrix(count, 1);
  result[3] = mxCreateNumericMatrix(count, 1, mxINT8_CLASS, mxREAL);
  auto* positions = static_cast<int64_t*>(mxGetData(result[0]));
  auto* periods = static_cast<uint32_t*>(mxGetData(result[1]));
  auto* valid = mxGetLogicals(result[2]);
  auto* directions = static_cast<int8_t*>(mxGetData(result[3]));
  QuadratureDecoder decoder;
  const bool quadrature = mxIsLogicalScalarTrue(arguments[2]);
  decoder.reset(states[0]);
  for (size_t index = 0; index < count; ++index) {
    if (states[index] > 3) {
      mexErrMsgIdAndTxt("EncoderReplay:State", "Recorded A/B states must be two-bit values.");
    }
    if (index > 0) {
      if (quadrature) {
        decoder.observe(states[index], timestamps[index]);
      } else if ((states[index - 1] & 2U) == 0 && (states[index] & 2U) != 0) {
        decoder.observeRisingA((states[index] & 1U) != 0, timestamps[index]);
      }
    }
    const auto snapshot = decoder.snapshot();
    positions[index] = snapshot.count;
    periods[index] = snapshot.lastPulsePeriodUs;
    valid[index] = snapshot.hasPulsePeriod;
    directions[index] = snapshot.lastPulseDirection;
  }
}
