#pragma once

#if defined(ENCODER_VELOCITY_ESTIMATOR_M_METHOD)
#include "MMethodEncoderVelocityEstimator.h"
using ConfiguredEncoderVelocityEstimator = MMethodEncoderVelocityEstimator;
#else
#include "HybridEncoderVelocityEstimator.h"
using ConfiguredEncoderVelocityEstimator = HybridEncoderVelocityEstimator;
#endif
