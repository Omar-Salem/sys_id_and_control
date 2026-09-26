#pragma once

#if (defined(ENCODER_VELOCITY_ESTIMATOR_HYBRID) && \
     defined(ENCODER_VELOCITY_ESTIMATOR_M_METHOD)) || \
    (defined(ENCODER_VELOCITY_ESTIMATOR_HYBRID) && \
     defined(ENCODER_VELOCITY_ESTIMATOR_T_METHOD)) || \
    (defined(ENCODER_VELOCITY_ESTIMATOR_M_METHOD) && \
     defined(ENCODER_VELOCITY_ESTIMATOR_T_METHOD))
#error "Select exactly one encoder velocity estimator implementation."
#elif defined(ENCODER_VELOCITY_ESTIMATOR_HYBRID)
#include "HybridEncoderVelocityEstimator.h"
using ConfiguredEncoderVelocityEstimator = HybridEncoderVelocityEstimator;
#elif defined(ENCODER_VELOCITY_ESTIMATOR_M_METHOD)
#include "MMethodEncoderVelocityEstimator.h"
using ConfiguredEncoderVelocityEstimator = MMethodEncoderVelocityEstimator;
#elif defined(ENCODER_VELOCITY_ESTIMATOR_T_METHOD)
#include "TMethodEncoderVelocityEstimator.h"
using ConfiguredEncoderVelocityEstimator = TMethodEncoderVelocityEstimator;
#else
#error "Select an encoder velocity estimator implementation."
#endif
