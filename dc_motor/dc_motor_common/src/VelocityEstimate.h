#pragma once

#include <Arduino.h>

enum class VelocityMethod : uint8_t {
  invalid = 0,
  countPerSample = 1,
  periodBetweenPulses = 2,
  hybridBlend = 3,
  heldLastPeriod = 4,
  zeroNoRecentEdge = 5
};

struct VelocityEstimate {
  float velocityRadPerSec = 0.0f;
  float positionRad = 0.0f;
  int64_t deltaCount = 0;
  uint32_t dtUs = 0;
  uint8_t velocityMethod = static_cast<uint8_t>(VelocityMethod::invalid);
  bool estimatorValid = false;
};
