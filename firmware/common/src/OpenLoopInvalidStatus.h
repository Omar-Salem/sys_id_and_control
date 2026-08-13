#pragma once

#include <Arduino.h>

enum class OpenLoopInvalidReason : uint8_t {
  none = 0,
  commandUnderflow = 1,
  controlTickOverrun = 2,
  resultBufferFull = 3
};

struct OpenLoopInvalidStatus {
  OpenLoopInvalidReason reason = OpenLoopInvalidReason::none;
  uint32_t detail = 0;
  uint32_t producedSampleCount = 0;
};
