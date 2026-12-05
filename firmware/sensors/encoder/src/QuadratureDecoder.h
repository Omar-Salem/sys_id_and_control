#pragma once

#include <cstdint>

// Count every valid Gray-code transition; the GPIO driver and replay use this state.
class QuadratureDecoder final {
public:
  struct Snapshot {
    int64_t count = 0;
    uint32_t lastPulseTimeUs = 0;
    uint32_t lastPulsePeriodUs = 0;
    uint8_t pulseIntervalCounts = 1;
    int8_t lastPulseDirection = 1;
    bool hasLastPulseTime = false;
    bool hasPulsePeriod = false;
  };

  void reset(uint8_t state) {
    lastState = state;
    value = Snapshot{};
    consecutiveTransitions = 0;
  }

  inline __attribute__((always_inline)) void observe(uint8_t state, uint32_t nowUs) {
    const uint8_t changed = lastState ^ state;
    if (changed == 0) {
      return;
    }
    if (changed == 0x03) {
      // Both bits changed: the skipped path has unknown displacement and timing.
      lastState = state;
      value.hasLastPulseTime = false;
      value.hasPulsePeriod = false;
      value.lastPulsePeriodUs = 0;
      consecutiveTransitions = 0;
      return;
    }

    // For adjacent states, previous A XOR current B determines direction.
    const int8_t direction = (((lastState >> 1) ^ state) & 0x01) ? -1 : 1;
    lastState = state;
    if (!value.hasLastPulseTime || direction != value.lastPulseDirection) {
      consecutiveTransitions = 0;
    }
    // Match the same A/B phase one full cycle apart to reject unequal edge spacing.
    const uint32_t periodUs = nowUs - phaseTimesUs[state];
    value.hasPulsePeriod = consecutiveTransitions == transitionsPerCycle && periodUs > 0;
    phaseTimesUs[state] = nowUs;
    if (consecutiveTransitions < transitionsPerCycle) {
      ++consecutiveTransitions;
    }
    value.pulseIntervalCounts = transitionsPerCycle;
    value.lastPulsePeriodUs = value.hasPulsePeriod ? periodUs : 0;
    value.lastPulseTimeUs = nowUs;
    value.lastPulseDirection = direction;
    value.hasLastPulseTime = true;
    value.count += direction;
  }

  Snapshot snapshot() const { return value; }

  inline __attribute__((always_inline)) void observeRisingA(bool channelBHigh, uint32_t nowUs) {
    const int8_t direction = channelBHigh ? -1 : 1;
    const uint32_t periodUs = nowUs - value.lastPulseTimeUs;
    value.hasPulsePeriod = value.hasLastPulseTime &&
      direction == value.lastPulseDirection && periodUs > 0;
    value.lastPulsePeriodUs = value.hasPulsePeriod ? periodUs : 0;
    value.lastPulseTimeUs = nowUs;
    value.lastPulseDirection = direction;
    value.hasLastPulseTime = true;
    value.count += value.lastPulseDirection;
  }

private:
  static constexpr uint8_t transitionsPerCycle = 4;
  uint32_t phaseTimesUs[transitionsPerCycle]{};
  uint8_t consecutiveTransitions = 0;
  uint8_t lastState = 0;
  Snapshot value;
};
