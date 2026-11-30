#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

// Motor-owned kernel shared by firmware and recorded-data host verification.
template <bool PositionControl, std::size_t MotionWindowSamples>
class MotorFrictionCompensation final {
public:
  struct Parameters {
    float forwardBreakaway;
    float forwardHold;
    float reverseBreakaway;
    float reverseHold;
    float minimumForwardMotion;
    float minimumReverseMotion;
    float stoppedMotion;
    float angleQuantum;
  };

  explicit MotorFrictionCompensation(const Parameters& parameters)
    : parameters(parameters) {
    static_assert(MotionWindowSamples > 0, "Measured motion window must be positive");
  }

  void reset() {
    next = 0;
    count = 0;
    ready = false;
    motion = 0.0f;
  }

  void observe(float measurement, uint32_t timestampUs) {
    motion = measurement;
    if (PositionControl) {
      if (count == MotionWindowSamples) {
        ready = true;
        motion = (measurement - history[next]) /
          (static_cast<uint32_t>(timestampUs-historyTime[next])*1.0e-6f);
      } else {
        motion = 0.0f;
        ++count;
      }
      history[next] = measurement;
      historyTime[next] = timestampUs;
      next = (next + 1) % MotionWindowSamples;
    }
  }

  float measuredMotion() const { return motion; }

  float apply(float reference, float measurement, float effort) const {
    const float demand = PositionControl ? reference - measurement : reference;
    if (demand == 0.0f ||
        (PositionControl && (!ready ||
          std::fabs(demand) <= parameters.angleQuantum))) {
      return effort;
    }
    const float direction = demand > 0.0f ? 1.0f : -1.0f;
    const float minimumMotion = direction > 0.0f
      ? parameters.minimumForwardMotion : parameters.minimumReverseMotion;
    if ((!PositionControl && direction*demand < minimumMotion) || direction*effort <= 0.0f) {
      return effort;
    }
    const float breakaway = direction > 0.0f
      ? parameters.forwardBreakaway : parameters.reverseBreakaway;
    const float hold = direction > 0.0f ? parameters.forwardHold : parameters.reverseHold;
    const float floor = direction*motion <= parameters.stoppedMotion ? breakaway : hold;
    return direction*effort < floor ? direction*floor : effort;
  }

private:
  Parameters parameters;
  std::array<float, PositionControl ? MotionWindowSamples : 1> history{};
  std::array<uint32_t, PositionControl ? MotionWindowSamples : 1> historyTime{};
  std::size_t next = 0;
  std::size_t count = 0;
  bool ready = false;
  float motion = 0.0f;
};
