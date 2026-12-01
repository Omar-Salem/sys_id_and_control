#pragma once

#include <memory>
#include <new>
#include <cmath>
#include <cstddef>
#include <cstdint>

// Motor-owned kernel shared by firmware and recorded-data host verification.
template <bool PositionControl>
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

  MotorFrictionCompensation(const Parameters& parameters,std::size_t windowSamples)
    : parameters(parameters),windowSamples(windowSamples),
      history(PositionControl && windowSamples>0 ? new(std::nothrow) History[windowSamples] : nullptr) {}

  bool configured() const { return windowSamples>0 && (!PositionControl || history!=nullptr); }

  void reset() {
    next = 0;
    count = 0;
    ready = false;
    motion = 0.0f;
    measurementValid = true;
  }

  void observe(float measurement, uint32_t timestampUs) {
    measurementValid = configured() && std::isfinite(measurement);
    if (!measurementValid) { motion=0.0f; ready=false; return; }
    motion = measurement;
    if (PositionControl) {
      if (count == windowSamples) {
        const uint32_t elapsed = timestampUs-history[next].time;
        if (elapsed==0) { measurementValid=false; ready=false; return; }
        ready = true;
        motion = (measurement-history[next].measurement)/(elapsed*1.0e-6f);
      } else {
        motion = 0.0f;
        ++count;
      }
      history[next] = {measurement,timestampUs};
      next = (next+1)%windowSamples;
    }
  }

  float measuredMotion() const { return motion; }

  float apply(float reference, float measurement, float effort) const {
    if (!configured() || !measurementValid) return 0.0f;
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
    return directedEffort(effort,direction);
  }

  float conditionEffort(float effort) const {
    if (!configured() || !measurementValid || !std::isfinite(effort)) return 0.0f;
    if (effort==0.0f || (PositionControl && !ready)) return effort;
    return directedEffort(effort,effort>0.0f ? 1.0f : -1.0f);
  }

private:
  float directedEffort(float effort,float direction) const {
    const float breakaway = direction > 0.0f
      ? parameters.forwardBreakaway : parameters.reverseBreakaway;
    const float hold = direction > 0.0f ? parameters.forwardHold : parameters.reverseHold;
    const float floor = direction*motion <= parameters.stoppedMotion ? breakaway : hold;
    return direction*effort < floor ? direction*floor : effort;
  }

  struct History { float measurement; uint32_t time; };
  Parameters parameters;
  std::size_t windowSamples;
  std::unique_ptr<History[]> history;
  std::size_t next = 0;
  std::size_t count = 0;
  bool ready = false;
  float motion = 0.0f;
  bool measurementValid = true;
};
