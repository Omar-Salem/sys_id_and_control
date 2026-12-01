#pragma once
#include <cmath>
#include <cstdint>
#include "Actuator.h"
#include "MotorFrictionCompensation.h"

template <bool PositionControl>
class MotorControlState final {
public:
  struct Snapshot { float reference; bool enabled; bool shouldResetController; };
  bool setReference(float value) {
    if (!std::isfinite(value)) { stop(); return false; }
    if (!enabled) resetRequested = true;
    reference = value;
    enabled = PositionControl || reference != 0.0f;
    return true;
  }
  void stop() { enabled = false; resetRequested = true; }
  bool isEnabled() const { return enabled; }
  Snapshot snapshot() {
    const Snapshot result{reference,enabled,resetRequested};
    resetRequested = false;
    return result;
  }
private:
  float reference = 0.0f;
  bool enabled = false;
  bool resetRequested = false;
};

template <bool PositionControl, std::size_t WindowSamples, class Controller>
class MotorControlRuntime final {
public:
  using State = MotorControlState<PositionControl>;
  using Friction = MotorFrictionCompensation<PositionControl>;
  static typename Friction::Parameters configuredFriction() {
    return {static_cast<float>(DC_MOTOR_FORWARD_BREAKAWAY_PWM),
      static_cast<float>(DC_MOTOR_FORWARD_COULOMB_PWM),
      static_cast<float>(DC_MOTOR_REVERSE_BREAKAWAY_PWM),
      static_cast<float>(DC_MOTOR_REVERSE_COULOMB_PWM),
      static_cast<float>(DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC),
      static_cast<float>(DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC),
      static_cast<float>(DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC),
      static_cast<float>(2.0*std::acos(-1.0)/DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION)};
  }
  struct Tick {
    float pid = 0.0f;
    float compensated = 0.0f;
    float command = 0.0f;
    float motion = 0.0f;
    bool valid = true;
  };
  MotorControlRuntime(Controller& controller,const typename Friction::Parameters& parameters,
      float minimum,float maximum)
    : controller(controller),friction(parameters,WindowSamples),minimum(minimum),maximum(maximum) {}
  Tick update(const typename State::Snapshot& state,float measured,uint32_t time,float dt) {
    Tick result;
    friction.observe(measured,time);
    result.valid = std::isfinite(measured) && friction.configured();
    if (!result.valid || !state.enabled) return result;
    if (state.shouldResetController) { controller.reset(); friction.reset(); }
    result.motion = friction.measuredMotion();
    result.pid = controller.update(state.reference,measured,dt);
    result.compensated = friction.apply(state.reference,measured,result.pid);
    result.valid = std::isfinite(result.pid) && std::isfinite(result.compensated);
    if (result.valid) result.command = MotorDriveCommand::fromInput(result.compensated,minimum,maximum).input;
    return result;
  }
  MotorDriveCommand commit(const Tick& tick,bool stillEnabled) const {
    return MotorDriveCommand::fromInput(stillEnabled && tick.valid ? tick.command : 0.0f,minimum,maximum);
  }
private:
  Controller& controller;
  Friction friction;
  float minimum;
  float maximum;
};
