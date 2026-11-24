#pragma once

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <Actuator.h>
#include <Encoder.h>
#include <ConfiguredEncoderVelocityEstimator.h>
#include <MeasurementFilter.h>

#include "GeneratedController.h"

#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

class VelocityController final {
public:
  VelocityController(Actuator& actuator, Encoder& encoder);

  void begin();
  void setReference(float referenceRadPerSec);
  struct Telemetry {
    uint32_t timestampUs = 0;
    float velocityRadPerSec = 0.0f;
    float referenceRadPerSec = 0.0f;
    float pwmCommand = 0.0f;
  };
  Telemetry readTelemetry();

private:
  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t loopRateHz = DC_MOTOR_CONTROL_LOOP_RATE_HZ;
  static constexpr uint32_t loopPeriodUs = timerBaseClockHz / loopRateHz;
  static constexpr float secondsPerMicrosecond = 0.000001f;
  static constexpr uint8_t hardwareTimerIndex = 0;

  Actuator& actuator;
  Encoder& encoder;
  ConfiguredEncoderVelocityEstimator velocityEstimator;
  MeasurementFilter measurementFilter;
  GeneratedController controller;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

  float referenceRadPerSec = 0.0f;
  Telemetry latestTelemetry;
  bool resetControllerOnNextTick = false;

  struct ControlStateSnapshot {
    float referenceRadPerSec = 0.0f;
    bool shouldResetController = false;
  };

  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);

  void controlTask();
  void tick();
  ControlStateSnapshot readControlStateForTick();
  void writeTelemetry(uint32_t timestampUs, float velocity, float reference, float pwm);
  float applyFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput) const;
  float applyDirectionalFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput,
    float direction,
    float breakawayPwm,
    float coulombPwm,
    float minimumMeaningfulVelocityRadPerSec) const;
};
