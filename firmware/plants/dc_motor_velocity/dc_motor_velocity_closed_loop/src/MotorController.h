#pragma once

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <Actuator.h>
#include <Encoder.h>
#include <EncoderMeasurement.h>

#include "GeneratedController.h"

#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

class MotorController final {
public:
  MotorController(Actuator& actuator, Encoder& encoder);

  void begin();
  bool setReference(float reference);
  void stop();
  struct Telemetry {
    uint32_t timestampUs = 0;
    float measurementValue = 0.0f;
    float reference = 0.0f;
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
  EncoderMeasurement measurement;
  GeneratedController controller;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

  float reference = 0.0f;
  bool enabled = false;
  Telemetry latestTelemetry;
  bool resetControllerOnNextTick = false;

  struct ControlStateSnapshot {
    float reference = 0.0f;
    bool shouldResetController = false;
    bool enabled = false;
  };

  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);

  void controlTask();
  void tick();
  ControlStateSnapshot readControlStateForTick();
  void writeTelemetry(uint32_t timestampUs, float value, float reference, float pwm);
#ifndef DC_MOTOR_POSITION_CONTROL
  float applyFrictionCompensation(
    float reference,
    float measurementValue,
    float motorOutput) const;
  float applyDirectionalFrictionCompensation(
    float reference,
    float measurementValue,
    float motorOutput,
    float direction,
    float breakawayPwm,
    float coulombPwm,
    float minimumMeaningfulVelocityRadPerSec) const;
#endif
};
