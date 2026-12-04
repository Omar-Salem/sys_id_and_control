#pragma once
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <Actuator.h>
#include <Encoder.h>
#include <EncoderMeasurement.h>
#include <MotorControlRuntime.h>
#include "GeneratedController.h"
#ifndef DC_MOTOR_CONTROL_LOOP_RATE_HZ
#error "DC_MOTOR_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif
class MotorController final {
public:
  MotorController(Actuator& actuator,Encoder& encoder);
  void begin();
  bool setReference(float reference);
  void stop();
  struct Telemetry {
    uint32_t timestampUs = 0;
    float measurementValue = 0.0f;
    float reference = 0.0f;
    float pwmCommand = 0.0f;
    bool timingFault = false;
    uint32_t missedReleases = 0;
    uint32_t elapsedSinceReleaseUs = 0;
  };
  Telemetry readTelemetry();
private:
  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t loopRateHz = DC_MOTOR_CONTROL_LOOP_RATE_HZ;
  static constexpr uint32_t loopPeriodUs = timerBaseClockHz/loopRateHz;
  static constexpr float secondsPerMicrosecond = 0.000001f;
  static constexpr uint8_t hardwareTimerIndex = 0;
  Actuator& actuator;
  EncoderMeasurement measurement;
  GeneratedController controller;
#ifdef DC_MOTOR_POSITION_CONTROL
  using Runtime = MotorControlRuntime<true,DC_MOTOR_MOTION_WINDOW_SAMPLES,GeneratedController>;
#else
  using Runtime = MotorControlRuntime<false,DC_MOTOR_MOTION_WINDOW_SAMPLES,GeneratedController>;
#endif
  Runtime runtime;
  Runtime::State controlState;
  using ControlStateSnapshot = Runtime::State::Snapshot;
  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
  Telemetry latestTelemetry;
#ifdef DC_MOTOR_POSITION_CONTROL
  float positionOrigin = 0.0f;
  bool positionOriginInitialized = false;
#endif
  volatile uint32_t releaseSequence = 0;
  volatile uint32_t releaseTimestampUs = 0;
  uint32_t handledSequence = 0;
  void latchTimingFault(uint32_t missedReleases,uint32_t elapsedUs);
  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);
  void controlTask();
  void tick();
  void writeTelemetry(uint32_t timestampUs,float value,float reference,float pwm);
};
