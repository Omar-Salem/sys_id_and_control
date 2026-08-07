#pragma once

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <Actuator.h>
#include <VelocitySensor.h>

#include "PidControllerWrapper.h"

class VelocityController final {
public:
  VelocityController(Actuator& actuator, VelocitySensor& velocitySensor);

  void begin();
  void setReference(float referenceRadPerSec);
  float readVelocity();

private:
  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t loopRateHz = 100;
  static constexpr uint32_t loopPeriodUs = timerBaseClockHz / loopRateHz;
  static constexpr float secondsPerMicrosecond = 0.000001f;
  static constexpr uint8_t hardwareTimerIndex = 0;

  Actuator& actuator;
  VelocitySensor& velocitySensor;
  PidControllerWrapper controller;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;

  volatile float referenceRadPerSec = 0.0f;
  volatile float latestVelocityRadPerSec = 0.0f;

  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);

  void controlTask();
  void tick();
  float applyForwardFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput) const;
};
