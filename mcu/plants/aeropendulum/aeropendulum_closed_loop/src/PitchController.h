#pragma once

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <Actuator.h>
#include <Bmi160AngleSensor.h>

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT must be set from the active plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT
#error "AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT must be set from the active plant config."
#endif

class PitchController final {
public:
  PitchController(Actuator& actuator, Bmi160AngleSensor& angleSensor);

  void begin();
  void setReference(float referencePitchRad);
  void stop();
  float readPitchRad();

private:
  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t loopRateHz = AEROPENDULUM_CONTROL_LOOP_RATE_HZ;
  static constexpr uint32_t loopPeriodUs = timerBaseClockHz / loopRateHz;
  static constexpr float secondsPerMicrosecond = 0.000001f;
  static constexpr uint8_t hardwareTimerIndex = 0;
  static constexpr float minimumActuatorInput =
    AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT;
  static constexpr float maximumActuatorInput =
    AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT;
  static constexpr float defaultTrimInput = minimumActuatorInput;
  static constexpr float proportionalInputPerRad = 0.0f;
  static constexpr float derivativeInputPerRadPerSec = 0.0f;

  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

  float referencePitchRad = 0.0f;
  float latestPitchRad = 0.0f;
  float previousPitchRad = 0.0f;
  bool enabled = false;
  bool hasPreviousPitch = false;

  struct ControlStateSnapshot {
    float referencePitchRad = 0.0f;
    bool enabled = false;
  };

  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);

  void controlTask();
  void tick();
  ControlStateSnapshot readControlStateForTick();
  void writeLatestPitch(float pitchRad);
  float calculateControlInput(
    float targetPitchRad,
    float pitchRad,
    float pitchRateRadPerSec) const;
  float estimatePitchRate(float pitchRad);
};
