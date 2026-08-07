#pragma once

#include <Arduino.h>

struct VelocityEstimate {
  float velocityRadPerSec = 0.0f;
  float positionRad = 0.0f;
};

class Encoder final {
public:
  void begin();
  VelocityEstimate getVelocityEstimate(uint32_t samplePeriodUs);
  float getAngularVelocity(uint32_t samplePeriodUs);

private:
  static constexpr int pinA = 32;
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float countsPerRevolution = 105.6f;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr float radiansPerCount =
    radiansPerRevolution / countsPerRevolution;

  volatile int64_t encoderCount = 0;
  int64_t lastSampleEncoderCount = 0;

  portMUX_TYPE encoderStateMux = portMUX_INITIALIZER_UNLOCKED;

  static void ARDUINO_ISR_ATTR isrHandler(void* argument);
  void ARDUINO_ISR_ATTR handlePulse();
  int64_t readEncoderCount();
};
