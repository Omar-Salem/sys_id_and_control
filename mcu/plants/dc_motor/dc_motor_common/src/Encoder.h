#pragma once

#include <Arduino.h>

#include "VelocityEstimate.h"

#ifndef DC_MOTOR_ENCODER_COUNTS_PER_REVOLUTION
#define DC_MOTOR_ENCODER_COUNTS_PER_REVOLUTION 105.6f
#endif

class Encoder final {
public:
  void begin();
  int64_t getCount();
  VelocityEstimate getVelocityEstimate(uint32_t samplePeriodUs);
  float getAngularVelocity(uint32_t samplePeriodUs);

private:
  struct EncoderSnapshot {
    int64_t encoderCount = 0;
    uint32_t lastPulseTimeUs = 0;
    uint32_t lastPulsePeriodUs = 0;
    int8_t lastPulseDirection = 1;
    bool hasLastPulseTime = false;
    bool hasPulsePeriod = false;
  };

  struct PeriodVelocity {
    float velocityRadPerSec = 0.0f;
    bool valid = false;
  };

  static constexpr int pinA = 32;
  static constexpr int pinB = 33;
  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float countsPerRevolution =
    DC_MOTOR_ENCODER_COUNTS_PER_REVOLUTION;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr float radiansPerCount =
    radiansPerRevolution / countsPerRevolution;
  static constexpr float countQuantizationUncertaintyCounts = 0.5f;
  static constexpr float pulsePeriodQuantizationUncertaintyUs = 1.0f;
  static constexpr uint32_t stalePulsePeriodMultiplier = 4;
  static constexpr uint32_t minimumStoppedPulseAgeUs = 100000;

  volatile int64_t encoderCount = 0;
  volatile uint32_t lastPulseTimeUs = 0;
  volatile uint32_t lastPulsePeriodUs = 0;
  volatile int8_t lastPulseDirection = 1;
  volatile bool hasLastPulseTime = false;
  volatile bool hasPulsePeriod = false;
  int64_t lastSampleEncoderCount = 0;

  portMUX_TYPE encoderStateMux = portMUX_INITIALIZER_UNLOCKED;

  static void ARDUINO_ISR_ATTR isrHandler(void* argument);
  void ARDUINO_ISR_ATTR handlePulse();
  int8_t ARDUINO_ISR_ATTR readPulseDirection() const;
  EncoderSnapshot readEncoderSnapshot();
  VelocityEstimate estimateVelocity(
    uint32_t nowUs,
    uint32_t samplePeriodUs,
    const EncoderSnapshot& snapshot,
    int64_t deltaCount) const;
  PeriodVelocity calculatePeriodVelocity(
    uint32_t nowUs,
    const EncoderSnapshot& snapshot) const;
  float calculateCountVelocity(
    int64_t deltaCount,
    uint32_t samplePeriodUs) const;
  float blendVelocity(
    float periodVelocityRadPerSec,
    float countVelocityRadPerSec,
    uint32_t pulsePeriodUs,
    uint32_t samplePeriodUs) const;
  float calculateCountVelocityUncertainty(uint32_t samplePeriodUs) const;
  float calculatePeriodVelocityUncertainty(uint32_t pulsePeriodUs) const;
  static uint32_t elapsedMicros(uint32_t startUs, uint32_t endUs);
  static uint32_t stalePulseAgeLimitUs(uint32_t pulsePeriodUs);
  static uint32_t maximumUint32(uint32_t firstValue, uint32_t secondValue);
};
