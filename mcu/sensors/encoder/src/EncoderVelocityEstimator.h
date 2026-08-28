#pragma once

#include <Arduino.h>

#include "Encoder.h"

#ifndef SYS_ID_ENCODER_COUNTS_PER_REVOLUTION
#error "SYS_ID_ENCODER_COUNTS_PER_REVOLUTION must be set from the active encoder config."
#endif

class EncoderVelocityEstimator final {
public:
  float estimateAngularVelocity(
    Encoder& encoder,
    uint32_t samplePeriodUs);

private:
  struct PeriodVelocity {
    float velocityRadPerSec = 0.0f;
    bool valid = false;
  };

  static constexpr float radiansPerRevolution = 6.28318530718f;
  static constexpr float countsPerRevolution =
    SYS_ID_ENCODER_COUNTS_PER_REVOLUTION;
  static constexpr float microsecondsPerSecond = 1000000.0f;
  static constexpr float radiansPerCount =
    radiansPerRevolution / countsPerRevolution;
  static constexpr float countQuantizationUncertaintyCounts = 0.5f;
  static constexpr float pulsePeriodQuantizationUncertaintyUs = 1.0f;
  static constexpr uint32_t stalePulsePeriodMultiplier = 4;
  static constexpr uint32_t minimumStoppedPulseAgeUs = 100000;

  int64_t lastSampleEncoderCount = 0;

  float estimateFromSnapshot(
    uint32_t nowUs,
    uint32_t samplePeriodUs,
    const Encoder::Snapshot& snapshot);
  PeriodVelocity calculatePeriodVelocity(
    uint32_t nowUs,
    const Encoder::Snapshot& snapshot) const;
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
