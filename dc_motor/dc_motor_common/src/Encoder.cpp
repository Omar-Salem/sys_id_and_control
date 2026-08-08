#include "Encoder.h"

void ARDUINO_ISR_ATTR Encoder::isrHandler(void* argument) {
  Encoder* encoder = static_cast<Encoder*>(argument);

  if (encoder == nullptr) {
    return;
  }

  encoder->handlePulse();
}

void ARDUINO_ISR_ATTR Encoder::handlePulse() {
  const uint32_t nowUs = micros();

  portENTER_CRITICAL_ISR(&encoderStateMux);
  if (hasLastPulseTime) {
    const uint32_t pulsePeriodUs = elapsedMicros(lastPulseTimeUs, nowUs);

    if (pulsePeriodUs > 0) {
      lastPulsePeriodUs = pulsePeriodUs;
      hasPulsePeriod = true;
    }
  }

  lastPulseTimeUs = nowUs;
  hasLastPulseTime = true;
  encoderCount++;
  portEXIT_CRITICAL_ISR(&encoderStateMux);
}

void Encoder::begin() {
  portENTER_CRITICAL(&encoderStateMux);
  encoderCount = 0;
  lastPulseTimeUs = 0;
  lastPulsePeriodUs = 0;
  hasLastPulseTime = false;
  hasPulsePeriod = false;
  lastSampleEncoderCount = 0;
  portEXIT_CRITICAL(&encoderStateMux);

  pinMode(pinA, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, RISING);
}

Encoder::EncoderSnapshot Encoder::readEncoderSnapshot() {
  portENTER_CRITICAL(&encoderStateMux);
  EncoderSnapshot snapshot;
  snapshot.encoderCount = encoderCount;
  snapshot.lastPulseTimeUs = lastPulseTimeUs;
  snapshot.lastPulsePeriodUs = lastPulsePeriodUs;
  snapshot.hasLastPulseTime = hasLastPulseTime;
  snapshot.hasPulsePeriod = hasPulsePeriod;
  portEXIT_CRITICAL(&encoderStateMux);

  return snapshot;
}

VelocityEstimate Encoder::getVelocityEstimate(uint32_t samplePeriodUs) {
  const uint32_t nowUs = micros();
  const EncoderSnapshot snapshot = readEncoderSnapshot();
  const int64_t deltaCount = snapshot.encoderCount - lastSampleEncoderCount;
  lastSampleEncoderCount = snapshot.encoderCount;

  return estimateVelocity(nowUs, samplePeriodUs, snapshot, deltaCount);
}

VelocityEstimate Encoder::estimateVelocity(
    uint32_t nowUs,
    uint32_t samplePeriodUs,
    const EncoderSnapshot& snapshot,
    int64_t deltaCount) const {
  VelocityEstimate estimate;
  estimate.positionRad = static_cast<float>(snapshot.encoderCount) *
    radiansPerCount;
  estimate.deltaCount = deltaCount;
  estimate.dtUs = samplePeriodUs;

  if (samplePeriodUs == 0) {
    return estimate;
  }

  estimate.estimatorValid = true;
  const uint64_t absoluteDeltaCount = absoluteCount(deltaCount);
  const float countVelocityRadPerSec =
    calculateCountVelocity(deltaCount, samplePeriodUs);
  const PeriodVelocity periodVelocity = calculatePeriodVelocity(
    nowUs,
    snapshot);

  if (absoluteDeltaCount == 0) {
    if (periodVelocity.valid) {
      estimate.velocityRadPerSec = periodVelocity.velocityRadPerSec;
      estimate.velocityMethod = static_cast<uint8_t>(
        periodVelocity.held
          ? VelocityMethod::heldLastPeriod
          : VelocityMethod::periodBetweenPulses);
      return estimate;
    }

    estimate.velocityMethod = static_cast<uint8_t>(
      VelocityMethod::zeroNoRecentEdge);
    return estimate;
  }

  if (!periodVelocity.valid) {
    estimate.velocityRadPerSec = countVelocityRadPerSec;
    estimate.velocityMethod = static_cast<uint8_t>(
      VelocityMethod::countPerSample);
    return estimate;
  }

  if (absoluteDeltaCount <= periodOnlyMaxCount) {
    estimate.velocityRadPerSec = periodVelocity.velocityRadPerSec;
    estimate.velocityMethod = static_cast<uint8_t>(
      VelocityMethod::periodBetweenPulses);
    return estimate;
  }

  if (absoluteDeltaCount < countOnlyMinCount) {
    estimate.velocityRadPerSec = blendVelocity(
      periodVelocity.velocityRadPerSec,
      countVelocityRadPerSec,
      absoluteDeltaCount);
    estimate.velocityMethod = static_cast<uint8_t>(
      VelocityMethod::hybridBlend);
    return estimate;
  }

  estimate.velocityRadPerSec = countVelocityRadPerSec;
  estimate.velocityMethod = static_cast<uint8_t>(
    VelocityMethod::countPerSample);

  return estimate;
}

float Encoder::getAngularVelocity(uint32_t samplePeriodUs) {
  return getVelocityEstimate(samplePeriodUs).velocityRadPerSec;
}

Encoder::PeriodVelocity Encoder::calculatePeriodVelocity(
    uint32_t nowUs,
    const EncoderSnapshot& snapshot) const {
  PeriodVelocity estimate;

  if (!snapshot.hasPulsePeriod || snapshot.lastPulsePeriodUs == 0) {
    return estimate;
  }

  const uint32_t pulseAgeUs = elapsedMicros(snapshot.lastPulseTimeUs, nowUs);
  const uint32_t staleAgeLimitUs =
    stalePulseAgeLimitUs(snapshot.lastPulsePeriodUs);

  if (pulseAgeUs > staleAgeLimitUs) {
    return estimate;
  }

  const uint32_t periodUs = maximumUint32(
    snapshot.lastPulsePeriodUs,
    pulseAgeUs);

  if (periodUs == 0) {
    return estimate;
  }

  estimate.velocityRadPerSec =
    radiansPerCount * microsecondsPerSecond / static_cast<float>(periodUs);
  estimate.valid = true;
  estimate.held = pulseAgeUs > snapshot.lastPulsePeriodUs;

  return estimate;
}

float Encoder::calculateCountVelocity(
    int64_t deltaCount,
    uint32_t samplePeriodUs) const {
  return static_cast<float>(deltaCount) * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float Encoder::blendVelocity(
    float periodVelocityRadPerSec,
    float countVelocityRadPerSec,
    uint64_t absoluteDeltaCount) const {
  const float countWeight =
    static_cast<float>(absoluteDeltaCount - periodOnlyMaxCount) /
    static_cast<float>(countOnlyMinCount - periodOnlyMaxCount);
  const float periodWeight = 1.0f - countWeight;

  return periodWeight * periodVelocityRadPerSec +
    countWeight * countVelocityRadPerSec;
}

uint64_t Encoder::absoluteCount(int64_t count) {
  if (count >= 0) {
    return static_cast<uint64_t>(count);
  }

  return static_cast<uint64_t>(-(count + 1)) + 1;
}

uint32_t Encoder::elapsedMicros(uint32_t startUs, uint32_t endUs) {
  return endUs - startUs;
}

uint32_t Encoder::stalePulseAgeLimitUs(uint32_t pulsePeriodUs) {
  const uint32_t scaledPulseAgeUs =
    pulsePeriodUs > (0xFFFFFFFFu / stalePulsePeriodMultiplier)
      ? 0xFFFFFFFFu
      : pulsePeriodUs * stalePulsePeriodMultiplier;

  return maximumUint32(scaledPulseAgeUs, minimumStoppedPulseAgeUs);
}

uint32_t Encoder::maximumUint32(
    uint32_t firstValue,
    uint32_t secondValue) {
  if (firstValue > secondValue) {
    return firstValue;
  }

  return secondValue;
}
