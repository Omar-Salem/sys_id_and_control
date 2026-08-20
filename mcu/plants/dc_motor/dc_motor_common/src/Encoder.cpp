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
  const int8_t pulseDirection = readPulseDirection();

  portENTER_CRITICAL_ISR(&encoderStateMux);
  if (hasLastPulseTime) {
    const uint32_t pulsePeriodUs = elapsedMicros(lastPulseTimeUs, nowUs);

    if (pulsePeriodUs > 0) {
      lastPulsePeriodUs = pulsePeriodUs;
      hasPulsePeriod = true;
    }
  }

  lastPulseTimeUs = nowUs;
  lastPulseDirection = pulseDirection;
  hasLastPulseTime = true;
  encoderCount += pulseDirection;
  portEXIT_CRITICAL_ISR(&encoderStateMux);
}

int8_t ARDUINO_ISR_ATTR Encoder::readPulseDirection() const {
  return digitalRead(pinB) == HIGH ? -1 : 1;
}

void Encoder::begin() {
  portENTER_CRITICAL(&encoderStateMux);
  encoderCount = 0;
  lastPulseTimeUs = 0;
  lastPulsePeriodUs = 0;
  lastPulseDirection = 1;
  hasLastPulseTime = false;
  hasPulsePeriod = false;
  lastSampleEncoderCount = 0;
  portEXIT_CRITICAL(&encoderStateMux);

  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, RISING);
}

int64_t Encoder::getCount() {
  return readEncoderSnapshot().encoderCount;
}

Encoder::EncoderSnapshot Encoder::readEncoderSnapshot() {
  portENTER_CRITICAL(&encoderStateMux);
  EncoderSnapshot snapshot;
  snapshot.encoderCount = encoderCount;
  snapshot.lastPulseTimeUs = lastPulseTimeUs;
  snapshot.lastPulsePeriodUs = lastPulsePeriodUs;
  snapshot.lastPulseDirection = lastPulseDirection;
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

  if (samplePeriodUs == 0) {
    return estimate;
  }

  const float countVelocityRadPerSec =
    calculateCountVelocity(deltaCount, samplePeriodUs);
  const PeriodVelocity periodVelocity = calculatePeriodVelocity(
    nowUs,
    snapshot);

  if (!periodVelocity.valid) {
    estimate.velocityRadPerSec = countVelocityRadPerSec;
    return estimate;
  }

  estimate.velocityRadPerSec = blendVelocity(
    periodVelocity.velocityRadPerSec,
    countVelocityRadPerSec,
    snapshot.lastPulsePeriodUs,
    samplePeriodUs);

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

  estimate.velocityRadPerSec =
    static_cast<float>(snapshot.lastPulseDirection) *
    radiansPerCount * microsecondsPerSecond /
    static_cast<float>(snapshot.lastPulsePeriodUs);
  estimate.valid = true;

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
    uint32_t pulsePeriodUs,
    uint32_t samplePeriodUs) const {
  const float periodUncertainty =
    calculatePeriodVelocityUncertainty(pulsePeriodUs);
  const float countUncertainty =
    calculateCountVelocityUncertainty(samplePeriodUs);
  const float periodVariance = periodUncertainty * periodUncertainty;
  const float countVariance = countUncertainty * countUncertainty;
  const float totalVariance = periodVariance + countVariance;
  const float periodWeight = countVariance / totalVariance;
  const float countWeight = periodVariance / totalVariance;

  return periodWeight * periodVelocityRadPerSec +
    countWeight * countVelocityRadPerSec;
}

float Encoder::calculateCountVelocityUncertainty(
    uint32_t samplePeriodUs) const {
  return countQuantizationUncertaintyCounts * radiansPerCount *
    microsecondsPerSecond / static_cast<float>(samplePeriodUs);
}

float Encoder::calculatePeriodVelocityUncertainty(
    uint32_t pulsePeriodUs) const {
  const float pulsePeriod = static_cast<float>(pulsePeriodUs);

  return pulsePeriodQuantizationUncertaintyUs * radiansPerCount *
    microsecondsPerSecond / (pulsePeriod * pulsePeriod);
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
