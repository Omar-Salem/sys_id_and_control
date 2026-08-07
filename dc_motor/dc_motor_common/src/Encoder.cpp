#include "Encoder.h"

void ARDUINO_ISR_ATTR Encoder::isrHandler(void* argument) {
  Encoder* encoder = static_cast<Encoder*>(argument);

  if (encoder == nullptr) {
    return;
  }

  encoder->handlePulse();
}

void ARDUINO_ISR_ATTR Encoder::handlePulse() {
  portENTER_CRITICAL_ISR(&encoderStateMux);
  encoderCount++;
  portEXIT_CRITICAL_ISR(&encoderStateMux);
}

void Encoder::begin() {
  portENTER_CRITICAL(&encoderStateMux);
  encoderCount = 0;
  lastSampleEncoderCount = 0;
  portEXIT_CRITICAL(&encoderStateMux);

  pinMode(pinA, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, RISING);
}

int64_t Encoder::readEncoderCount() {
  portENTER_CRITICAL(&encoderStateMux);
  const int64_t currentEncoderCount = encoderCount;
  portEXIT_CRITICAL(&encoderStateMux);

  return currentEncoderCount;
}

VelocityEstimate Encoder::getVelocityEstimate(uint32_t samplePeriodUs) {
  const int64_t currentEncoderCount = readEncoderCount();
  const int64_t deltaCount = currentEncoderCount - lastSampleEncoderCount;
  lastSampleEncoderCount = currentEncoderCount;

  VelocityEstimate estimate;
  estimate.positionRad = static_cast<float>(currentEncoderCount) *
    radiansPerCount;

  if (samplePeriodUs == 0) {
    return estimate;
  }

  const float samplePeriodSeconds =
    static_cast<float>(samplePeriodUs) / microsecondsPerSecond;
  estimate.velocityRadPerSec =
    (static_cast<float>(deltaCount) * radiansPerCount) / samplePeriodSeconds;

  return estimate;
}

float Encoder::getAngularVelocity(uint32_t samplePeriodUs) {
  return getVelocityEstimate(samplePeriodUs).velocityRadPerSec;
}
