#include "Encoder.h"

Encoder::Encoder(int channelAPin, int channelBPin)
  : pinA(channelAPin),
    pinB(channelBPin) {}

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
      // Ignore an edge when its interval is over one third shorter than
      // the last accepted interval.
      const uint32_t minimumPlausiblePulsePeriodUs =
        lastPulsePeriodUs - lastPulsePeriodUs / 3U;
      if (hasPulsePeriod && pulsePeriodUs < minimumPlausiblePulsePeriodUs) {
        portEXIT_CRITICAL_ISR(&encoderStateMux);
        return;
      }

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
  portEXIT_CRITICAL(&encoderStateMux);

  pinMode(pinA, pinSupportsInternalPullup(pinA) ? INPUT_PULLUP : INPUT);
  pinMode(pinB, pinSupportsInternalPullup(pinB) ? INPUT_PULLUP : INPUT);
  attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, RISING);
}

int64_t Encoder::getCount() {
  return readSnapshot().count;
}

Encoder::Snapshot Encoder::readSnapshot() {
  portENTER_CRITICAL(&encoderStateMux);
  Snapshot snapshot;
  snapshot.count = encoderCount;
  snapshot.lastPulseTimeUs = lastPulseTimeUs;
  snapshot.lastPulsePeriodUs = lastPulsePeriodUs;
  snapshot.lastPulseDirection = lastPulseDirection;
  snapshot.hasLastPulseTime = hasLastPulseTime;
  snapshot.hasPulsePeriod = hasPulsePeriod;
  portEXIT_CRITICAL(&encoderStateMux);

  return snapshot;
}

bool Encoder::pinSupportsInternalPullup(int pin) {
  return pin < 34 || pin > 39;
}

uint32_t Encoder::elapsedMicros(uint32_t startUs, uint32_t endUs) {
  return endUs - startUs;
}
