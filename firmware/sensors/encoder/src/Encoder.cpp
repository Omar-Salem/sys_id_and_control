#include "Encoder.h"
#include <soc/gpio_struct.h>

Encoder::Encoder(int channelAPin, int channelBPin, Decoding decoding)
  : pinA(channelAPin),
    pinB(channelBPin), decoding(decoding) {}

void ARDUINO_ISR_ATTR Encoder::isrHandler(void* argument) {
  Encoder* encoder = static_cast<Encoder*>(argument);

  if (encoder == nullptr) {
    return;
  }

  encoder->handlePulse();
}

void ARDUINO_ISR_ATTR Encoder::handlePulse() {
  portENTER_CRITICAL_ISR(&encoderStateMux);
  const uint32_t nowUs = micros();
  if (decoding == Decoding::Quadrature) {
    decoder.observe(readState(), nowUs);
  } else {
    decoder.observeRisingA(digitalRead(pinB) == HIGH, nowUs);
  }
  portEXIT_CRITICAL_ISR(&encoderStateMux);
}

uint8_t ARDUINO_ISR_ATTR Encoder::readState() const {
  // Read each GPIO bank once so channels in the same bank share one sample.
  const uint32_t low = GPIO.in;
  const uint32_t high = GPIO.in1.val;
  const uint8_t a = pinA < 32 ? (low >> pinA) & 1U : (high >> (pinA - 32)) & 1U;
  const uint8_t b = pinB < 32 ? (low >> pinB) & 1U : (high >> (pinB - 32)) & 1U;
  return static_cast<uint8_t>((a << 1) | b);
}

void Encoder::begin() {
  pinMode(pinA, pinSupportsInternalPullup(pinA) ? INPUT_PULLUP : INPUT);
  pinMode(pinB, pinSupportsInternalPullup(pinB) ? INPUT_PULLUP : INPUT);
  portENTER_CRITICAL(&encoderStateMux);
  decoder.reset(readState());
  portEXIT_CRITICAL(&encoderStateMux);

  if (decoding == Decoding::Quadrature) {
    attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(pinB), isrHandler, this, CHANGE);
  } else {
    attachInterruptArg(digitalPinToInterrupt(pinA), isrHandler, this, RISING);
  }
}

int64_t Encoder::getCount() {
  return readSnapshot().count;
}

Encoder::Snapshot Encoder::readSnapshot() {
  portENTER_CRITICAL(&encoderStateMux);
  const Snapshot snapshot = decoder.snapshot();
  portEXIT_CRITICAL(&encoderStateMux);

  return snapshot;
}

bool Encoder::pinSupportsInternalPullup(int pin) {
  return pin < 34 || pin > 39;
}
