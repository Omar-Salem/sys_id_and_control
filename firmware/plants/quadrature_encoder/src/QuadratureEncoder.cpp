#include "QuadratureEncoder.h"

QuadratureEncoder::QuadratureEncoder(uint8_t newPinA, uint8_t newPinB)
  : pinA(newPinA),
    pinB(newPinB) {}

void QuadratureEncoder::begin() {
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);

  portENTER_CRITICAL(&stateMux);
  totalTicks = 0;
  lastState = readState();
  portEXIT_CRITICAL(&stateMux);

  attachInterruptArg(
    digitalPinToInterrupt(pinA),
    interruptHandler,
    this,
    CHANGE);
  attachInterruptArg(
    digitalPinToInterrupt(pinB),
    interruptHandler,
    this,
    CHANGE);
}

int64_t QuadratureEncoder::getTicks() const {
  portENTER_CRITICAL(&stateMux);
  const int64_t ticks = totalTicks;
  portEXIT_CRITICAL(&stateMux);

  return ticks;
}

void ARDUINO_ISR_ATTR QuadratureEncoder::interruptHandler(void* context) {
  QuadratureEncoder* encoder = static_cast<QuadratureEncoder*>(context);

  if (encoder != nullptr) {
    encoder->handleInterrupt();
  }
}

void ARDUINO_ISR_ATTR QuadratureEncoder::handleInterrupt() {
  static const int8_t transitionTable[] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
  };

  portENTER_CRITICAL_ISR(&stateMux);
  const uint8_t currentState = readState();
  const uint8_t stateTransaction =
    static_cast<uint8_t>((lastState << 2) | currentState);
  const bool channelARose =
    (lastState & 0x02) == 0 && (currentState & 0x02) != 0;

  // Match both DC motor plants' channel A rising-edge count convention.
  if (channelARose) {
    totalTicks += transitionTable[stateTransaction & 0x0F];
  }

  lastState = currentState;
  portEXIT_CRITICAL_ISR(&stateMux);
}

uint8_t QuadratureEncoder::readState() const {
  return static_cast<uint8_t>(
    ((digitalRead(pinA) == HIGH) << 1) |
    (digitalRead(pinB) == HIGH));
}
