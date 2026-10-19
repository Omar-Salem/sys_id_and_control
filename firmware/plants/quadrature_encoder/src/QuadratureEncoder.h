#pragma once

#include <Arduino.h>

class QuadratureEncoder final {
public:
  QuadratureEncoder(uint8_t pinA, uint8_t pinB);

  void begin();
  int64_t getTicks() const;

private:
  const uint8_t pinA;
  const uint8_t pinB;
  mutable portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
  int64_t totalTicks = 0;
  uint8_t lastState = 0;

  static void ARDUINO_ISR_ATTR interruptHandler(void* context);
  void ARDUINO_ISR_ATTR handleInterrupt();
  uint8_t readState() const;
};
