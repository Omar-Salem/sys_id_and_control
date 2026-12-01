#pragma once

#include <Arduino.h>
#include "QuadratureDecoder.h"

class Encoder final {
public:
  enum class Decoding { RisingA, Quadrature };
  Encoder(int channelAPin, int channelBPin, Decoding decoding);

  using Snapshot = QuadratureDecoder::Snapshot;

  void begin();
  int64_t getCount();
  Snapshot readSnapshot();

private:
  const int pinA;
  const int pinB;
  const Decoding decoding;

  QuadratureDecoder decoder;
  portMUX_TYPE encoderStateMux = portMUX_INITIALIZER_UNLOCKED;

  static void ARDUINO_ISR_ATTR isrHandler(void* argument);
  void ARDUINO_ISR_ATTR handlePulse();
  uint8_t ARDUINO_ISR_ATTR readState() const;
  static bool pinSupportsInternalPullup(int pin);
};
