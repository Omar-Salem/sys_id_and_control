#pragma once

#include <Arduino.h>

class Encoder final {
public:
  Encoder();
  Encoder(int newPinA, int newPinB);

  struct Snapshot {
    int64_t count = 0;
    uint32_t lastPulseTimeUs = 0;
    uint32_t lastPulsePeriodUs = 0;
    int8_t lastPulseDirection = 1;
    bool hasLastPulseTime = false;
    bool hasPulsePeriod = false;
  };

  void begin();
  int64_t getCount();
  Snapshot readSnapshot();

private:
  static constexpr int defaultPinA = 32;
  static constexpr int defaultPinB = 33;

  const int pinA;
  const int pinB;

  volatile int64_t encoderCount = 0;
  volatile uint32_t lastPulseTimeUs = 0;
  volatile uint32_t lastPulsePeriodUs = 0;
  volatile int8_t lastPulseDirection = 1;
  volatile bool hasLastPulseTime = false;
  volatile bool hasPulsePeriod = false;

  portMUX_TYPE encoderStateMux = portMUX_INITIALIZER_UNLOCKED;

  static void ARDUINO_ISR_ATTR isrHandler(void* argument);
  void ARDUINO_ISR_ATTR handlePulse();
  int8_t ARDUINO_ISR_ATTR readPulseDirection() const;
  static bool pinSupportsInternalPullup(int pin);
  static uint32_t elapsedMicros(uint32_t startUs, uint32_t endUs);
};
