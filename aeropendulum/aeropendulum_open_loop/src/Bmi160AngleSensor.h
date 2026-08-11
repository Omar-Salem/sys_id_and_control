#pragma once

#include <Arduino.h>

class Bmi160AngleSensor final {
public:
  bool begin();
  float readPitchRad();

private:
  static constexpr int i2cAddress = 0x69;
  static constexpr float accelerometerCountsPerG = 16384.0f;
};
