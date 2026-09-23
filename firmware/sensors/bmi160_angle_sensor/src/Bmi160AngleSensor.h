#pragma once

#include <Arduino.h>

class Bmi160AngleSensor final {
public:
  struct AnglesRad {
    float pitchRad = 0.0f;
    float rollRad = 0.0f;
  };

  bool begin();
  AnglesRad readAnglesRad();
  float readPitchRad();
  float readRollRad();

private:
  static constexpr int i2cAddress = 0x69;
  static constexpr float accelerometerCountsPerG = 16384.0f;
};
