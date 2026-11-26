#pragma once

#include <Arduino.h>

class Bmi160AngleSensor final {
public:
  bool begin();
  float readPitchRad();

private:
  bool calibrateGyroBias();
  static constexpr int i2cAddress = 0x69;
  float currentPitchRad = 0.0f;
  float gyroBiasCounts = 0.0f;
  uint32_t lastMicros = 0;
  bool isInitialized = false;
};
