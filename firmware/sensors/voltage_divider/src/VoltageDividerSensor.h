#pragma once

#include <Arduino.h>

struct VoltageDividerSensorConfig final {
  float r1Ohms;
  float r2Ohms;
};

class VoltageDividerSensor final {
public:
  VoltageDividerSensor(int analogPin, VoltageDividerSensorConfig config);

  void begin();
  float readDividerOutputVoltageVolts() const;
  float readSourceVoltageVolts() const;

private:
  const int pin;
  const float dividerRatio;
};
