#pragma once

#include <Arduino.h>

class VoltageDividerSensor final {
public:
  explicit VoltageDividerSensor(int analogPin);
  VoltageDividerSensor(
      int analogPin,
      float upperResistanceOhms,
      float lowerResistanceOhms);

  void begin();
  float readDividerOutputVoltageVolts() const;
  float readSourceVoltageVolts() const;

private:
  const int pin;
  const float dividerRatio;
};
