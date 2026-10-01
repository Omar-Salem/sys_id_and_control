#pragma once

#include <Arduino.h>
#include <HX711_ADC.h>

class Hx711LoadCellSensor final {
public:
  Hx711LoadCellSensor(
      int dataPin,
      int clockPin,
      float calibrationFactor,
      unsigned long stabilizationTimeMs);

  bool begin(bool tareAtStartup = true);
  bool update();
  float readCalibratedValue();
  void tareNoDelay();
  bool isTareComplete();
  bool hasTareTimedOut();

private:
  HX711_ADC loadCell;
  const float calibrationFactor;
  const unsigned long stabilizationTimeMs;
};
