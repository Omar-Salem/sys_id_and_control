#include "VoltageDividerSensor.h"

VoltageDividerSensor::VoltageDividerSensor(
    int analogPin,
    VoltageDividerSensorConfig config)
    : pin(analogPin),
      dividerRatio((config.r1Ohms + config.r2Ohms) / config.r2Ohms) {}

void VoltageDividerSensor::begin() {
  pinMode(pin, INPUT);
}

float VoltageDividerSensor::readDividerOutputVoltageVolts() const {
  return static_cast<float>(analogReadMilliVolts(pin)) / 1000.0F;
}

float VoltageDividerSensor::readSourceVoltageVolts() const {
  return readDividerOutputVoltageVolts() * dividerRatio;
}
