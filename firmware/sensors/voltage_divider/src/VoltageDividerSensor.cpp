#include "VoltageDividerSensor.h"

namespace {

constexpr float defaultUpperResistanceOhms = 99400.0F;
constexpr float defaultLowerResistanceOhms = 19950.0F;

}  // namespace

VoltageDividerSensor::VoltageDividerSensor(int analogPin)
    : VoltageDividerSensor(
          analogPin,
          defaultUpperResistanceOhms,
          defaultLowerResistanceOhms) {}

VoltageDividerSensor::VoltageDividerSensor(
    int analogPin,
    float upperResistanceOhms,
    float lowerResistanceOhms)
    : pin(analogPin),
      dividerRatio(
          (upperResistanceOhms + lowerResistanceOhms)
          / lowerResistanceOhms) {}

void VoltageDividerSensor::begin() {
  pinMode(pin, INPUT);
}

float VoltageDividerSensor::readDividerOutputVoltageVolts() const {
  return static_cast<float>(analogReadMilliVolts(pin)) / 1000.0F;
}

float VoltageDividerSensor::readSourceVoltageVolts() const {
  return readDividerOutputVoltageVolts() * dividerRatio;
}
