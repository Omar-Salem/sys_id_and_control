#include "Hx711LoadCellSensor.h"

namespace {
// Let the HX711 readings settle before establishing the startup tare offset.
constexpr unsigned long startupTareStabilizationTimeMs = 2000;
}

Hx711LoadCellSensor::Hx711LoadCellSensor(
    int dataPin,
    int clockPin,
    float newCalibrationFactor)
    : loadCell(dataPin, clockPin),
      calibrationFactor(newCalibrationFactor) {}

bool Hx711LoadCellSensor::begin(bool tareAtStartup) {
  loadCell.begin();
  // loadCell.setReverseOutput();  
  loadCell.start(startupTareStabilizationTimeMs, tareAtStartup);

  if (loadCell.getTareTimeoutFlag()) {
    return false;
  }

  loadCell.setCalFactor(calibrationFactor);
  return true;
}

bool Hx711LoadCellSensor::update() {
  return loadCell.update();
}

float Hx711LoadCellSensor::readCalibratedValue() {
  return loadCell.getData();
}

void Hx711LoadCellSensor::tareNoDelay() {
  loadCell.tareNoDelay();
}

bool Hx711LoadCellSensor::isTareComplete() {
  return loadCell.getTareStatus();
}

bool Hx711LoadCellSensor::hasTareTimedOut() {
  return loadCell.getTareTimeoutFlag();
}
