#include "Hx711LoadCellSensor.h"

Hx711LoadCellSensor::Hx711LoadCellSensor(
    int dataPin,
    int clockPin,
    float newCalibrationFactor,
    unsigned long newStabilizationTimeMs)
    : loadCell(dataPin, clockPin),
      calibrationFactor(newCalibrationFactor),
      stabilizationTimeMs(newStabilizationTimeMs) {}

bool Hx711LoadCellSensor::begin(bool tareAtStartup) {
  loadCell.begin();
  loadCell.start(stabilizationTimeMs, tareAtStartup);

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
