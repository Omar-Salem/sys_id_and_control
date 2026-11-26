#include "Ina226Sensor.h"

#include <Wire.h>

Ina226Sensor::Ina226Sensor(Ina226SensorConfig newConfig)
    : config(newConfig), sensor(newConfig.i2cAddress) {}

bool Ina226Sensor::begin() {
  if (!Wire.begin(config.sdaPin, config.sclPin) || !sensor.begin()) {
    return false;
  }
  if (sensor.setMaxCurrentShunt(config.maxCurrentAmps,
                                config.shuntResistanceOhms) != INA226_ERR_NONE) {
    return false;
  }
  return sensor.setAverage(INA226_16_SAMPLES);
}

float Ina226Sensor::readBusVoltageVolts() {
  return sensor.getBusVoltage();
}

float Ina226Sensor::readShuntVoltageMillivolts() {
  return sensor.getShuntVoltage_mV();
}

float Ina226Sensor::readCurrentMilliamps() {
  return sensor.getCurrent_mA();
}

float Ina226Sensor::readPowerMilliwatts() {
  return sensor.getPower_mW();
}
