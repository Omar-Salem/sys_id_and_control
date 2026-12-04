#include "Ina226Sensor.h"

#include <Wire.h>
#include <math.h>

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
  return sensor.setBusVoltageConversionTime(INA226_1100_us) &&
    sensor.setShuntVoltageConversionTime(INA226_1100_us) &&
    // sensor.setAverage(INA226_16_SAMPLES) && 
    sensor.setModeShuntBusContinuous();
}

float Ina226Sensor::readBusVoltageVolts() {
  const float voltage = sensor.getBusVoltage();
  return sensor.getLastError() == 0 ? voltage : NAN;
}

float Ina226Sensor::readCurrentMilliamps() {
  const float current = sensor.getCurrent_mA();
  return sensor.getLastError() == 0 ? current : NAN;
}
