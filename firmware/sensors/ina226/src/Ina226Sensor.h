#pragma once

#include <INA226.h>

struct Ina226SensorConfig final {
  int sdaPin;
  int sclPin;
  uint8_t i2cAddress;
  float maxCurrentAmps;
  float shuntResistanceOhms;
};

class Ina226Sensor final {
public:
  explicit Ina226Sensor(Ina226SensorConfig config);

  bool begin();
  float readBusVoltageVolts();
  float readShuntVoltageMillivolts();
  float readCurrentMilliamps();
  float readPowerMilliwatts();

private:
  const Ina226SensorConfig config;
  INA226 sensor;
};
