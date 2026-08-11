#include "Bmi160AngleSensor.h"

#include <BMI160Gen.h>
#include <Wire.h>
#include <math.h>

bool Bmi160AngleSensor::begin() {
  Wire.begin();

  if (!BMI160.begin(BMI160GenClass::I2C_MODE, i2cAddress)) {
    Serial.println("BMI160 initialization failed.");
    return false;
  }

  delay(500);
  Serial.println("BMI160 initialized.");
  return true;
}

float Bmi160AngleSensor::readPitchRad() {
  int ax = 0;
  int ay = 0;
  int az = 0;
  BMI160.readAccelerometer(ax, ay, az);

  const float axG = static_cast<float>(ax) / accelerometerCountsPerG;
  const float ayG = static_cast<float>(ay) / accelerometerCountsPerG;
  const float azG = static_cast<float>(az) / accelerometerCountsPerG;

  return atan2f(ayG, azG);
}
