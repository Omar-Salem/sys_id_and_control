#include "Bmi160AngleSensor.h"

#include <BMI160Gen.h>
#include <Wire.h>
#include <math.h>

bool Bmi160AngleSensor::begin() {
  Wire.begin();

  if (!BMI160.begin(BMI160GenClass::I2C_MODE, i2cAddress)) {
    return false;
  }
  
  BMI160.setAccelRate(BMI160_ACCEL_RATE_100HZ);
  BMI160.setGyroRate(BMI160_GYRO_RATE_100HZ);


  delay(500);
  return true;
}

Bmi160AngleSensor::AnglesRad Bmi160AngleSensor::readAnglesRad() {
  int ax = 0;
  int ay = 0;
  int az = 0;
  BMI160.readAccelerometer(ax, ay, az);

  const float axG = static_cast<float>(ax) / accelerometerCountsPerG;
  const float ayG = static_cast<float>(ay) / accelerometerCountsPerG;
  const float azG = static_cast<float>(az) / accelerometerCountsPerG;

  AnglesRad angles;
  angles.pitchRad = atan2f(ayG, azG);
  angles.rollRad = atan2f(-axG, azG);

  return angles;
}

float Bmi160AngleSensor::readPitchRad() {
  return readAnglesRad().pitchRad;
}

float Bmi160AngleSensor::readRollRad() {
  return readAnglesRad().rollRad;
}
