#include "Bmi160AngleSensor.h"

#include <BMI160Gen.h>
#include <Wire.h>
#include <math.h>

namespace {
constexpr float radiansPerDegree = 3.14159265f / 180.0f;
constexpr int gyroRangeDegreesPerSecond = 1000;
// Signed 16-bit gyro output: derive conversion from the configured full scale.
constexpr float gyroCountsPerDegreePerSecond = 32768.0f / gyroRangeDegreesPerSecond;
constexpr float accelerometerCountsPerG = 16384.0f; // +/-2 g
constexpr float fusionTimeConstantSeconds = 0.5f;
constexpr float maximumIntegrationGapSeconds = 1.0f;

float wrapAngle(float angle) {
  return atan2f(sinf(angle), cosf(angle));
}
}

bool Bmi160AngleSensor::begin() {
  isInitialized = false;
  Wire.begin();

  if (!BMI160.begin(BMI160GenClass::I2C_MODE, i2cAddress)) {
    return false;
  }
  BMI160.setAccelerometerRange(2);
  BMI160.setGyroRange(gyroRangeDegreesPerSecond);
  BMI160.setAccelRate(BMI160_ACCEL_RATE_200HZ);
  BMI160.setGyroRate(BMI160_GYRO_RATE_200HZ);

  delay(500);
  // Keep the rig still during startup; begin fails if calibration detects motion.
  if (!calibrateGyroBias()) {
    return false;
  }
  lastMicros = micros();
  currentPitchRad = 0.0f;
  return true;
}

bool Bmi160AngleSensor::calibrateGyroBias() {
  constexpr unsigned sampleCount = 100;
  constexpr float maximumPitchChange = 2.0f * radiansPerDegree;
  constexpr float maximumGyroStandardDeviation = gyroCountsPerDegreePerSecond;
  float mean = 0.0f;
  float squaredDeviations = 0.0f;
  float referencePitch = 0.0f;
  for (unsigned sample = 0; sample < sampleCount; ++sample) {
    int ax = 0, ay = 0, az = 0;
    int gx = 0, gy = 0, gz = 0;
    BMI160.readAccelerometer(ax, ay, az);
    BMI160.readGyro(gx, gy, gz);
    const float x = static_cast<float>(ax) / accelerometerCountsPerG;
    const float y = static_cast<float>(ay) / accelerometerCountsPerG;
    const float z = static_cast<float>(az) / accelerometerCountsPerG;
    const float magnitudeSquared = x*x + y*y + z*z;
    const float pitch = atan2f(y, z);
    if (sample == 0) referencePitch = pitch;
    if (magnitudeSquared < 0.9f*0.9f || magnitudeSquared > 1.1f*1.1f ||
        fabsf(wrapAngle(pitch-referencePitch)) > maximumPitchChange) {
      return false;
    }
    const float delta = static_cast<float>(gx) - mean;
    mean += delta / static_cast<float>(sample+1);
    squaredDeviations += delta * (static_cast<float>(gx)-mean);
    delay(10);
  }
  if (squaredDeviations / (sampleCount-1) >
      maximumGyroStandardDeviation*maximumGyroStandardDeviation) {
    return false;
  }
  gyroBiasCounts = mean;
  return true;
}

float Bmi160AngleSensor::readPitchRad() {
  int ax = 0;
  int ay = 0;
  int az = 0;
  BMI160.readAccelerometer(ax, ay, az);

  const float accelPitch = atan2f(static_cast<float>(ay), static_cast<float>(az));

  int gx = 0;
  int gy = 0;
  int gz = 0;
  BMI160.readGyro(gx, gy, gz);

  // atan2(ay, az) tracks rotation about sensor X.
  const float pitchRateRadPerSec = (static_cast<float>(gx)-gyroBiasCounts) *
    radiansPerDegree / gyroCountsPerDegreePerSecond;

  const uint32_t currentMicros = micros();
  const float dt = static_cast<float>(currentMicros - lastMicros) / 1000000.0f;
  lastMicros = currentMicros;

  if (!isInitialized || dt > maximumIntegrationGapSeconds) {
    currentPitchRad = accelPitch;
    isInitialized = true;
  } else if (dt > 0.0f) {
    const float alpha = expf(-dt / fusionTimeConstantSeconds);
    const float predictedPitch = currentPitchRad + pitchRateRadPerSec * dt;
    const float correction = wrapAngle(accelPitch-predictedPitch);
    currentPitchRad = wrapAngle(predictedPitch + (1.0f-alpha) * correction);
  }

  return currentPitchRad;
}
