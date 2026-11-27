#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Bmi160AngleSensor.h>
#include <Ina226Sensor.h>
#include <ResultSample.h>
#include <MeasurementFilter.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "GeneratedController.h"

class AngleController final {
public:
  using Sample = ResultSample<uint16_t, 1, 3>;
  AngleController(Actuator& actuator, Bmi160AngleSensor& sensor,
                  Ina226Sensor& electricalSensor);
  bool begin();
  bool start(float reference);
  bool setReference(float reference);
  void stop();
  bool readSample(Sample& sample);

private:
  static constexpr uint32_t sensorPeriodUs = 1000000 / AEROPENDULUM_CONTROL_LOOP_RATE_HZ;
  static constexpr uint32_t heartbeatTimeoutUs = 2000000;
  static constexpr unsigned baselineSamples = AEROPENDULUM_CONTROL_LOOP_RATE_HZ;
  Actuator& actuator;
  Bmi160AngleSensor& sensor;
  Ina226Sensor& electricalSensor;
  MeasurementFilter filter;
  GeneratedController controller;
  QueueHandle_t samples = nullptr;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  bool running = false;
  bool fault = false;
  bool baselineReady = false;
  bool resetPending = false;
  bool computing = false;
  uint32_t epoch = 0;
  uint32_t lastMeasurementUs = 0;
  uint32_t lastReferenceUs = 0;
  uint32_t lastControlCompletedUs = 0;
  uint32_t computationStartedUs = 0;
  float reference = 0;
  float filteredPitch = 0;
  float baseline = 0;
  float baselineMinimum = 0;
  float baselineMaximum = 0;
  double baselineSum = 0;
  unsigned baselineCount = 0;

  static void sensorTask(void* context);
  static void controlTask(void* context);
  void sample();
  void update();
  void stopLocked(bool latchFault);
  static bool validReference(float reference);
};
