#include <Arduino.h>
#include <Actuator.h>
#include <EscActuator.h>
#include <Hx711LoadCellSensor.h>
#include <OpenLoopCommandServer.h>
#include <ResultSampleCodec.h>
#include <VoltageDividerSensor.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"

#ifndef THRUST_STAND_ESC_PIN
#error "THRUST_STAND_ESC_PIN must be set from the thrust-stand config."
#endif

#ifndef THRUST_STAND_HX711_DOUT_PIN
#error "THRUST_STAND_HX711_DOUT_PIN must be set from the thrust-stand config."
#endif

#ifndef THRUST_STAND_HX711_SCK_PIN
#error "THRUST_STAND_HX711_SCK_PIN must be set from the thrust-stand config."
#endif

#ifndef THRUST_STAND_HX711_CALIBRATION_FACTOR
#error "THRUST_STAND_HX711_CALIBRATION_FACTOR must be set in the thrust-stand config."
#endif

#ifndef THRUST_STAND_HX711_STABILIZATION_TIME_MS
#error "THRUST_STAND_HX711_STABILIZATION_TIME_MS must be set in the thrust-stand config."
#endif

#ifndef THRUST_STAND_VOLTAGE_DIVIDER_PIN
#error "THRUST_STAND_VOLTAGE_DIVIDER_PIN must be set from the thrust-stand config."
#endif

#ifndef THRUST_STAND_VOLTAGE_DIVIDER_R1_OHMS
#error "THRUST_STAND_VOLTAGE_DIVIDER_R1_OHMS must be set in the thrust-stand config."
#endif

#ifndef THRUST_STAND_VOLTAGE_DIVIDER_R2_OHMS
#error "THRUST_STAND_VOLTAGE_DIVIDER_R2_OHMS must be set in the thrust-stand config."
#endif

#ifndef THRUST_STAND_ACTUATOR_1_INPUT_LOWER_LIMIT
#error "Thrust-stand ESC lower limit must be set in the plant config."
#endif

#ifndef THRUST_STAND_ACTUATOR_1_INPUT_UPPER_LIMIT
#error "Thrust-stand ESC upper limit must be set in the plant config."
#endif

#ifndef THRUST_STAND_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT
#error "Thrust-stand ESC full-scale lower limit must be set in the plant config."
#endif

#ifndef THRUST_STAND_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT
#error "Thrust-stand ESC full-scale upper limit must be set in the plant config."
#endif

namespace {
constexpr uint32_t wifiConnectTimeoutMs = 15000;

EscActuator esc(
  THRUST_STAND_ESC_PIN,
  THRUST_STAND_ACTUATOR_1_INPUT_LOWER_LIMIT,
  THRUST_STAND_ACTUATOR_1_INPUT_UPPER_LIMIT,
  THRUST_STAND_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT,
  THRUST_STAND_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT);
Hx711LoadCellSensor loadCell(
  THRUST_STAND_HX711_DOUT_PIN,
  THRUST_STAND_HX711_SCK_PIN,
  THRUST_STAND_HX711_CALIBRATION_FACTOR,
  THRUST_STAND_HX711_STABILIZATION_TIME_MS);
VoltageDividerSensor voltageDivider(
  THRUST_STAND_VOLTAGE_DIVIDER_PIN,
  VoltageDividerSensorConfig{
    THRUST_STAND_VOLTAGE_DIVIDER_R1_OHMS,
    THRUST_STAND_VOLTAGE_DIVIDER_R2_OHMS});
ExperimentRunner experimentRunner(esc, loadCell, voltageDivider);
using WifiCommandServer = OpenLoopCommandServer<
  ExperimentRunner,
  ResultSampleCodec<ExperimentRunner::Sample>>;
WifiCommandServer commandServer;

void halt() {
  esc.stop();

  while (true) {
    delay(1000);
  }
}
}

extern "C" bool btInUse() {
  return false;
}

void setup() {
  Serial.begin(115200);

  if (!esc.begin()) {
    halt();
  }

  if (!loadCell.begin()) {
    halt();
  }

  voltageDivider.begin();
  experimentRunner.begin();
  commandServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    wifiConnectTimeoutMs,
    experimentRunner);
}

void loop() {
  commandServer.poll();
  delay(1);
}
