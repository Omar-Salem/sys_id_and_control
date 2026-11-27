#include <Arduino.h>
#include <Actuator.h>
#include <EscActuator.h>
#include <Ina226Sensor.h>
#include <WifiTcpServer.h>

#include <OpenLoopCommandServer.h>
#include <ResultSampleCodec.h>
#include "ExperimentRunner.h"

#ifndef THRUST_STAND_ESC_PIN
#error "THRUST_STAND_ESC_PIN must be set from the thrust-stand config."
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
Ina226Sensor electricalSensor({
  THRUST_STAND_SDA_PIN,
  THRUST_STAND_SCL_PIN,
  THRUST_STAND_INA226_I2C_ADDRESS,
  THRUST_STAND_INA226_MAX_CURRENT_AMPS,
  THRUST_STAND_INA226_SHUNT_RESISTANCE_OHMS});
ExperimentRunner experimentRunner(esc, electricalSensor);
OpenLoopCommandServer<ExperimentRunner, ResultSampleCodec<ExperimentRunner::Sample>> commandServer;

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
  if (!esc.begin()) {
    halt();
  }

  if (!electricalSensor.begin()) {
    halt();
  }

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
