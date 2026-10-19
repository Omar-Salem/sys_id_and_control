#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <EscActuator.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
#include "HorizonProtectedActuator.h"
#include "WifiCommandServer.h"

#ifndef AEROPENDULUM_ESC_PIN
#error "AEROPENDULUM_ESC_PIN must be set from the aeropendulum config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_COUNT
#error "AEROPENDULUM_ACTUATOR_COUNT must be set from the aeropendulum config."
#endif

#if AEROPENDULUM_ACTUATOR_COUNT != 1
#error "Aeropendulum open-loop firmware requires exactly one actuator."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT
#error "Aeropendulum ESC lower limit must be set in the plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT
#error "Aeropendulum ESC upper limit must be set in the plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT
#error "Aeropendulum ESC full-scale lower limit must be set in the plant config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT
#error "Aeropendulum ESC full-scale upper limit must be set in the plant config."
#endif

#ifndef AEROPENDULUM_HORIZON_THRESHOLD_RAD
#error "AEROPENDULUM_HORIZON_THRESHOLD_RAD must be set for open-loop protection."
#endif

namespace {
constexpr uint32_t wifiConnectTimeoutMs = 15000;

EscActuator esc(
  AEROPENDULUM_ESC_PIN,
  AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT);
Bmi160AngleSensor angleSensor;
HorizonProtectedActuator protectedEsc(
  esc,
  angleSensor,
  AEROPENDULUM_HORIZON_THRESHOLD_RAD);
ExperimentRunner experimentRunner(protectedEsc, angleSensor);
WifiCommandServer commandServer;

void halt() {
  protectedEsc.stop();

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

  if (!angleSensor.begin()) {
    halt();
  }

  protectedEsc.stop();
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
