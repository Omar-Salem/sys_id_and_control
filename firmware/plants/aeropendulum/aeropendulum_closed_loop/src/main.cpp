#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <Ina226Sensor.h>
#include <EscActuator.h>
#include <WifiTcpServer.h>

#include "AngleController.h"
#include "AngleStreamServer.h"

#ifndef AEROPENDULUM_ESC_PIN
#error "AEROPENDULUM_ESC_PIN must be set from the aeropendulum config."
#endif

#ifndef AEROPENDULUM_ACTUATOR_COUNT
#error "AEROPENDULUM_ACTUATOR_COUNT must be set from the aeropendulum config."
#endif

#if AEROPENDULUM_ACTUATOR_COUNT != 1
#error "Aeropendulum closed-loop firmware requires exactly one actuator."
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

namespace {
constexpr uint32_t wifiConnectTimeoutMs = 15000;

EscActuator esc(
  AEROPENDULUM_ESC_PIN,
  AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_FULL_SCALE_LOWER_LIMIT,
  AEROPENDULUM_ACTUATOR_1_FULL_SCALE_UPPER_LIMIT);
Bmi160AngleSensor angleSensor;
Ina226Sensor electricalSensor({
  AEROPENDULUM_SDA_PIN,
  AEROPENDULUM_SCL_PIN,
  AEROPENDULUM_INA226_I2C_ADDRESS,
  AEROPENDULUM_INA226_MAX_CURRENT_AMPS,
  AEROPENDULUM_INA226_SHUNT_RESISTANCE_OHMS});
AngleController angleController(esc, angleSensor, electricalSensor);
AngleStreamServer commandServer;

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

  if (!electricalSensor.begin()) {
    halt();
  }

  if (!angleSensor.begin()) {
    halt();
  }

  esc.stop();
  if (!angleController.begin()) {
    halt();
  }
  Serial.println(GeneratedController::available()
    ? "Generated angle controller available; keep arm hanging for baseline."
    : "No generated controller: angle runs will be rejected; ESC remains off.");

  commandServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    wifiConnectTimeoutMs,
    angleController);
}

void loop() {
  commandServer.poll();
  delay(1);
}
