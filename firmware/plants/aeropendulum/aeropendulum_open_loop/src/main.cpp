#include <Arduino.h>
#include "FirmwareLog.h"
#include <esp_system.h>
#include <Bmi160AngleSensor.h>
#include <Ina226Sensor.h>
#include <EscActuator.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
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
ExperimentRunner experimentRunner(esc, angleSensor, electricalSensor);
WifiCommandServer commandServer;

void halt(const char* reason) {
  esc.stop();
  FirmwareLog::instance().printf("[aeropendulum] HALT motor-off: %s\n", reason);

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
  const auto resetReason = esp_reset_reason();
  FirmwareLog::instance().printf("[aeropendulum] BOOT reset_reason=%d brownout=%d panic=%d interrupt_wdt=%d task_wdt=%d other_wdt=%d\n",
    static_cast<int>(resetReason), resetReason == ESP_RST_BROWNOUT,
    resetReason == ESP_RST_PANIC, resetReason == ESP_RST_INT_WDT,
    resetReason == ESP_RST_TASK_WDT, resetReason == ESP_RST_WDT);

  if (!esc.begin()) {
    halt("ESC initialization failed");
  }

  if (!electricalSensor.begin()) {
    halt("INA226 initialization failed");
  }

  if (!angleSensor.begin()) {
    halt("angle sensor initialization failed");
  }

  esc.stop();
  experimentRunner.begin();
  FirmwareLog::instance().printf("[aeropendulum] ESC and angle sensor ready; motor-off; starting network\n");

  commandServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    wifiConnectTimeoutMs,
    experimentRunner);
}

void loop() {
  commandServer.poll();
  delay(1);
}
