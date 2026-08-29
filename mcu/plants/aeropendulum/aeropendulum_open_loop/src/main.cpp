#include <Arduino.h>

#include "Bmi160AngleSensor.h"
#include "EscActuator.h"
#include "ExperimentRunner.h"
#include "HorizonProtectedActuator.h"
#include "WifiCommandServer.h"
#include "WifiTcpServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const int ESC_PIN = 14;

extern "C" bool btInUse() {
  return false;
}

EscActuator esc(ESC_PIN);
Bmi160AngleSensor angleSensor;
HorizonProtectedActuator protectedEsc(esc, angleSensor);
ExperimentRunner experimentRunner(protectedEsc, angleSensor);
WifiCommandServer commandServer;

void halt() {
  protectedEsc.stop();

  while (true) {
    delay(1000);
  }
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
    WIFI_CONNECT_TIMEOUT_MS,
    experimentRunner);
}

void loop() {
  commandServer.poll();
  delay(1);
}
