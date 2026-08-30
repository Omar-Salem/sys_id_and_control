#include <Arduino.h>

#include "EscActuator.h"
#include "ExperimentRunner.h"
#include "WifiCommandServer.h"
#include "WifiTcpServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

extern "C" bool btInUse() {
  return false;
}

EscActuator esc(AEROPENDULUM_ESC_PIN);
ExperimentRunner experimentRunner(esc);
WifiCommandServer commandServer;

void halt() {
  esc.stop();

  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);

  if (!esc.begin()) {
    halt();
  }

  esc.stop();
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
