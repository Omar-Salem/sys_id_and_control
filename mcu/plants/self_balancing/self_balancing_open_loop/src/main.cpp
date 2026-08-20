#include <Arduino.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
#include "WifiCommandServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

Motor motor;
Encoder encoder;
ExperimentRunner experimentRunner(motor, encoder);
WifiCommandServer commandServer;

void halt() {
  motor.stop();

  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);

  if (!motor.begin()) {
    halt();
  }

  motor.stop();
  encoder.begin();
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
