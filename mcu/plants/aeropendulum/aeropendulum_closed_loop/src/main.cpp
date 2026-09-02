#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <EscActuator.h>
#include <WifiTcpServer.h>

#include "PitchController.h"
#include "PitchStreamServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

extern "C" bool btInUse() {
  return false;
}

EscActuator esc(AEROPENDULUM_ESC_PIN);
Bmi160AngleSensor angleSensor;
PitchController pitchController(esc, angleSensor);
PitchStreamServer pitchStreamServer;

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

  if (!angleSensor.begin()) {
    halt();
  }

  esc.stop();
  pitchController.begin();

  pitchStreamServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    WIFI_CONNECT_TIMEOUT_MS,
    pitchController);
}

void loop() {
  pitchStreamServer.poll();
  delay(1);
}
