#include <Arduino.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "VelocityController.h"
#include "VelocityStreamServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

Motor motor;
Encoder encoder;
VelocityController velocityController(motor, encoder);
VelocityStreamServer velocityStreamServer;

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
  velocityController.begin();

  velocityStreamServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    WIFI_CONNECT_TIMEOUT_MS,
    velocityController);
}

void loop() {
  velocityStreamServer.poll();
  delay(1);
}
