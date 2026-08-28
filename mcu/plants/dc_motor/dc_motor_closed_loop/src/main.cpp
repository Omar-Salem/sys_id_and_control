#include <Arduino.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "VelocityController.h"
#include "VelocityStreamServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const int MOTOR_PWM_PIN = 12;
const int MOTOR_AIN1_PIN = 22;
const int MOTOR_AIN2_PIN = 23;
const uint8_t MOTOR_PWM_CHANNEL = 0;
const int ENCODER_A_PIN = 32;
const int ENCODER_B_PIN = 33;

Motor motor(
  MOTOR_PWM_PIN,
  MOTOR_AIN1_PIN,
  MOTOR_AIN2_PIN,
  MOTOR_PWM_CHANNEL);
Encoder encoder(ENCODER_A_PIN, ENCODER_B_PIN);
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
