#include <Arduino.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
#include "WifiCommandServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const int MOTOR_PWM_PIN = 14;
const int MOTOR_AIN1_PIN = 26;
const int MOTOR_AIN2_PIN = 27;
const uint8_t MOTOR_PWM_CHANNEL = 0;
const int ENCODER_A_PIN = 36;
const int ENCODER_B_PIN = 39;

Motor motor(
  MOTOR_PWM_PIN,
  MOTOR_AIN1_PIN,
  MOTOR_AIN2_PIN,
  MOTOR_PWM_CHANNEL);
Encoder encoder(ENCODER_A_PIN, ENCODER_B_PIN);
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
