#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
#include "WifiCommandServer.h"

static constexpr uint32_t wifiConnectTimeoutMs = 15000;

static constexpr uint8_t motorAPwmChannel = 0;

static constexpr uint8_t motorBPwmChannel = 1;

Motor motorA(
  SELF_BALANCING_MOTOR_A_PWM_PIN,
  SELF_BALANCING_MOTOR_A_IN1_PIN,
  SELF_BALANCING_MOTOR_A_IN2_PIN,
  motorAPwmChannel,
  SELF_BALANCING_ACTUATOR_1_INPUT_LOWER_LIMIT,
  SELF_BALANCING_ACTUATOR_1_INPUT_UPPER_LIMIT);
Motor motorB(
  SELF_BALANCING_MOTOR_B_PWM_PIN,
  SELF_BALANCING_MOTOR_B_IN1_PIN,
  SELF_BALANCING_MOTOR_B_IN2_PIN,
  motorBPwmChannel,
  SELF_BALANCING_ACTUATOR_2_INPUT_LOWER_LIMIT,
  SELF_BALANCING_ACTUATOR_2_INPUT_UPPER_LIMIT);
Encoder encoderA(SELF_BALANCING_ENCODER_A1_PIN, SELF_BALANCING_ENCODER_A2_PIN);
Encoder encoderB(SELF_BALANCING_ENCODER_B1_PIN, SELF_BALANCING_ENCODER_B2_PIN);
Bmi160AngleSensor angleSensor;
ExperimentRunner experimentRunner(
  motorA,
  motorB,
  encoderA,
  encoderB,
  angleSensor);
WifiCommandServer commandServer;

void halt() {
  motorA.stop();
  motorB.stop();

  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);

  if (!motorA.begin() || !motorB.begin() || !angleSensor.begin()) {
    halt();
  }

  motorA.stop();
  motorB.stop();
  encoderA.begin();
  encoderB.begin();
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
