#include <Arduino.h>
#include <Bmi160AngleSensor.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "ExperimentRunner.h"
#include "WifiCommandServer.h"

static constexpr uint32_t wifiConnectTimeoutMs = 15000;

static constexpr int encoderAPin1 = 36;
static constexpr int encoderAPin2 = 39;
static constexpr int encoderBPin1 = 34;
static constexpr int encoderBPin2 = 35;

static constexpr int motorAPwmPin = 14;
static constexpr int motorAIn1Pin = 26;
static constexpr int motorAIn2Pin = 27;
static constexpr uint8_t motorAPwmChannel = 0;

static constexpr int motorBPwmPin = 32;
static constexpr int motorBIn1Pin = 25;
static constexpr int motorBIn2Pin = 33;
static constexpr uint8_t motorBPwmChannel = 1;

Motor motorA(
  motorAPwmPin,
  motorAIn1Pin,
  motorAIn2Pin,
  motorAPwmChannel);
Motor motorB(
  motorBPwmPin,
  motorBIn1Pin,
  motorBIn2Pin,
  motorBPwmChannel);
Encoder encoderA(encoderAPin1, encoderAPin2);
Encoder encoderB(encoderBPin1, encoderBPin2);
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
