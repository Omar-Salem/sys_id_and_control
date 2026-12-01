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
Encoder encoderA(SELF_BALANCING_ENCODER_A1_PIN, SELF_BALANCING_ENCODER_A2_PIN, Encoder::Decoding::RisingA);
Encoder encoderB(SELF_BALANCING_ENCODER_B1_PIN, SELF_BALANCING_ENCODER_B2_PIN, Encoder::Decoding::RisingA);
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
  Serial.println("Startup halted; motors stopped.");
  Serial.flush();

  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\nSelf-balancing open-loop firmware starting.");

  Serial.println("Initializing motor A...");
  if (!motorA.begin()) {
    Serial.println("ERROR: motor A PWM initialization failed.");
    halt();
  }

  Serial.println("Initializing motor B...");
  if (!motorB.begin()) {
    Serial.println("ERROR: motor B PWM initialization failed.");
    halt();
  }

#if SELF_BALANCING_ENABLE_BMI160
  Serial.println("Initializing BMI160 angle sensor...");
  if (!angleSensor.begin()) {
    Serial.println("ERROR: BMI160 initialization failed; check I2C wiring, power, and sensor address.");
    halt();
  }
#else
  Serial.println("BMI160 disabled; pitch output is a zero placeholder.");
#endif

  motorA.stop();
  motorB.stop();
  Serial.println("Initializing encoders...");
  encoderA.begin();
  encoderB.begin();
  Serial.println("Starting acquisition timer...");
  experimentRunner.begin();

  Serial.println("Hardware initialization complete; starting Wi-Fi.");
  commandServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    wifiConnectTimeoutMs,
    experimentRunner);
}

void loop() {
  commandServer.poll();
  delay(1);
}
