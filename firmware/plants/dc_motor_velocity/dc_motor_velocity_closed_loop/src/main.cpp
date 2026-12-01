#include <Arduino.h>
#include <Encoder.h>
#include <Motor.h>
#include <WifiTcpServer.h>

#include "MotorController.h"
#include "MotorStreamServer.h"

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const uint8_t MOTOR_PWM_CHANNEL = 0;

Motor motor(
  DC_MOTOR_MOTOR_A_PWM_PIN,
  DC_MOTOR_MOTOR_A_IN1_PIN,
  DC_MOTOR_MOTOR_A_IN2_PIN,
  MOTOR_PWM_CHANNEL,
  DC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT,
  DC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT);
#ifdef DC_MOTOR_POSITION_CONTROL
Encoder encoder(DC_MOTOR_ENCODER_A1_PIN, DC_MOTOR_ENCODER_A2_PIN, Encoder::Decoding::Quadrature);
#else
Encoder encoder(DC_MOTOR_ENCODER_A1_PIN, DC_MOTOR_ENCODER_A2_PIN, Encoder::Decoding::RisingA);
#endif
MotorController motorController(motor, encoder);
MotorStreamServer motorStreamServer;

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
  motorController.begin();

  motorStreamServer.begin(
    WifiTcpServer::buildConfigFromDefines(),
    WIFI_CONNECT_TIMEOUT_MS,
    motorController);
}

void loop() {
  motorStreamServer.poll();
  delay(1);
}
