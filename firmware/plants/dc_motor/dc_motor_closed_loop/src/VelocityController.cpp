#include "VelocityController.h"

#include "freertos/task.h"

#ifndef DC_MOTOR_FORWARD_BREAKAWAY_PWM
#error "DC_MOTOR_FORWARD_BREAKAWAY_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_FORWARD_COULOMB_PWM
#error "DC_MOTOR_FORWARD_COULOMB_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_REVERSE_BREAKAWAY_PWM
#error "DC_MOTOR_REVERSE_BREAKAWAY_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_REVERSE_COULOMB_PWM
#error "DC_MOTOR_REVERSE_COULOMB_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC
#error "DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC
#error "DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC
#error "DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC must be set from dc_motor_deadzone_parameters.txt."
#endif

namespace {
constexpr float forwardBreakawayPwm = DC_MOTOR_FORWARD_BREAKAWAY_PWM;
constexpr float forwardCoulombPwm = DC_MOTOR_FORWARD_COULOMB_PWM;
constexpr float reverseBreakawayPwm = DC_MOTOR_REVERSE_BREAKAWAY_PWM;
constexpr float reverseCoulombPwm = DC_MOTOR_REVERSE_COULOMB_PWM;
constexpr float minimumMeaningfulForwardVelocityRadPerSec =
  DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC;
constexpr float minimumMeaningfulReverseVelocityRadPerSec =
  DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC;
constexpr float stoppedVelocityThresholdRadPerSec =
  DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC;

VelocityController* activeController = nullptr;

class CriticalSection final {
public:
  explicit CriticalSection(portMUX_TYPE& newMux)
    : mux(&newMux) {
    portENTER_CRITICAL(mux);
  }

  ~CriticalSection() {
    portEXIT_CRITICAL(mux);
  }

  CriticalSection(const CriticalSection&) = delete;
  CriticalSection& operator=(const CriticalSection&) = delete;

private:
  portMUX_TYPE* const mux;
};
}

VelocityController::VelocityController(
    Actuator& actuator,
    Encoder& encoder)
  : actuator(actuator),
    encoder(encoder),
    velocityEstimator(DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION) {}

void VelocityController::begin() {
  activeController = this;
  measurementFilter.reset(0.0f);
  timerSemaphore = xSemaphoreCreateBinary();
  xTaskCreate(runTask, "ControlLoop", 4096, this, 10, nullptr);
  const uint16_t timerDivider =
    static_cast<uint16_t>(getApbFrequency() / timerBaseClockHz);
  timer = timerBegin(hardwareTimerIndex, timerDivider, true);
  timerAttachInterrupt(timer, &onControlTimer, true);
  timerAlarmWrite(timer, loopPeriodUs, true);
  timerAlarmEnable(timer);
}

void VelocityController::setReference(float newReferenceRadPerSec) {
  CriticalSection lock(stateMux);
  const bool starting = referenceRadPerSec == 0.0f &&
    newReferenceRadPerSec != 0.0f;

  if (starting) {
    resetControllerOnNextTick = true;
  }

  referenceRadPerSec = newReferenceRadPerSec;
}

VelocityController::Telemetry VelocityController::readTelemetry() {
  CriticalSection lock(stateMux);
  return latestTelemetry;
}

void ARDUINO_ISR_ATTR VelocityController::onControlTimer() {
  if (activeController == nullptr ||
      activeController->timerSemaphore == nullptr) {
    return;
  }

  BaseType_t higherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(
    activeController->timerSemaphore,
    &higherPriorityTaskWoken);

  if (higherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

void VelocityController::runTask(void* context) {
  static_cast<VelocityController*>(context)->controlTask();
}

void VelocityController::controlTask() {
  while (true) {
    if (xSemaphoreTake(timerSemaphore, portMAX_DELAY) == pdTRUE) {
      tick();
    }
  }
}

void VelocityController::tick() {
  const uint32_t timestampUs = micros();
  const ControlStateSnapshot controlState = readControlStateForTick();
  const float estimatedVelocityRadPerSec =
    velocityEstimator.estimateAngularVelocity(
      encoder,
      loopPeriodUs);
  const float velocityRadPerSec =
    measurementFilter.update(estimatedVelocityRadPerSec);

  if (controlState.referenceRadPerSec == 0.0f) {
    actuator.setInput(0.0f);
    writeTelemetry(timestampUs, velocityRadPerSec, controlState.referenceRadPerSec, 0.0f);
    return;
  }

  if (controlState.shouldResetController) {
    controller.reset();
  }

  const float controllerOutput = controller.update(
    controlState.referenceRadPerSec,
    velocityRadPerSec,
    static_cast<float>(loopPeriodUs) * secondsPerMicrosecond);
  const float compensatedMotorOutput = applyFrictionCompensation(
    controlState.referenceRadPerSec,
    velocityRadPerSec,
    controllerOutput);

  const float motorOutput = constrain(
    compensatedMotorOutput,
    GeneratedController::minimumActuatorInput,
    GeneratedController::maximumActuatorInput);

  actuator.setInput(motorOutput);
  writeTelemetry(timestampUs, velocityRadPerSec, controlState.referenceRadPerSec, motorOutput);
}

VelocityController::ControlStateSnapshot
VelocityController::readControlStateForTick() {
  ControlStateSnapshot snapshot;
  CriticalSection lock(stateMux);

  snapshot.referenceRadPerSec = referenceRadPerSec;
  snapshot.shouldResetController = resetControllerOnNextTick;
  resetControllerOnNextTick = false;

  return snapshot;
}

void VelocityController::writeTelemetry(
    uint32_t timestampUs, float velocity, float reference, float pwm) {
  CriticalSection lock(stateMux);
  latestTelemetry.timestampUs = timestampUs;
  latestTelemetry.velocityRadPerSec = velocity;
  latestTelemetry.referenceRadPerSec = reference;
  latestTelemetry.pwmCommand = pwm;
}

float VelocityController::applyFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput) const {
  if (referenceRadPerSec > 0.0f) {
    return applyDirectionalFrictionCompensation(
      referenceRadPerSec,
      velocityRadPerSec,
      motorOutput,
      1.0f,
      forwardBreakawayPwm,
      forwardCoulombPwm,
      minimumMeaningfulForwardVelocityRadPerSec);
  }

  if (referenceRadPerSec < 0.0f) {
    return applyDirectionalFrictionCompensation(
      referenceRadPerSec,
      velocityRadPerSec,
      motorOutput,
      -1.0f,
      reverseBreakawayPwm,
      reverseCoulombPwm,
      minimumMeaningfulReverseVelocityRadPerSec);
  }

  return motorOutput;
}

float VelocityController::applyDirectionalFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput,
    float direction,
    float breakawayPwm,
    float coulombPwm,
    float minimumMeaningfulVelocityRadPerSec) const {
  const float directedReference = direction * referenceRadPerSec;
  const float directedVelocity = direction * velocityRadPerSec;
  const float directedMotorOutput = direction * motorOutput;

  if (directedReference < minimumMeaningfulVelocityRadPerSec ||
      directedMotorOutput <= 0.0f) {
    return motorOutput;
  }

  const float frictionCompensationPwm =
    directedVelocity <= stoppedVelocityThresholdRadPerSec
      ? breakawayPwm
      : coulombPwm;

  if (directedMotorOutput < frictionCompensationPwm) {
    return direction * frictionCompensationPwm;
  }

  return motorOutput;
}
