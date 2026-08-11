#include "VelocityController.h"

#include "freertos/task.h"

#ifndef DC_MOTOR_FORWARD_BREAKAWAY_PWM
#error "DC_MOTOR_FORWARD_BREAKAWAY_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_FORWARD_COULOMB_PWM
#error "DC_MOTOR_FORWARD_COULOMB_PWM must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC
#error "DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC must be set from dc_motor_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC
#error "DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC must be set from dc_motor_deadzone_parameters.txt."
#endif

namespace {
constexpr float forwardBreakawayPwm = DC_MOTOR_FORWARD_BREAKAWAY_PWM;
constexpr float forwardCoulombPwm = DC_MOTOR_FORWARD_COULOMB_PWM;
constexpr float minimumMeaningfulForwardVelocityRadPerSec =
  DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC;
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
    encoder(encoder) {}

void VelocityController::begin() {
  activeController = this;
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

float VelocityController::readVelocity() {
  CriticalSection lock(stateMux);
  return latestVelocityRadPerSec;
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
  const ControlStateSnapshot controlState = readControlStateForTick();
  const float velocityRadPerSec =
    encoder.getAngularVelocity(loopPeriodUs);

  if (controlState.referenceRadPerSec == 0.0f) {
    actuator.setInput(0.0f);
    writeLatestVelocity(velocityRadPerSec);
    return;
  }

  if (controlState.shouldResetController) {
    controller.reset();
  }

  const float controllerOutput = controller.update(
    controlState.referenceRadPerSec,
    velocityRadPerSec,
    static_cast<float>(loopPeriodUs) * secondsPerMicrosecond);
  const float compensatedMotorOutput = applyForwardFrictionCompensation(
    controlState.referenceRadPerSec,
    velocityRadPerSec,
    controllerOutput);

  const float motorOutput = constrain(
    compensatedMotorOutput,
    PidControllerWrapper::minimumActuatorInput,
    PidControllerWrapper::maximumActuatorInput);

  writeLatestVelocity(velocityRadPerSec);
  actuator.setInput(motorOutput);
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

void VelocityController::writeLatestVelocity(float velocityRadPerSec) {
  CriticalSection lock(stateMux);
  latestVelocityRadPerSec = velocityRadPerSec;
}

float VelocityController::applyForwardFrictionCompensation(
    float referenceRadPerSec,
    float velocityRadPerSec,
    float motorOutput) const {
  if (referenceRadPerSec < minimumMeaningfulForwardVelocityRadPerSec ||
      motorOutput <= PidControllerWrapper::minimumActuatorInput) {
    return motorOutput;
  }

  const float frictionCompensationPwm =
    velocityRadPerSec <= stoppedVelocityThresholdRadPerSec
      ? forwardBreakawayPwm
      : forwardCoulombPwm;

  if (motorOutput < frictionCompensationPwm) {
    return frictionCompensationPwm;
  }

  return motorOutput;
}
