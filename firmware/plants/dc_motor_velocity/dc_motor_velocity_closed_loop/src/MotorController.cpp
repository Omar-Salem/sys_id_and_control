#include "MotorController.h"

#include "freertos/task.h"
#include <cmath>

namespace {
#ifndef DC_MOTOR_POSITION_CONTROL
#ifndef DC_MOTOR_FORWARD_BREAKAWAY_PWM
#error "DC_MOTOR_FORWARD_BREAKAWAY_PWM must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_FORWARD_COULOMB_PWM
#error "DC_MOTOR_FORWARD_COULOMB_PWM must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_REVERSE_BREAKAWAY_PWM
#error "DC_MOTOR_REVERSE_BREAKAWAY_PWM must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_REVERSE_COULOMB_PWM
#error "DC_MOTOR_REVERSE_COULOMB_PWM must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC
#error "DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC
#error "DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

#ifndef DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC
#error "DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC must be set from dc_motor_velocity_deadzone_parameters.txt."
#endif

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

#endif

MotorController* activeController = nullptr;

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

MotorController::MotorController(
    Actuator& actuator,
    Encoder& encoder)
  : actuator(actuator),
    measurement(encoder) {}

void MotorController::begin() {
  activeController = this;
  measurement.prime(loopPeriodUs);
  timerSemaphore = xSemaphoreCreateBinary();
  xTaskCreate(runTask, "ControlLoop", 4096, this, 10, nullptr);
  const uint16_t timerDivider =
    static_cast<uint16_t>(getApbFrequency() / timerBaseClockHz);
  timer = timerBegin(hardwareTimerIndex, timerDivider, true);
  timerAttachInterrupt(timer, &onControlTimer, true);
  timerAlarmWrite(timer, loopPeriodUs, true);
  timerAlarmEnable(timer);
}

bool MotorController::setReference(float newReference) {
  if (!std::isfinite(newReference)) {
    stop();
    return false;
  }
  CriticalSection lock(stateMux);
  if (!enabled) resetControllerOnNextTick = true;
  reference = newReference;
#ifdef DC_MOTOR_POSITION_CONTROL
  enabled = true; // Zero is a real position target, not a stop command.
#else
  enabled = reference != 0.0f;
#endif
  return true;
}

void MotorController::stop() {
  CriticalSection lock(stateMux);
  enabled = false;
  resetControllerOnNextTick = true;
  actuator.stop();
}

MotorController::Telemetry MotorController::readTelemetry() {
  CriticalSection lock(stateMux);
  return latestTelemetry;
}

void ARDUINO_ISR_ATTR MotorController::onControlTimer() {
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

void MotorController::runTask(void* context) {
  static_cast<MotorController*>(context)->controlTask();
}

void MotorController::controlTask() {
  while (true) {
    if (xSemaphoreTake(timerSemaphore, portMAX_DELAY) == pdTRUE) {
      tick();
    }
  }
}

void MotorController::tick() {
  const uint32_t timestampUs = micros();
  const ControlStateSnapshot controlState = readControlStateForTick();
  const auto sampledMeasurement = measurement.read(loopPeriodUs);
  const float measurementValue = sampledMeasurement.filtered;
  if (!std::isfinite(measurementValue)) {
    stop();
    return;
  }

  if (!controlState.enabled) {
    actuator.setInput(0.0f);
    writeTelemetry(timestampUs, measurementValue, controlState.reference, 0.0f);
    return;
  }

  if (controlState.shouldResetController) {
    controller.reset();
  }

  const float controllerOutput = controller.update(
    controlState.reference,
    measurementValue,
    static_cast<float>(loopPeriodUs) * secondsPerMicrosecond);
#ifdef DC_MOTOR_POSITION_CONTROL
  const float compensatedMotorOutput = controllerOutput;
#else
  const float compensatedMotorOutput = applyFrictionCompensation(
    controlState.reference,
    measurementValue,
    controllerOutput);
#endif

  float motorOutput = constrain(
    compensatedMotorOutput,
    GeneratedController::minimumActuatorInput,
    GeneratedController::maximumActuatorInput);

  {
    CriticalSection lock(stateMux);
    if (!enabled) motorOutput = 0.0f;
    actuator.setInput(motorOutput);
  }
  writeTelemetry(timestampUs, measurementValue, controlState.reference, motorOutput);
}

MotorController::ControlStateSnapshot
MotorController::readControlStateForTick() {
  ControlStateSnapshot snapshot;
  CriticalSection lock(stateMux);

  snapshot.reference = reference;
  snapshot.enabled = enabled;
  snapshot.shouldResetController = resetControllerOnNextTick;
  resetControllerOnNextTick = false;

  return snapshot;
}

void MotorController::writeTelemetry(
    uint32_t timestampUs, float value, float reference, float pwm) {
  CriticalSection lock(stateMux);
  latestTelemetry.timestampUs = timestampUs;
  latestTelemetry.measurementValue = value;
  latestTelemetry.reference = reference;
  latestTelemetry.pwmCommand = pwm;
}

#ifndef DC_MOTOR_POSITION_CONTROL
float MotorController::applyFrictionCompensation(
    float reference,
    float measurementValue,
    float motorOutput) const {
  if (reference > 0.0f) {
    return applyDirectionalFrictionCompensation(
      reference,
      measurementValue,
      motorOutput,
      1.0f,
      forwardBreakawayPwm,
      forwardCoulombPwm,
      minimumMeaningfulForwardVelocityRadPerSec);
  }

  if (reference < 0.0f) {
    return applyDirectionalFrictionCompensation(
      reference,
      measurementValue,
      motorOutput,
      -1.0f,
      reverseBreakawayPwm,
      reverseCoulombPwm,
      minimumMeaningfulReverseVelocityRadPerSec);
  }

  return motorOutput;
}

float MotorController::applyDirectionalFrictionCompensation(
    float reference,
    float measurementValue,
    float motorOutput,
    float direction,
    float breakawayPwm,
    float coulombPwm,
    float minimumMeaningfulVelocityRadPerSec) const {
  const float directedReference = direction * reference;
  const float directedVelocity = direction * measurementValue;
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

#endif
