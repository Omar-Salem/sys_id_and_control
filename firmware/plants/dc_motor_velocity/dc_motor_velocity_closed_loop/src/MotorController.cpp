#include "MotorController.h"

#include "freertos/task.h"
#include <cmath>

namespace {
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
    measurement(encoder),
    friction({DC_MOTOR_FORWARD_BREAKAWAY_PWM, DC_MOTOR_FORWARD_COULOMB_PWM,
      DC_MOTOR_REVERSE_BREAKAWAY_PWM, DC_MOTOR_REVERSE_COULOMB_PWM,
      DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC,
      DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC,
      DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC,
      2.0f*PI/DC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION}) {}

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
  friction.observe(measurementValue,timestampUs);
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
    friction.reset();
  }

  const float controllerOutput = controller.update(
    controlState.reference,
    measurementValue,
    static_cast<float>(loopPeriodUs) * secondsPerMicrosecond);
  const float compensatedMotorOutput = friction.apply(
    controlState.reference,measurementValue,controllerOutput);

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
