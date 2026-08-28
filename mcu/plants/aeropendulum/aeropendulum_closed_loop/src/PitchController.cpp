#include "PitchController.h"

#include "freertos/task.h"

namespace {
PitchController* activeController = nullptr;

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

PitchController::PitchController(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor) {}

void PitchController::begin() {
  latestPitchRad = angleSensor.readPitchRad();
  previousPitchRad = latestPitchRad;
  hasPreviousPitch = true;
  activeController = this;
  timerSemaphore = xSemaphoreCreateBinary();
  xTaskCreate(runTask, "PitchControlLoop", 4096, this, 10, nullptr);
  const uint16_t timerDivider =
    static_cast<uint16_t>(getApbFrequency() / timerBaseClockHz);
  timer = timerBegin(hardwareTimerIndex, timerDivider, true);
  timerAttachInterrupt(timer, &onControlTimer, true);
  timerAlarmWrite(timer, loopPeriodUs, true);
  timerAlarmEnable(timer);
}

void PitchController::setReference(float newReferencePitchRad) {
  CriticalSection lock(stateMux);
  referencePitchRad = newReferencePitchRad;
  enabled = true;
}

void PitchController::stop() {
  {
    CriticalSection lock(stateMux);
    enabled = false;
  }

  actuator.stop();
}

float PitchController::readPitchRad() {
  CriticalSection lock(stateMux);
  return latestPitchRad;
}

void ARDUINO_ISR_ATTR PitchController::onControlTimer() {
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

void PitchController::runTask(void* context) {
  static_cast<PitchController*>(context)->controlTask();
}

void PitchController::controlTask() {
  while (true) {
    if (xSemaphoreTake(timerSemaphore, portMAX_DELAY) == pdTRUE) {
      tick();
    }
  }
}

void PitchController::tick() {
  const ControlStateSnapshot controlState = readControlStateForTick();
  const float pitchRad = angleSensor.readPitchRad();
  const float pitchRateRadPerSec = estimatePitchRate(pitchRad);

  writeLatestPitch(pitchRad);

  if (!controlState.enabled) {
    actuator.stop();
    return;
  }

  actuator.setInput(calculateControlInput(
    controlState.referencePitchRad,
    pitchRad,
    pitchRateRadPerSec));
}

PitchController::ControlStateSnapshot
PitchController::readControlStateForTick() {
  ControlStateSnapshot snapshot;
  CriticalSection lock(stateMux);

  snapshot.referencePitchRad = referencePitchRad;
  snapshot.enabled = enabled;

  return snapshot;
}

void PitchController::writeLatestPitch(float pitchRad) {
  CriticalSection lock(stateMux);
  latestPitchRad = pitchRad;
}

float PitchController::calculateControlInput(
    float targetPitchRad,
    float pitchRad,
    float pitchRateRadPerSec) const {
  const float errorRad = targetPitchRad - pitchRad;
  const float requestedInput = defaultTrimInput +
    proportionalInputPerRad * errorRad -
    derivativeInputPerRadPerSec * pitchRateRadPerSec;

  return constrain(
    requestedInput,
    minimumActuatorInput,
    maximumActuatorInput);
}

float PitchController::estimatePitchRate(float pitchRad) {
  const float dtSeconds =
    static_cast<float>(loopPeriodUs) * secondsPerMicrosecond;

  if (!hasPreviousPitch || dtSeconds <= 0.0f) {
    previousPitchRad = pitchRad;
    hasPreviousPitch = true;
    return 0.0f;
  }

  const float pitchRateRadPerSec = (pitchRad - previousPitchRad) / dtSeconds;
  previousPitchRad = pitchRad;
  return pitchRateRadPerSec;
}
