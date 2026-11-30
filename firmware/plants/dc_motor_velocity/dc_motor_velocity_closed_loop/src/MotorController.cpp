#include "MotorController.h"

#include "freertos/task.h"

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
    runtime(controller,Runtime::configuredFriction(),
      GeneratedController::minimumActuatorInput,GeneratedController::maximumActuatorInput) {}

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
  CriticalSection lock(stateMux);
  const bool accepted = !latestTelemetry.timingFault && controlState.setReference(newReference);
  if (!accepted) actuator.stop();
  return accepted;
}

void MotorController::stop() {
  CriticalSection lock(stateMux);
  controlState.stop();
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
  portENTER_CRITICAL_ISR(&activeController->stateMux);
  ++activeController->releaseSequence;
  activeController->releaseTimestampUs = micros();
  xSemaphoreGiveFromISR(
    activeController->timerSemaphore,
    &higherPriorityTaskWoken);
  portEXIT_CRITICAL_ISR(&activeController->stateMux);

  if (higherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

void MotorController::runTask(void* context) {
  static_cast<MotorController*>(context)->controlTask();
}

void MotorController::controlTask() {
  bool faultReported = false;
  while (true) {
    if (xSemaphoreTake(timerSemaphore, portMAX_DELAY) == pdTRUE) {
      tick();
      const auto telemetry = readTelemetry();
      if (telemetry.timingFault && !faultReported) {
        Serial.printf("Motor control timing fault: missed releases=%lu, elapsed since release=%lu us\n",
          static_cast<unsigned long>(telemetry.missedReleases),
          static_cast<unsigned long>(telemetry.elapsedSinceReleaseUs));
        faultReported = true;
      }
    }
  }
}

void MotorController::tick() {
  uint32_t timestampUs;
  uint32_t sequence;
  uint32_t releasedUs;
  ControlStateSnapshot state;
  {
    CriticalSection lock(stateMux);
    // Consume a release arriving after the blocking take but before this snapshot.
    xSemaphoreTake(timerSemaphore,0);
    sequence = releaseSequence;
    releasedUs = releaseTimestampUs;
    timestampUs = micros();
    state = controlState.snapshot();
    const uint32_t releases = sequence-handledSequence;
    handledSequence = sequence;
    if (state.enabled && releases != 1) {
      latchTimingFault(releases-1,timestampUs-releasedUs);
      return;
    }
  }
  const auto sampledMeasurement = measurement.read(loopPeriodUs);
  const float measurementValue = sampledMeasurement.filtered;
  const auto tick = runtime.update(state,measurementValue,timestampUs,
    static_cast<float>(loopPeriodUs)*secondsPerMicrosecond);
  if (!tick.valid) { stop(); return; }
  float motorOutput;
  {
    CriticalSection lock(stateMux);
    const uint32_t elapsedUs = micros()-releasedUs;
    if (state.enabled && (releaseSequence != sequence || elapsedUs >= loopPeriodUs)) {
      latchTimingFault(releaseSequence-sequence,elapsedUs);
      return;
    }
    motorOutput = runtime.commit(tick,controlState.isEnabled()).input;
    actuator.setInput(motorOutput);
  }
  writeTelemetry(timestampUs,measurementValue,state.reference,motorOutput);
}

// Caller holds stateMux: latch once and prevent reference updates from restarting output.
void MotorController::latchTimingFault(uint32_t missed,uint32_t elapsedUs) {
  controlState.stop();
  actuator.stop();
  latestTelemetry.timestampUs = micros();
  latestTelemetry.pwmCommand = 0.0f;
  latestTelemetry.timingFault = true;
  latestTelemetry.missedReleases = missed;
  latestTelemetry.elapsedSinceReleaseUs = elapsedUs;
}

void MotorController::writeTelemetry(
    uint32_t timestampUs, float value, float reference, float pwm) {
  CriticalSection lock(stateMux);
  latestTelemetry.timestampUs = timestampUs;
  latestTelemetry.measurementValue = value;
  latestTelemetry.reference = reference;
  latestTelemetry.pwmCommand = pwm;
}
