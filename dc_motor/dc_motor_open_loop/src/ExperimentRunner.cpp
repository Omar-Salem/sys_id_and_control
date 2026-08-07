#include "ExperimentRunner.h"

#include "esp_timer.h"
#include "freertos/task.h"

namespace {
ExperimentRunner* activeRunner = nullptr;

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

ExperimentRunner::ExperimentRunner(
    Actuator& actuator,
    VelocitySensor& velocitySensor)
  : actuator(actuator),
    velocitySensor(velocitySensor) {}

void ExperimentRunner::begin() {
  activeRunner = this;
  timerSemaphore = xSemaphoreCreateBinary();
  xTaskCreate(runTask, "OpenLoop", 4096, this, 10, nullptr);
  const uint16_t timerDivider =
    static_cast<uint16_t>(getApbFrequency() / timerBaseClockHz);
  timer = timerBegin(hardwareTimerIndex, timerDivider, true);
  timerAttachInterrupt(timer, &onControlTimer, true);
  timerAlarmWrite(timer, loopPeriodUs, true);
  timerAlarmEnable(timer);
}

bool ExperimentRunner::start(
    const uint8_t* initialCommands,
    size_t initialCommandCount,
    size_t newExpectedCommandCount) {
  if (initialCommands == nullptr ||
      initialCommandCount == 0 ||
      newExpectedCommandCount == 0 ||
      initialCommandCount > newExpectedCommandCount ||
      initialCommandCount > commandBufferCapacity) {
    return false;
  }

  {
    CriticalSection lock(stateMux);

    if (state == State::running) {
      return false;
    }

    runGeneration++;
    reset(State::running);
    expectedCommandCount = newExpectedCommandCount;

    for (size_t index = 0; index < initialCommandCount; index++) {
      pushCommand(initialCommands[index]);
    }
  }

  actuator.setInput(0.0f);
  return true;
}

size_t ExperimentRunner::pushCommands(
    const uint8_t* newCommands,
    size_t newCommandCount) {
  if (newCommands == nullptr) {
    return 0;
  }

  size_t acceptedCommandCount = 0;
  CriticalSection lock(stateMux);

  while (state == State::running &&
         acceptedCommandCount < newCommandCount &&
         pushCommand(newCommands[acceptedCommandCount])) {
    acceptedCommandCount++;
  }

  return acceptedCommandCount;
}

void ExperimentRunner::abort() {
  {
    CriticalSection lock(stateMux);
    runGeneration++;
    reset(State::idle);
  }

  actuator.setInput(0.0f);
}

bool ExperimentRunner::isComplete() {
  return hasState(State::complete);
}

bool ExperimentRunner::isInvalid() {
  return hasState(State::invalid);
}

size_t ExperimentRunner::getWritableCommandCount() {
  CriticalSection lock(stateMux);
  const size_t count =
    state == State::running ? writableCommandCount() : 0;

  return count;
}

size_t ExperimentRunner::getReadableResultCount() {
  CriticalSection lock(stateMux);
  const bool hasReadableRun =
    state == State::running || state == State::complete;
  const size_t count = hasReadableRun ? queuedResultCount : 0;

  return count;
}

bool ExperimentRunner::popResult(ExperimentRunner::Sample& sample) {
  CriticalSection lock(stateMux);

  const bool hasReadableRun =
    state == State::running || state == State::complete;

  if (!hasReadableRun || queuedResultCount == 0) {
    return false;
  }

  sample = resultBuffer[resultReadIndex];
  resultReadIndex = (resultReadIndex + 1) % resultBufferCapacity;
  queuedResultCount--;

  return true;
}

void ARDUINO_ISR_ATTR ExperimentRunner::onControlTimer() {
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(activeRunner->timerSemaphore, &higherPriorityTaskWoken);

  if (higherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

void ExperimentRunner::runTask(void* context) {
  static_cast<ExperimentRunner*>(context)->controlTask();
}

void ExperimentRunner::controlTask() {
  while (true) {
    xSemaphoreTake(timerSemaphore, portMAX_DELAY);
    tick();
  }
}

void ExperimentRunner::tick() {
  const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
  const TickPlan plan = prepareTick(nowUs);

  if (plan.shouldInvalidate) {
    finish(plan.generation, State::invalid);
    return;
  }

  if (plan.shouldPrimeSensor) {
    velocitySensor.getVelocityEstimate(loopPeriodUs);
  }

  if (plan.shouldStoreSample) {
    if (plan.elapsedSinceLastTickUs > droppedTickThresholdUs) {
      finish(plan.generation, State::invalid);
      return;
    }

    const VelocityEstimate velocityEstimate =
      velocitySensor.getVelocityEstimate(
        static_cast<uint32_t>(plan.elapsedSinceLastTickUs));
    const Sample sample = {
      static_cast<uint32_t>(nowUs),
      plan.sampledCommand,
      velocityEstimate.velocityRadPerSec,
      velocityEstimate.positionRad
    };

    if (!storeSample(plan.generation, sample)) {
      finish(plan.generation, State::invalid);
      return;
    }
  }

  if (plan.shouldApplyCommand) {
    applyCommand(plan.generation, plan.commandToApply);
  }

  if (plan.shouldComplete) {
    finish(plan.generation, State::complete);
  }
}

ExperimentRunner::TickPlan ExperimentRunner::prepareTick(uint64_t nowUs) {
  TickPlan plan;
  CriticalSection lock(stateMux);

  if (state != State::running) {
    return plan;
  }

  plan.generation = runGeneration;

  if (!hasAppliedCommand) {
    if (!popCommand(plan.commandToApply)) {
      plan.shouldInvalidate = true;
      return plan;
    }

    lastTickTimeUs = nowUs;
    hasAppliedCommand = true;
    plan.shouldPrimeSensor = true;
    plan.shouldApplyCommand = true;
    return plan;
  }

  plan.sampledCommand = lastAppliedCommand;
  plan.shouldStoreSample = true;

  if (nowUs > lastTickTimeUs) {
    plan.elapsedSinceLastTickUs = nowUs - lastTickTimeUs;
    lastTickTimeUs = nowUs;
  } else {
    plan.elapsedSinceLastTickUs = 1;
    lastTickTimeUs++;
  }

  if (consumedCommandCount < expectedCommandCount) {
    if (!popCommand(plan.commandToApply)) {
      plan.shouldInvalidate = true;
      return plan;
    }

    plan.shouldApplyCommand = true;
    return plan;
  }

  plan.shouldComplete = true;
  return plan;
}

void ExperimentRunner::reset(State nextState) {
  expectedCommandCount = 0;
  receivedCommandCount = 0;
  consumedCommandCount = 0;
  commandReadIndex = 0;
  commandWriteIndex = 0;
  queuedCommandCount = 0;
  resultReadIndex = 0;
  resultWriteIndex = 0;
  queuedResultCount = 0;
  lastTickTimeUs = 0;
  lastAppliedCommand = 0;
  hasAppliedCommand = false;
  state = nextState;
}

void ExperimentRunner::finish(uint32_t generation, State nextState) {
  bool shouldStop = false;

  {
    CriticalSection lock(stateMux);

    if (isRunning(generation)) {
      state = nextState;
      lastAppliedCommand = 0;
      shouldStop = true;
    }
  }

  if (shouldStop) {
    actuator.setInput(0.0f);
  }
}

bool ExperimentRunner::hasState(State expectedState) {
  CriticalSection lock(stateMux);
  return state == expectedState;
}

bool ExperimentRunner::isRunning(uint32_t generation) const {
  return state == State::running && runGeneration == generation;
}

size_t ExperimentRunner::writableCommandCount() const {
  if (receivedCommandCount >= expectedCommandCount) {
    return 0;
  }

  const size_t expectedCommandRemainder =
    expectedCommandCount - receivedCommandCount;
  const size_t bufferRemainder =
    commandBufferCapacity - queuedCommandCount;

  return min(expectedCommandRemainder, bufferRemainder);
}

bool ExperimentRunner::pushCommand(uint8_t command) {
  if (writableCommandCount() == 0) {
    return false;
  }

  commandBuffer[commandWriteIndex] = command;
  commandWriteIndex = (commandWriteIndex + 1) % commandBufferCapacity;
  queuedCommandCount++;
  receivedCommandCount++;

  return true;
}

bool ExperimentRunner::popCommand(uint8_t& command) {
  if (queuedCommandCount == 0 ||
      consumedCommandCount >= expectedCommandCount) {
    return false;
  }

  command = commandBuffer[commandReadIndex];
  commandReadIndex = (commandReadIndex + 1) % commandBufferCapacity;
  queuedCommandCount--;
  consumedCommandCount++;

  return true;
}

bool ExperimentRunner::pushResult(const ExperimentRunner::Sample& sample) {
  if (queuedResultCount >= resultBufferCapacity) {
    return false;
  }

  resultBuffer[resultWriteIndex] = sample;
  resultWriteIndex = (resultWriteIndex + 1) % resultBufferCapacity;
  queuedResultCount++;

  return true;
}

bool ExperimentRunner::storeSample(
    uint32_t generation,
    const ExperimentRunner::Sample& sample) {
  CriticalSection lock(stateMux);
  const bool stored = isRunning(generation) && pushResult(sample);

  return stored;
}

void ExperimentRunner::applyCommand(uint32_t generation, uint8_t command) {
  bool shouldApply = false;

  {
    CriticalSection lock(stateMux);

    if (isRunning(generation)) {
      lastAppliedCommand = command;
      shouldApply = true;
    }
  }

  if (shouldApply) {
    actuator.setInput(static_cast<float>(command));
  }
}
