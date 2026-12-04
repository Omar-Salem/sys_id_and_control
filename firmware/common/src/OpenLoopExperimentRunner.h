#pragma once

#include <Arduino.h>
#include "FirmwareLog.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "OpenLoopCriticalSection.h"

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity = 1024,
  size_t ResultBufferCapacity = 2048>
class OpenLoopExperimentRunner {
  static constexpr uint32_t timerBaseClockHz = 1000000;

public:
  using Command = CommandT;
  using Sample = SampleT;

  static constexpr uint32_t samplingPeriodUs = timerBaseClockHz / LoopRateHz;
  static constexpr size_t commandBufferCapacity = CommandBufferCapacity;
  static constexpr size_t resultBufferCapacity = ResultBufferCapacity;
  static constexpr size_t maximumCalibrationSize = 0;

  bool configureInput(const uint8_t*,size_t size,size_t) { return size==0; }

  void begin() {
    activeRunnerSlot() = this;
    timerSemaphore = xSemaphoreCreateBinary();
    xTaskCreate(runTask, "OpenLoop", 4096, this, 10, nullptr);
    const uint16_t timerDivider =
      static_cast<uint16_t>(getApbFrequency() / timerBaseClockHz);
    timer = timerBegin(hardwareTimerIndex, timerDivider, true);
    timerAttachInterrupt(timer, &onControlTimer, true);
    timerAlarmWrite(timer, loopPeriodUs, true);
    timerAlarmEnable(timer);
  }

  bool start(
      const Command* initialCommands,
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
      OpenLoopCriticalSection lock(stateMux);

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

    FirmwareLog::instance().printf("[SYSID] START expected=%u primed=%u rate=%u Hz\n",
      static_cast<unsigned>(newExpectedCommandCount),
      static_cast<unsigned>(initialCommandCount), static_cast<unsigned>(loopRateHz));
    return true;
  }

  size_t pushCommands(
      const Command* newCommands,
      size_t newCommandCount) {
    if (newCommands == nullptr) {
      return 0;
    }

    size_t acceptedCommandCount = 0;
    OpenLoopCriticalSection lock(stateMux);

    while (state == State::running &&
           acceptedCommandCount < newCommandCount &&
           pushCommand(newCommands[acceptedCommandCount])) {
      acceptedCommandCount++;
    }

    return acceptedCommandCount;
  }

  void abort() {
    size_t expected = 0, received = 0, consumed = 0;
    {
      OpenLoopCriticalSection lock(stateMux);
      expected = expectedCommandCount;
      received = receivedCommandCount;
      consumed = consumedCommandCount;
      runGeneration++;
      reset(State::idle);
    }

    stopOutput();
    FirmwareLog::instance().printf("[SYSID] ABORT motor-off expected=%u received=%u consumed=%u\n",
      static_cast<unsigned>(expected), static_cast<unsigned>(received), static_cast<unsigned>(consumed));
  }

  bool isComplete() {
    return hasState(State::complete);
  }

  bool isInvalid() {
    return hasState(State::invalid);
  }

  size_t getWritableCommandCount() {
    OpenLoopCriticalSection lock(stateMux);
    const size_t count =
      state == State::running ? writableCommandCount() : 0;

    return count;
  }

  size_t getReadableResultCount() {
    OpenLoopCriticalSection lock(stateMux);
    const bool hasReadableRun =
      state == State::running ||
      state == State::complete ||
      state == State::invalid;
    const size_t count = hasReadableRun ? queuedResultCount : 0;

    return count;
  }

  bool popResult(Sample& sample) {
    OpenLoopCriticalSection lock(stateMux);

    const bool hasReadableRun =
      state == State::running ||
      state == State::complete ||
      state == State::invalid;

    if (!hasReadableRun || queuedResultCount == 0) {
      return false;
    }

    sample = resultBuffer[resultReadIndex];
    resultReadIndex = (resultReadIndex + 1) % resultBufferCapacity;
    queuedResultCount--;

    return true;
  }

private:
  enum class State : uint8_t {
    idle,
    running,
    complete,
    invalid
  };

  struct TickPlan {
    uint32_t generation = 0;
    uint64_t elapsedSinceLastTickUs = 0;
    Command sampledCommand = Command{};
    Command commandToApply = Command{};
    bool shouldPrimeSensor = false;
    bool shouldStoreSample = false;
    bool shouldApplyCommand = false;
    bool shouldComplete = false;
    bool shouldInvalidate = false;
  };

  static constexpr uint32_t loopRateHz = LoopRateHz;
  static constexpr uint32_t loopPeriodUs = samplingPeriodUs;
  static constexpr uint8_t hardwareTimerIndex = 0;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
  portMUX_TYPE actuatorMux = portMUX_INITIALIZER_UNLOCKED;

  Command commandBuffer[commandBufferCapacity];
  Sample resultBuffer[resultBufferCapacity];

  size_t expectedCommandCount = 0;
  size_t receivedCommandCount = 0;
  size_t consumedCommandCount = 0;
  size_t commandReadIndex = 0;
  size_t commandWriteIndex = 0;
  size_t queuedCommandCount = 0;
  size_t resultReadIndex = 0;
  size_t resultWriteIndex = 0;
  size_t queuedResultCount = 0;
  uint64_t lastTickTimeUs = 0;
  uint32_t runGeneration = 0;
  Command lastAppliedCommand = Command{};
  bool hasAppliedCommand = false;
  State state = State::idle;

  static OpenLoopExperimentRunner*& activeRunnerSlot() {
    static OpenLoopExperimentRunner* activeRunner = nullptr;
    return activeRunner;
  }

  Derived& derived() {
    return static_cast<Derived&>(*this);
  }

  static void ARDUINO_ISR_ATTR onControlTimer() {
    OpenLoopExperimentRunner* activeRunner = activeRunnerSlot();

    if (activeRunner == nullptr ||
        activeRunner->timerSemaphore == nullptr) {
      return;
    }

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(
      activeRunner->timerSemaphore,
      &higherPriorityTaskWoken);

    if (higherPriorityTaskWoken) {
      portYIELD_FROM_ISR();
    }
  }

  static void runTask(void* context) {
    static_cast<OpenLoopExperimentRunner*>(context)->controlTask();
  }

  void controlTask() {
    while (true) {
      xSemaphoreTake(timerSemaphore, portMAX_DELAY);
      tick();
    }
  }

  void tick() {
    const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    const TickPlan plan = prepareTick(nowUs);

    if (plan.shouldInvalidate) {
      finishInvalid(plan.generation, "command queue underrun");
      return;
    }

    if (plan.shouldPrimeSensor) {
      derived().primeSensor(loopPeriodUs);
    }

    if (plan.shouldStoreSample) {
      const Sample sample = derived().readSample(
        static_cast<uint32_t>(nowUs),
        plan.sampledCommand,
        static_cast<uint32_t>(plan.elapsedSinceLastTickUs));

      if (!storeSample(plan.generation, sample)) {
        finishInvalid(plan.generation, "result queue overflow");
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

  TickPlan prepareTick(uint64_t nowUs) {
    TickPlan plan;
    OpenLoopCriticalSection lock(stateMux);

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

  void reset(State nextState) {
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
    lastAppliedCommand = Command{};
    hasAppliedCommand = false;
    state = nextState;
  }

  void finish(uint32_t generation, State nextState) {
    bool shouldStop = false;
    size_t consumed = 0;

    {
      OpenLoopCriticalSection lock(stateMux);

      if (isRunning(generation)) {
        consumed = consumedCommandCount;
        state = nextState;
        lastAppliedCommand = Command{};
        shouldStop = true;
      }
    }

    if (shouldStop) {
      stopOutput();
      FirmwareLog::instance().printf("[SYSID] COMPLETE motor-off samples=%u\n", static_cast<unsigned>(consumed));
    }
  }

  void finishInvalid(uint32_t generation, const char* reason) {
    bool shouldStop = false;
    size_t expected = 0, received = 0, consumed = 0, queued = 0;
    Command command{};

    {
      OpenLoopCriticalSection lock(stateMux);

      if (isRunning(generation)) {
        expected = expectedCommandCount;
        received = receivedCommandCount;
        consumed = consumedCommandCount;
        queued = queuedResultCount;
        command = lastAppliedCommand;
        state = State::invalid;
        lastAppliedCommand = Command{};
        shouldStop = true;
      }
    }

    if (shouldStop) {
      stopOutput();
      FirmwareLog::instance().printf("[SYSID] INVALID motor-off reason=%s expected=%u received=%u consumed=%u queued_results=%u\n",
        reason, static_cast<unsigned>(expected), static_cast<unsigned>(received),
        static_cast<unsigned>(consumed), static_cast<unsigned>(queued));
      size_t index = 0;
      for (const auto value : command) {
        FirmwareLog::instance().printf("[SYSID] last_command[%u]=%.3f\n", static_cast<unsigned>(index++), static_cast<double>(value));
      }
    }
  }

  bool hasState(State expectedState) {
    OpenLoopCriticalSection lock(stateMux);
    return state == expectedState;
  }

  bool isRunning(uint32_t generation) const {
    return state == State::running && runGeneration == generation;
  }

  size_t writableCommandCount() const {
    if (receivedCommandCount >= expectedCommandCount) {
      return 0;
    }

    const size_t expectedCommandRemainder =
      expectedCommandCount - receivedCommandCount;
    const size_t bufferRemainder =
      commandBufferCapacity - queuedCommandCount;

    return min(expectedCommandRemainder, bufferRemainder);
  }

  bool pushCommand(Command command) {
    if (writableCommandCount() == 0) {
      return false;
    }

    commandBuffer[commandWriteIndex] = command;
    commandWriteIndex = (commandWriteIndex + 1) % commandBufferCapacity;
    queuedCommandCount++;
    receivedCommandCount++;

    return true;
  }

  bool popCommand(Command& command) {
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

  bool pushResult(const Sample& sample) {
    if (queuedResultCount >= resultBufferCapacity) {
      return false;
    }

    resultBuffer[resultWriteIndex] = sample;
    resultWriteIndex = (resultWriteIndex + 1) % resultBufferCapacity;
    queuedResultCount++;

    return true;
  }

  bool storeSample(uint32_t generation, const Sample& sample) {
    OpenLoopCriticalSection lock(stateMux);
    const bool stored = isRunning(generation) && pushResult(sample);

    return stored;
  }

  void applyCommand(uint32_t generation, Command command) {
    OpenLoopCriticalSection actuatorLock(actuatorMux);
    bool shouldApply = false;

    {
      OpenLoopCriticalSection lock(stateMux);

      if (isRunning(generation)) {
        lastAppliedCommand = command;
        shouldApply = true;
      }
    }

    if (shouldApply) {
      derived().applyCommand(command);
    }
  }

  void stopOutput() {
    OpenLoopCriticalSection actuatorLock(actuatorMux);
    derived().stopActuator();
  }
};

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr size_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::commandBufferCapacity;

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr size_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::resultBufferCapacity;

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr uint32_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::timerBaseClockHz;

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr uint32_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::loopRateHz;

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr uint32_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::loopPeriodUs;

template <
  typename Derived,
  typename CommandT,
  typename SampleT,
  uint32_t LoopRateHz,
  size_t CommandBufferCapacity,
  size_t ResultBufferCapacity>
constexpr uint8_t OpenLoopExperimentRunner<
  Derived,
  CommandT,
  SampleT,
  LoopRateHz,
  CommandBufferCapacity,
  ResultBufferCapacity>::hardwareTimerIndex;
