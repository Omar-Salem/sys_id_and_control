#pragma once

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "Actuator.h"
#include "Bmi160AngleSensor.h"
#include "ResultSample.h"

#ifndef AEROPENDULUM_CONTROL_LOOP_RATE_HZ
#error "AEROPENDULUM_CONTROL_LOOP_RATE_HZ must be set from the active plant config."
#endif

class ExperimentRunner final {
public:
  using Command = ResultSample::ActuatorCommand;
  using Sample = ResultSample;

  static constexpr size_t commandBufferCapacity = 1024;
  static constexpr size_t resultBufferCapacity = 512;

  ExperimentRunner(Actuator& actuator, Bmi160AngleSensor& angleSensor);

  void begin();
  bool start(
    const Command* initialCommands,
    size_t initialCommandCount,
    size_t expectedCommandCount);
  size_t pushCommands(const Command* newCommands, size_t newCommandCount);
  void abort();
  bool isComplete();
  bool isInvalid();
  size_t getWritableCommandCount();
  size_t getReadableResultCount();
  bool popResult(Sample& sample);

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
    Command sampledCommand = 0;
    Command commandToApply = 0;
    bool shouldPrimeSensor = false;
    bool shouldStoreSample = false;
    bool shouldApplyCommand = false;
    bool shouldComplete = false;
    bool shouldInvalidate = false;
  };

  static constexpr uint32_t timerBaseClockHz = 1000000;
  static constexpr uint32_t loopRateHz = AEROPENDULUM_CONTROL_LOOP_RATE_HZ;
  static constexpr uint32_t loopPeriodUs = timerBaseClockHz / loopRateHz;
  static constexpr uint32_t droppedTickThresholdUs = (loopPeriodUs * 3) / 2;
  static constexpr uint8_t hardwareTimerIndex = 0;

  Actuator& actuator;
  Bmi160AngleSensor& angleSensor;

  hw_timer_t* timer = nullptr;
  SemaphoreHandle_t timerSemaphore = nullptr;
  portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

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
  Command lastAppliedCommand = 0;
  bool hasAppliedCommand = false;
  State state = State::idle;

  static void ARDUINO_ISR_ATTR onControlTimer();
  static void runTask(void* context);

  void controlTask();
  void tick();
  TickPlan prepareTick(uint64_t nowUs);
  void reset(State nextState);
  void finish(uint32_t generation, State nextState);
  bool hasState(State expectedState);
  bool isRunning(uint32_t generation) const;
  size_t writableCommandCount() const;
  bool pushCommand(Command command);
  bool popCommand(Command& command);
  bool pushResult(const Sample& sample);
  bool storeSample(uint32_t generation, const Sample& sample);
  void applyCommand(uint32_t generation, Command command);
};
