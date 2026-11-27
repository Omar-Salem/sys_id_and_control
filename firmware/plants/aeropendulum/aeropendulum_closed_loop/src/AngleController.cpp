#include "AngleController.h"
#include "freertos/task.h"
#include <cmath>

static_assert(1000000 % AEROPENDULUM_CONTROL_LOOP_RATE_HZ == 0, "Sensor period must be exact");
static_assert(GeneratedController::periodUs % (1000000 / AEROPENDULUM_CONTROL_LOOP_RATE_HZ) == 0,
  "Control period must be an integer number of filtered sensor samples");
static_assert(GeneratedController::periodUs % 1000 == 0, "Control period must use whole RTOS milliseconds");
static_assert(1000000 / AEROPENDULUM_CONTROL_LOOP_RATE_HZ % 1000 == 0,
  "Sensor period must use whole RTOS milliseconds");
static_assert(configTICK_RATE_HZ >= AEROPENDULUM_CONTROL_LOOP_RATE_HZ,
  "FreeRTOS tick rate must support sensor sampling");

AngleController::AngleController(Actuator& newActuator, Bmi160AngleSensor& newSensor,
                                 Ina226Sensor& newElectricalSensor)
  : actuator(newActuator), sensor(newSensor), electricalSensor(newElectricalSensor) {}

bool AngleController::begin() {
  actuator.stop();
  const float pitch = sensor.readPitchRad();
  if (!std::isfinite(pitch)) return false;
  filter.reset(pitch);
  samples = xQueueCreate(AEROPENDULUM_CONTROL_LOOP_RATE_HZ, sizeof(Sample));
  if (samples == nullptr) return false;
  if (xTaskCreatePinnedToCore(sensorTask, "AngleSensor", 4096, this, 12, nullptr, 1) != pdPASS)
    return false;
  return xTaskCreatePinnedToCore(controlTask, "AngleControl", 32768, this, 10, nullptr, 1) == pdPASS;
}

bool AngleController::validReference(float value) {
  return std::isfinite(value) && value >= 0 && value <= GeneratedController::maximumAngle;
}

bool AngleController::start(float value) {
  portENTER_CRITICAL(&mux);
  const bool accepted = GeneratedController::available() && validReference(value) &&
    baselineReady && !fault && !running && !computing &&
    micros() - lastMeasurementUs <= 2 * sensorPeriodUs &&
    fabsf(filteredPitch - baseline) <= 0.01745329252f;
  if (accepted) {
    xQueueReset(samples);
    reference = value;
    lastReferenceUs = micros();
    lastControlCompletedUs = lastReferenceUs;
    resetPending = true;
    running = true;
    ++epoch;
  }
  portEXIT_CRITICAL(&mux);
  return accepted;
}

bool AngleController::setReference(float value) {
  portENTER_CRITICAL(&mux);
  const bool accepted = running && !fault && validReference(value);
  if (accepted) {
    reference = value;
    lastReferenceUs = micros();
  } else {
    stopLocked(true);
  }
  portEXIT_CRITICAL(&mux);
  return accepted;
}

void AngleController::stopLocked(bool latchFault) {
  running = false;
  resetPending = false;
  fault = fault || latchFault;
  ++epoch;
  actuator.stop();
}

void AngleController::stop() {
  portENTER_CRITICAL(&mux);
  stopLocked(false);
  portEXIT_CRITICAL(&mux);
}

bool AngleController::readSample(Sample& sample) {
  if (xQueueReceive(samples, &sample, pdMS_TO_TICKS(100)) != pdTRUE) return false;
  portENTER_CRITICAL(&mux);
  const bool active = running && !fault;
  portEXIT_CRITICAL(&mux);
  return active;
}

void AngleController::sensorTask(void* context) {
  auto& self = *static_cast<AngleController*>(context);
  TickType_t wake = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(sensorPeriodUs / 1000));
    self.sample();
  }
}

void AngleController::controlTask(void* context) {
  auto& self = *static_cast<AngleController*>(context);
  TickType_t wake = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(GeneratedController::periodUs / 1000));
    self.update();
  }
}

void AngleController::sample() {
  // Exactly one sensor reading and one filter update; same filtered value feeds
  // baseline/protection, control snapshot and queued telemetry.
  const float measurement = filter.update(sensor.readPitchRad());
  const float voltage = electricalSensor.readBusVoltageVolts();
  const float current = electricalSensor.readCurrentMilliamps();
  const uint32_t now = micros();
  portENTER_CRITICAL(&mux);
  if (!std::isfinite(measurement) || !std::isfinite(voltage) || !std::isfinite(current) ||
      (running && (now - lastMeasurementUs > 2 * sensorPeriodUs ||
       now - lastReferenceUs > heartbeatTimeoutUs ||
       now - lastControlCompletedUs > 2 * GeneratedController::periodUs ||
       (computing && now - computationStartedUs > GeneratedController::periodUs)))) {
    stopLocked(true);
  }
  filteredPitch = measurement;
  lastMeasurementUs = now;
  if (!baselineReady && !fault && std::isfinite(measurement)) {
    if (baselineCount == 0) baselineMinimum = baselineMaximum = measurement;
    baselineMinimum = fminf(baselineMinimum, measurement);
    baselineMaximum = fmaxf(baselineMaximum, measurement);
    baselineSum += measurement;
    ++baselineCount;
    if (baselineMaximum - baselineMinimum > 0.00872664626f) {
      baselineCount = 0;
      baselineSum = 0;
    } else if (baselineCount >= baselineSamples) {
      baseline = baselineSum / baselineCount;
      baselineReady = true;
    }
  }
  if (running) {
    const float angle = GeneratedController::direction * (measurement - baseline);
    const Sample sample = {now, {static_cast<uint16_t>(actuator.appliedInput())},
                           {angle, voltage, current}};
    if (angle < -GeneratedController::maximumOvershoot ||
        angle > GeneratedController::maximumAngle + GeneratedController::maximumOvershoot ||
        xQueueSend(samples, &sample, 0) != pdTRUE) {
      stopLocked(true);
    }
  }
  portEXIT_CRITICAL(&mux);
}

void AngleController::update() {
  portENTER_CRITICAL(&mux);
  if (!running || fault) {
    portEXIT_CRITICAL(&mux);
    return;
  }
  const uint32_t version = epoch;
  const float target = reference;
  const float pitch = filteredPitch;
  const float hanging = baseline;
  const bool reset = resetPending;
  resetPending = false;
  computing = true;
  computationStartedUs = micros();
  portEXIT_CRITICAL(&mux);

  if (reset) controller.reset(hanging);
  const float command = controller.update(target, pitch);

  portENTER_CRITICAL(&mux);
  computing = false;
  if (running && version == epoch) {
    if (!std::isfinite(command) ||
        command < AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT ||
        command > AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT ||
        micros() - computationStartedUs > GeneratedController::periodUs ||
        micros() - lastMeasurementUs > 2 * sensorPeriodUs) {
      stopLocked(true);
    } else {
      actuator.setInput(command);
      lastControlCompletedUs = micros();
    }
  }
  portEXIT_CRITICAL(&mux);
}
