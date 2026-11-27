#include "ExperimentRunner.h"
#include <math.h>

#ifndef AEROPENDULUM_MAXIMUM_ANGLE_RAD
#error "Plant maximum angle must be configured."
#endif

ExperimentRunner::ExperimentRunner(
    Actuator& newActuator,
    Bmi160AngleSensor& newAngleSensor,
    Ina226Sensor& newElectricalSensor)
  : actuator(newActuator),
    angleSensor(newAngleSensor),
    electricalSensor(newElectricalSensor) {}

void ExperimentRunner::begin() {
  const float initialPitchRad = angleSensor.readPitchRad();
  measurementFilter.reset(initialPitchRad);
  hangingPitchRad = measurementFilter.update(initialPitchRad);
  Base::begin();
}

void ExperimentRunner::primeSensor(uint32_t) {
  {
    OpenLoopCriticalSection lock(timingMux);
    samplingTiming = SamplingTiming{};
  }
  const float initialPitchRad = angleSensor.readPitchRad();
  measurementFilter.reset(initialPitchRad);
}

ExperimentRunner::Sample ExperimentRunner::readSample(
    uint32_t timestampUs,
    Command,
    uint32_t elapsedSinceLastTickUs) {
  const uint32_t readStartUs = micros();
  const float rawPitchAngleRad = angleSensor.readPitchRad();
  const float busVoltageVolts = electricalSensor.readBusVoltageVolts();
  const float currentMilliamps = electricalSensor.readCurrentMilliamps();
  const uint32_t readDurationUs = micros() - readStartUs;
  {
    OpenLoopCriticalSection lock(timingMux);
    ++samplingTiming.samples;
    if (readDurationUs > samplingTiming.maximumReadUs) {
      samplingTiming.maximumReadUs = readDurationUs;
      samplingTiming.maximumReadAtUs = timestampUs;
    }
    if (elapsedSinceLastTickUs > samplingTiming.maximumIntervalUs) {
      samplingTiming.maximumIntervalUs = elapsedSinceLastTickUs;
      samplingTiming.maximumIntervalAtUs = timestampUs;
      samplingTiming.precedingReadUs = samplingTiming.lastReadUs;
    }
    samplingTiming.lastReadUs = readDurationUs;
  }
  const float filteredPitchAngleRad = measurementFilter.update(rawPitchAngleRad);
  const Sample sample = {
    timestampUs,
    { static_cast<uint16_t>(actuator.appliedInput()) },
    { filteredPitchAngleRad, rawPitchAngleRad, busVoltageVolts, currentMilliamps }
  };

  const float displacement = filteredPitchAngleRad - hangingPitchRad;
  const float excursion = fabsf(atan2f(sinf(displacement), cosf(displacement)));
  const bool powered = actuator.appliedInput() > AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT;
  if (protectionTripped || !isfinite(busVoltageVolts) || !isfinite(currentMilliamps) || (powered && (!isfinite(hangingPitchRad) || !isfinite(filteredPitchAngleRad) ||
      excursion >= AEROPENDULUM_MAXIMUM_ANGLE_RAD))) {
    protectionTripped = true;
    abort();
    FirmwareLog::instance().printf(
      "[aeropendulum] PROTECTION latched motor-off filtered_rad=%.6f baseline_rad=%.6f; reboot required\n",
      filteredPitchAngleRad, hangingPitchRad);
  }
  return sample;
}

void ExperimentRunner::applyCommand(Command command) {
  if (protectionTripped) {
    actuator.stop();
    return;
  }
  actuator.setInput(static_cast<float>(command[0]));
}

void ExperimentRunner::stopActuator() {
  actuator.stop();
  SamplingTiming timing;
  {
    OpenLoopCriticalSection lock(timingMux);
    timing = samplingTiming;
  }
  FirmwareLog::instance().printf(
    "[aeropendulum] sampling samples=%lu read_max_us=%lu read_max_at_us=%lu interval_max_us=%lu interval_max_at_us=%lu preceding_read_us=%lu\n",
    static_cast<unsigned long>(timing.samples),
    static_cast<unsigned long>(timing.maximumReadUs),
    static_cast<unsigned long>(timing.maximumReadAtUs),
    static_cast<unsigned long>(timing.maximumIntervalUs),
    static_cast<unsigned long>(timing.maximumIntervalAtUs),
    static_cast<unsigned long>(timing.precedingReadUs));
}
