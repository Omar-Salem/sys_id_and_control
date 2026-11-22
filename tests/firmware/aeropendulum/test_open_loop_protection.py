"""Compile the production open-loop protection against deterministic peripherals."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / 'firmware/plants/aeropendulum/aeropendulum_open_loop/src'


class OpenLoopProtectionTest(unittest.TestCase):
    def test_filtered_cutoff_aborts_and_latches_queued_commands(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / 'Fakes.h').write_text(r'''
#pragma once
#include <array>
#include <cstdint>
#include <cmath>
inline uint32_t fakeMicros=0;
inline uint32_t micros() {return fakeMicros;}
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
class OpenLoopCriticalSection {
public:
  explicit OpenLoopCriticalSection(portMUX_TYPE&) {}
};
#define AEROPENDULUM_CONTROL_LOOP_RATE_HZ 200
#define AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT 1000
#define AEROPENDULUM_MAXIMUM_ANGLE_RAD 1.5707963268f
class Actuator {
public:
  float input=1000;
  float appliedInput() { return input; }
  void setInput(float value) { input=value; }
  void stop() { input=1000; }
};
class Bmi160AngleSensor {
public:
  float pitch=1.6f;
  unsigned reads=0;
  uint32_t durationUs=0;
  float readPitchRad() { ++reads; fakeMicros+=durationUs; return pitch; }
};
inline float filtered=1.6f;
class MeasurementFilter {
public:
  void reset(float) {}
  float update(float) { return filtered; }
};
class FirmwareLog {
public:
  static FirmwareLog& instance() { static FirmwareLog log; return log; }
  template<class... Args> void printf(const char*, Args...) {}
};
template<class T, unsigned I, unsigned O> struct ResultSample {
  using Input=std::array<T,I>;
  uint32_t timestamp;
  Input input;
  std::array<float,O> output;
};
template<class Derived, class C, class S, unsigned Rate> class OpenLoopExperimentRunner {
public:
  using Command=C;
  using Sample=S;
  unsigned aborts=0;
  void begin() {}
  void abort() { ++aborts; static_cast<Derived*>(this)->stopActuator(); }
};
''')
            for header in ('Bmi160AngleSensor.h', 'Actuator.h',
                           'OpenLoopExperimentRunner.h', 'ResultSample.h',
                           'MeasurementFilter.h'):
                (path / header).write_text('#include "Fakes.h"\n')
            (path / 'test.cpp').write_text(r'''
#include "Fakes.h"
#include <cassert>
#include <limits>
#define private public
#include "ExperimentRunner.h"
#undef private
int main() {
  Actuator actuator;
  Bmi160AngleSensor sensor;
  ExperimentRunner runner(actuator,sensor);
  runner.begin();
  runner.applyCommand({1175});
  sensor.pitch=-2.0f; // Diagnostic angle alone must not trip protection.
  filtered=1.0f;
  auto reads=sensor.reads;
  auto sample=runner.readSample(0,{1175},5000);
  assert(sensor.reads==reads+1);
  assert(sample.output[0]==filtered && sample.output[1]==sensor.pitch);
  assert(actuator.input==1175 && runner.aborts==0);
  filtered=0.0f; // More than 90 degrees from the startup hanging reference.
  runner.readSample(5000,{1175},5000);
  assert(actuator.input==1000 && runner.aborts==1);
  runner.applyCommand({1200});
  assert(actuator.input==1000);
  runner.primeSensor(5000); // A new capture must not clear the latch.
  runner.applyCommand({1200});
  assert(actuator.input==1000);
  // Motor-off manual releases remain allowed.
  ExperimentRunner release(actuator,sensor);
  sensor.pitch=1.6f;
  filtered=1.6f;
  release.begin();
  filtered=-1.0f;
  release.readSample(0,{1000},5000);
  assert(release.aborts==0);
  release.applyCommand({1100});
  filtered=std::numeric_limits<float>::quiet_NaN();
  release.readSample(5000,{1100},5000);
  assert(release.aborts==1 && actuator.input==1000);
  // Timing diagnostics retain the read preceding the longest sample interval.
  ExperimentRunner timed(actuator,sensor);
  filtered=1.6f;
  timed.begin();
  timed.primeSensor(5000);
  sensor.durationUs=9000;
  timed.readSample(10000,{1000},5000);
  sensor.durationUs=300;
  timed.readSample(24000,{1000},14000);
  sensor.durationUs=200;
  timed.readSample(29000,{1000},5000);
  assert(timed.samplingTiming.samples==3);
  assert(timed.samplingTiming.maximumReadUs==9000);
  assert(timed.samplingTiming.maximumReadAtUs==10000);
  assert(timed.samplingTiming.maximumIntervalUs==14000);
  assert(timed.samplingTiming.maximumIntervalAtUs==24000);
  assert(timed.samplingTiming.precedingReadUs==9000);
  timed.primeSensor(5000);
  assert(timed.samplingTiming.samples==0);
  assert(timed.samplingTiming.maximumReadUs==0);
}
''')
            binary = path / 'test'
            subprocess.run(['c++', '-std=c++17', '-I', str(path), '-I', str(SOURCE),
                            '-include', str(path / 'Fakes.h'),
                            str(SOURCE / 'ExperimentRunner.cpp'), str(path / 'test.cpp'),
                            '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
