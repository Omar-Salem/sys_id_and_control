"""Host integration checks for the production runtime using a deterministic RTOS fake.

Run: python3 -m unittest discover -s tests/firmware/aeropendulum -v
The generated controller is a test double; these checks do not qualify its C build.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / "firmware/plants/aeropendulum/aeropendulum_closed_loop/src"

PLATFORM = r'''
#pragma once
#include <cstdint>
#include <cstddef>
#include <deque>
#include <vector>
#include <string>
#include <cmath>
#include <cassert>
using TickType_t = uint32_t;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define configTICK_RATE_HZ 1000
#define pdPASS 1
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)
#define AEROPENDULUM_CONTROL_LOOP_RATE_HZ 200
#define AEROPENDULUM_ACTUATOR_1_INPUT_LOWER_LIMIT 1000
#define AEROPENDULUM_ACTUATOR_1_INPUT_UPPER_LIMIT 1200
inline uint32_t clockUs = 0;
inline uint32_t micros() { return clockUs; }
inline TickType_t xTaskGetTickCount() { return clockUs / 1000; }
struct EndTick {};
inline int delays = 0;
inline void vTaskDelayUntil(TickType_t*, uint32_t) { if (delays++ > 0) throw EndTick{}; }
struct Task { void (*entry)(void*); void* context; std::string name; };
inline std::vector<Task> tasks;
inline int xTaskCreatePinnedToCore(void (*entry)(void*), const char* name,
  unsigned, void* context, unsigned, void*, int) {
  tasks.push_back({entry,context,name}); return pdPASS;
}
inline void tick(const std::string& name) {
  for (auto task : tasks) if (task.name == name) {
    delays = 0;
    try { task.entry(task.context); } catch (const EndTick&) {}
    return;
  }
  assert(false);
}
struct Queue { size_t capacity; std::deque<float> values; };
using QueueHandle_t = Queue*;
inline QueueHandle_t xQueueCreate(size_t size, size_t) { return new Queue{size,{}}; }
inline void xQueueReset(QueueHandle_t q) { q->values.clear(); }
inline int xQueueSend(QueueHandle_t q,const float* value,unsigned) {
  if (q->values.size() == q->capacity) return 0;
  q->values.push_back(*value); return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q,float* value,unsigned) {
  if (q->values.empty()) return 0;
  *value=q->values.front();q->values.pop_front();return pdTRUE;
}
class Bmi160AngleSensor {
public:
  float pitch = 0;
  unsigned reads = 0;
  float readPitchRad() { ++reads; return pitch; }
};
class MeasurementFilter {
public:
  void reset(float) {}
  float update(float value) { return value + .2f; }
};
inline double testCommand = 1125;
inline double seenPitch = 0;
inline double seenBaseline = 0;
inline uint32_t testComputeUs = 0;
inline void aeropendulum_controller_reset(double baseline) { seenBaseline = baseline; }
inline double aeropendulum_controller_update(double, double pitch) {
  seenPitch = pitch; clockUs += testComputeUs; return testCommand;
}
'''
CONFIG = r'''
#pragma once
#define AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED 1
#define AEROPENDULUM_GENERATED_DIRECTION -1.0
#define AEROPENDULUM_GENERATED_MAXIMUM_ANGLE_RAD 1.5707963267948966
#define AEROPENDULUM_GENERATED_MAXIMUM_OVERSHOOT_RAD 0.08726646259971647
#define AEROPENDULUM_GENERATED_CONTROL_PERIOD_US 20000
#define AEROPENDULUM_GENERATED_SENSOR_PERIOD_US 5000
#define AEROPENDULUM_GENERATED_LOWER_US 1000
#define AEROPENDULUM_GENERATED_UPPER_US 1200
#define AEROPENDULUM_GENERATED_DEADZONE_US 1100
'''
CASES = r'''
#include "AngleController.h"
#include <limits>
#include <iostream>
class Esc final : public Actuator {
public:
  float pulse=1000;
  void setInput(float value) override { pulse=value; }
  void stop() override { pulse=1000; }
  float appliedInput() const override { return pulse; }
};
struct Rig {
  Esc esc;
  Bmi160AngleSensor sensor;
  AngleController controller{esc,sensor};
  Rig() {
    tasks.clear(); clockUs=0; testCommand=1125; testComputeUs=0;
    assert(controller.begin());
    assert(!controller.start(.5f)); // baseline not yet measured
    for (unsigned i=0;i<200;++i) sample();
  }
  void sample() { clockUs+=5000; tick("AngleSensor"); }
  void control() { tick("AngleControl"); }
  void start() { assert(controller.start(.5f)); control(); assert(esc.pulse==1125); }
};
int main() {
  { Rig rig; rig.start();
    assert(std::fabs(seenBaseline-.2)<1e-6);
    rig.sensor.pitch=-.1f;
    unsigned before=rig.sensor.reads;
    rig.sample(); rig.control();
    float angle=0; assert(rig.controller.readAngle(angle));
    assert(std::fabs(angle-.1)<1e-6);
    assert(std::fabs(seenPitch-.1)<1e-6);
    assert(rig.sensor.reads==before+1); // filter/control/protection share a read
    assert(rig.esc.pulse==1125); // no second deadzone offset
    rig.controller.stop(); assert(rig.esc.pulse==1000);
    assert(!rig.controller.start(.5f)); // arm is away from baseline
  }
  { Rig rig; rig.start();
    assert(!rig.controller.setReference(std::numeric_limits<float>::quiet_NaN()));
    assert(rig.esc.pulse==1000); assert(!rig.controller.start(.5f));
  }
  { Rig rig; rig.start();
    assert(!rig.controller.setReference(1.6f)); assert(rig.esc.pulse==1000);
  }
  { Rig rig; rig.start(); rig.sensor.pitch=-1.7f; rig.sample();
    assert(rig.esc.pulse==1000); assert(!rig.controller.start(.5f));
  }
  { Rig rig; rig.start();
    for (int i=0;i<401;++i) {
      rig.sample(); if (i%4==0) rig.control();
      float angle; rig.controller.readAngle(angle);
    }
    assert(rig.esc.pulse==1000); // heartbeat expiration
  }
  { Rig rig; rig.start(); clockUs+=15000; rig.control();
    assert(rig.esc.pulse==1000); // stale filtered sample
  }
  { Rig rig; rig.start();
    for (int i=0;i<10;++i) rig.sample();
    assert(rig.esc.pulse==1000); // control task stalled before entering update
  }
  { Rig rig; rig.start(); testComputeUs=30000; rig.control();
    assert(rig.esc.pulse==1000); // generated update missed deadline
  }
  { Rig rig; rig.start(); testCommand=1201; rig.control();
    assert(rig.esc.pulse==1000); // output bounds
  }
  { Rig rig; rig.start(); testCommand=std::numeric_limits<double>::quiet_NaN(); rig.control();
    assert(rig.esc.pulse==1000);
  }
  { Rig rig; rig.start();
    for (int i=0;i<201;++i) { rig.sample(); if (i%4==0) rig.control(); }
    assert(rig.esc.pulse==1000); // telemetry backpressure must not drop samples
  }
  { Rig rig; rig.start(); rig.controller.stop();
    assert(rig.esc.pulse==1000); assert(rig.controller.start(0));
  }
  std::cout << "12 runtime scenarios passed\n";
}
'''


class ClosedLoopRuntimeTest(unittest.TestCase):
    def run_runtime(self, configuration, cases):
        with tempfile.TemporaryDirectory() as directory:
            temporary = Path(directory)
            (temporary / "TestPlatform.h").write_text(PLATFORM)
            headers = ["Arduino.h", "Bmi160AngleSensor.h", "MeasurementFilter.h",
                       "freertos/FreeRTOS.h", "freertos/queue.h", "freertos/task.h",
                       "generated_controller/aeropendulum_controller.h"]
            for name in headers:
                header = temporary / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "TestPlatform.h"\n')
            (temporary / "generated_controller/aeropendulum_runtime_config.h").write_text(configuration)
            (temporary / "runtime_test.cpp").write_text(cases)
            # Isolate the production translation unit from locally generated
            # project artifacts so each test controls its generated backend.
            for name in ("AngleController.cpp", "AngleController.h", "GeneratedController.h"):
                (temporary / name).write_text((SOURCE / name).read_text())
            executable = temporary / "runtime_test"
            subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            f"-I{temporary}", f"-I{SOURCE}",
                            f"-I{ROOT / 'firmware/actuators/esc/src'}",
                            str(temporary / "AngleController.cpp"),
                            str(temporary / "runtime_test.cpp"), "-o", str(executable)], check=True)
            result = subprocess.run([str(executable)], capture_output=True, text=True, check=True)
            return result.stdout

    def test_runtime_faults_and_filtered_measurement_contract(self):
        self.assertIn("12 runtime scenarios passed", self.run_runtime(CONFIG, CASES))

    def test_verification_controller_cannot_energize_esc(self):
        configuration = CONFIG.replace("DEPLOYMENT_QUALIFIED 1", "DEPLOYMENT_QUALIFIED 0")
        cases = CASES.split("int main()")[0] + r'''
int main() {
  Rig rig;
  assert(!rig.controller.start(.5f));
  assert(rig.esc.pulse==1000);
  std::cout << "Unqualified controller rejected\n";
}
'''
        self.assertIn("Unqualified controller rejected", self.run_runtime(configuration, cases))


if __name__ == "__main__":
    unittest.main()
