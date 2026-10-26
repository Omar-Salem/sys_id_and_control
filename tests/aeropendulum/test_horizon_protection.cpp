#include "HorizonProtectedActuator.h"

#include <cassert>
#include <cstdio>
#include <limits>

class TestActuator final : public Actuator {
public:
  void setInput(float input) override { currentInput = input; }
  void stop() override { currentInput = 1000.0f; }
  float appliedInput() const override { return currentInput; }

private:
  float currentInput = 1000.0f;
};

int main() {
  TestActuator motor;
  HorizonProtectedActuator protection(motor, 0.001f);

  // Power requires a valid reference outside the horizon deadband.
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1000.0f);
  protection.observePitch(0.0005f);
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1000.0f);
  protection.observePitch(1.6f);
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1133.0f);

  // The existing deadband and sign-crossing policy are preserved.
  protection.observePitch(-0.0005f);
  assert(motor.appliedInput() == 1133.0f);
  protection.observePitch(-0.01f);
  assert(motor.appliedInput() == 1000.0f);

  // Recovering pitch cannot restart a tripped run.
  protection.observePitch(1.6f);
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1000.0f);

  // Stopping resets the latch and requires a fresh reference.
  protection.stop();
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1000.0f);
  protection.observePitch(1.6f);
  protection.setInput(1133.0f);
  assert(motor.appliedInput() == 1133.0f);

  // Either sensor orientation is supported.
  protection.stop();
  protection.observePitch(-1.6f);
  protection.setInput(1133.0f);
  protection.observePitch(0.01f);
  assert(motor.appliedInput() == 1000.0f);

  // Invalid measurements fail closed before and after arming.
  const float invalid[] = {
    std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(),
    -std::numeric_limits<float>::infinity()
  };
  for (float pitch : invalid) {
    protection.stop();
    protection.observePitch(pitch);
    protection.observePitch(1.6f);
    protection.setInput(1133.0f);
    assert(motor.appliedInput() == 1000.0f);
    protection.stop();
    protection.observePitch(1.6f);
    protection.setInput(1133.0f);
    protection.observePitch(pitch);
    assert(motor.appliedInput() == 1000.0f);
  }

  std::puts("Horizon protection checks passed.");
}
