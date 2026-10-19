#pragma once

class AeropendulumNotchFilter final {
public:
  void reset(float initialValue);
  float update(float input);

private:
  static constexpr float b0 = 0.990852797f;
  static constexpr float b1 = -1.29488727f;
  static constexpr float b2 = 0.990852797f;
  static constexpr float a1 = -1.29488727f;
  static constexpr float a2 = 0.981705593f;

  float x1 = 0.0f;
  float x2 = 0.0f;
  float y1 = 0.0f;
  float y2 = 0.0f;
};
