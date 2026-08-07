#pragma once

#include <Arduino.h>

class Motor final {
public:
  bool begin();
  void setInput(float input);
  void stop();

private:
  static constexpr int pwmPin = 12;
  static constexpr uint32_t frequency = 5000;
  static constexpr uint8_t resolution = 8;
  static constexpr float minimumInput = 0.0f;
  static constexpr float maximumInput = 255.0f;
};
