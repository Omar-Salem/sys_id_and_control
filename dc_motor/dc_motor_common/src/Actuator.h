#pragma once

class Actuator {
public:
  virtual ~Actuator() = default;

  virtual void setInput(float input) = 0;
  virtual void stop() = 0;
};
