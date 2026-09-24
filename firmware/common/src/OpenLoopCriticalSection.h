#pragma once

#include <Arduino.h>

class OpenLoopCriticalSection final {
public:
  explicit OpenLoopCriticalSection(portMUX_TYPE& newMux)
    : mux(&newMux) {
    portENTER_CRITICAL(mux);
  }

  ~OpenLoopCriticalSection() {
    portEXIT_CRITICAL(mux);
  }

  OpenLoopCriticalSection(const OpenLoopCriticalSection&) = delete;
  OpenLoopCriticalSection& operator=(const OpenLoopCriticalSection&) = delete;

private:
  portMUX_TYPE* const mux;
};
