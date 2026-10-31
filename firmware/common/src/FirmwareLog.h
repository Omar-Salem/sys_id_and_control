#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// Producers only enqueue; a separate low-priority task owns the network socket.
class FirmwareLog final {
public:
  static FirmwareLog& instance();
  void begin(uint16_t acquisitionPort);
  void printf(const char* format, ...);

private:
  static constexpr size_t messageBytes = 320;
  static constexpr size_t messageCount = 32;
  struct Message { char text[messageBytes]; };
  QueueHandle_t messages = xQueueCreate(messageCount, sizeof(Message));
  uint16_t port = 0;
  static void task(void* context);
  void serve();
};
