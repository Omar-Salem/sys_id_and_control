#include "FirmwareLog.h"
#include <cstdarg>
#include <esp_system.h>
#include <freertos/task.h>

FirmwareLog& FirmwareLog::instance() {
  static FirmwareLog log;
  return log;
}

void FirmwareLog::begin(uint16_t acquisitionPort) {
  port = acquisitionPort + 1;
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    FirmwareLog::instance().printf(
      "[SYSID] Wi-Fi disconnected uptime_ms=%lu reason=%u\n",
      static_cast<unsigned long>(millis()),
      static_cast<unsigned>(info.wifi_sta_disconnected.reason));
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  if (messages == nullptr) {
    Serial.println("[SYSID] Wi-Fi log queue allocation failed");
    return;
  }
  if (xTaskCreate(task, "firmware-log", 4096, this, 1, nullptr) != pdPASS) {
    Serial.println("[SYSID] Wi-Fi log task creation failed");
  }
}

void FirmwareLog::printf(const char* format, ...) {
  Message message{};
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(message.text, sizeof(message.text), format, arguments);
  va_end(arguments);
  Serial.print(message.text);
  if (messages != nullptr) {
    // Diagnostics must never hold up acquisition. Oldest queued events survive.
    xQueueSend(messages, &message, 0);
  }
}

void FirmwareLog::task(void* context) {
  static_cast<FirmwareLog*>(context)->serve();
}

void FirmwareLog::serve() {
  WiFiServer server(port);
  WiFiClient client;
  bool listening = false;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      client.stop();
      if (listening) server.stop();
      listening = false;
    } else {
      if (!listening) {
        server.begin();
        listening = true;
      }
      if (!client.connected()) {
        client = server.available();
        if (client) {
          const auto reason = esp_reset_reason();
          client.printf("[SYSID] log connected reset_reason=%d brownout=%d panic=%d interrupt_wdt=%d task_wdt=%d other_wdt=%d uptime_ms=%lu\n",
            static_cast<int>(reason), reason == ESP_RST_BROWNOUT, reason == ESP_RST_PANIC,
            reason == ESP_RST_INT_WDT, reason == ESP_RST_TASK_WDT, reason == ESP_RST_WDT,
            static_cast<unsigned long>(millis()));
        }
      }
      Message message{};
      if (client.connected() && xQueuePeek(messages, &message, 0) == pdTRUE) {
        const size_t length = strlen(message.text);
        if (client.write(reinterpret_cast<const uint8_t*>(message.text), length) == length) {
          xQueueReceive(messages, &message, 0);
        } else {
          client.stop();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
