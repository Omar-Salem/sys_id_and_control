#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Ina226Sensor.h>
#include <ResultSampleCodec.h>
#include <WifiTcpServer.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

class ThrustStandCommandServer final {
public:
  bool begin(
      const WifiTcpServerConfig& serverConfig,
      uint32_t connectionTimeoutMs,
      Actuator& newActuator,
      Ina226Sensor& newElectricalSensor,
      uint16_t newInputLowerLimitUs,
      uint16_t newInputUpperLimitUs) {
    actuator = &newActuator;
    electricalSensor = &newElectricalSensor;
    inputLowerLimitUs = newInputLowerLimitUs;
    inputUpperLimitUs = newInputUpperLimitUs;
    samples = xQueueCreate(THRUST_STAND_CONTROL_LOOP_RATE_HZ, sizeof(Sample));
    if (samples == nullptr ||
        xTaskCreatePinnedToCore(sensorTask, "ElectricalSensor", 4096,
                                this, 12, nullptr, 1) != pdPASS) {
      return false;
    }
    tcpServer.begin(serverConfig, connectionTimeoutMs);
    return true;
  }

  void poll() {
    tcpServer.poll();
    if (!tcpServer.isConnected()) {
      disconnectClient();
      return;
    }
    if (!hasClient) {
      client = tcpServer.available();
      if (!client) return;
      hasClient = true;
      client.setNoDelay(true);
      actuator->stop();
    }
    portENTER_CRITICAL(&mux);
    const bool failed = fault;
    portEXIT_CRITICAL(&mux);
    if (!client.connected() || failed) {
      disconnectClient();
      return;
    }

    while (client.available() > 0) {
      const int nextByte = client.read();
      if (nextByte < 0) break;
      if (!handshakeComplete) {
        handshakeBytes[handshakeByteCount++] = static_cast<uint8_t>(nextByte);
        if (handshakeByteCount == sizeof(handshakeBytes) && !completeHandshake()) {
          disconnectClient();
          return;
        }
        continue;
      }
      commandBytes[receivedByteCount++] = static_cast<uint8_t>(nextByte);
      if (receivedByteCount == sizeof(commandBytes)) {
        receivedByteCount = 0;
        if (!applyCommand()) {
          disconnectClient();
          return;
        }
      }
    }
    Sample sample{};
    while (handshakeComplete && xQueueReceive(samples, &sample, 0) == pdTRUE) {
      if (!writeFrame(FrameType::telemetry, sample)) {
        disconnectClient();
        return;
      }
    }
    if (!client.connected()) disconnectClient();
  }

private:
  using Sample = ResultSample<uint16_t, 1, 2>;
  enum class FrameType : uint8_t { telemetry = 0, accepted = 1, rejected = 2 };
  static constexpr uint32_t periodUs = 1000000 / THRUST_STAND_CONTROL_LOOP_RATE_HZ;
  static_assert(1000000 % THRUST_STAND_CONTROL_LOOP_RATE_HZ == 0 && periodUs % 1000 == 0,
                "Sampling period must use whole RTOS milliseconds");
  static_assert(configTICK_RATE_HZ >= THRUST_STAND_CONTROL_LOOP_RATE_HZ,
                "FreeRTOS tick rate must support electrical sampling");
  WifiTcpServer tcpServer;
  WiFiClient client;
  Actuator* actuator = nullptr;
  Ina226Sensor* electricalSensor = nullptr;
  QueueHandle_t samples = nullptr;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  bool streaming = false;
  bool fault = false;
  uint16_t inputLowerLimitUs = 0;
  uint16_t inputUpperLimitUs = 0;
  uint8_t handshakeBytes[4] = {};
  size_t handshakeByteCount = 0;
  bool handshakeComplete = false;
  uint8_t commandBytes[sizeof(uint16_t)] = {};
  size_t receivedByteCount = 0;
  bool hasClient = false;

  static void sensorTask(void* context) {
    auto& self = *static_cast<ThrustStandCommandServer*>(context);
    TickType_t wake = xTaskGetTickCount();
    while (true) {
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(periodUs / 1000));
      const uint32_t timestampUs = micros();
      const float voltage = self.electricalSensor->readBusVoltageVolts();
      const float current = self.electricalSensor->readCurrentMilliamps();
      portENTER_CRITICAL(&self.mux);
      const Sample sample = {timestampUs,
        {static_cast<uint16_t>(self.actuator->appliedInput())}, {voltage, current}};
      if (!isfinite(voltage) || !isfinite(current) ||
          (self.streaming && xQueueSend(self.samples, &sample, 0) != pdTRUE)) {
        self.fault = true;
        self.actuator->stop();
      }
      portEXIT_CRITICAL(&self.mux);
    }
  }

  bool writeFrame(FrameType type, const Sample& sample) {
    // Fixed frame: type (0 sample, 1 accepted, 2 rejected), then shared sample codec.
    uint8_t buffer[1 + Sample::serializedSize];
    buffer[0] = static_cast<uint8_t>(type);
    ResultSampleCodec<Sample>::serializeResult(buffer + 1, sample);
    return client.write(buffer, sizeof(buffer)) == sizeof(buffer);
  }

  bool applyCommand() {
    const uint16_t command = static_cast<uint16_t>(commandBytes[0]) |
      (static_cast<uint16_t>(commandBytes[1]) << 8);
    portENTER_CRITICAL(&mux);
    const bool accepted = !fault && command >= inputLowerLimitUs && command <= inputUpperLimitUs;
    if (accepted) actuator->setInput(static_cast<float>(command));
    else actuator->stop();
    portEXIT_CRITICAL(&mux);
    return writeFrame(accepted ? FrameType::accepted : FrameType::rejected, Sample{});
  }

  bool completeHandshake() {
    const bool valid = handshakeBytes[0] == 'T' && handshakeBytes[1] == 'S' &&
      handshakeBytes[2] == 'C' && handshakeBytes[3] == '4';
    uint8_t response[] = {'T', 'S', valid ? uint8_t{'A'} : uint8_t{'E'}, '4',
      static_cast<uint8_t>(inputLowerLimitUs), static_cast<uint8_t>(inputLowerLimitUs >> 8),
      static_cast<uint8_t>(inputUpperLimitUs), static_cast<uint8_t>(inputUpperLimitUs >> 8),
      0, 0, 0, 0};
    OpenLoopBinary::encodeUint32(response, 8, THRUST_STAND_CONTROL_LOOP_RATE_HZ);
    if (client.write(response, sizeof(response)) != sizeof(response) || !valid) return false;
    handshakeComplete = true;
    portENTER_CRITICAL(&mux);
    xQueueReset(samples);
    streaming = true;
    portEXIT_CRITICAL(&mux);
    return true;
  }

  void disconnectClient() {
    if (!hasClient) return;
    portENTER_CRITICAL(&mux);
    streaming = false;
    actuator->stop();
    xQueueReset(samples);
    portEXIT_CRITICAL(&mux);
    if (hasClient) client.stop();
    hasClient = false;
    handshakeByteCount = 0;
    handshakeComplete = false;
    receivedByteCount = 0;
  }
};
