#pragma once

#include <Arduino.h>
#include <Actuator.h>
#include <Ina226Sensor.h>
#include <WifiTcpServer.h>

class ThrustStandCommandServer final {
public:
  void begin(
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
    tcpServer.begin(serverConfig, connectionTimeoutMs);
  }

  void poll() {
    tcpServer.poll();
    if (!tcpServer.isConnected()) {
      disconnectClient();
      return;
    }

    if (!hasClient) {
      client = tcpServer.available();
      if (!client) {
        return;
      }

      hasClient = true;
      client.setNoDelay(true);
      actuator->stop();
      handshakeByteCount = 0;
      handshakeComplete = false;
      receivedByteCount = 0;
    }

    if (!client.connected()) {
      disconnectClient();
      return;
    }

    while (client.available() > 0) {
      const int nextByte = client.read();
      if (nextByte < 0) {
        break;
      }

      if (!handshakeComplete) {
        handshakeBytes[handshakeByteCount] = static_cast<uint8_t>(nextByte);
        handshakeByteCount++;
        if (handshakeByteCount == sizeof(handshakeBytes) &&
            !completeHandshake()) {
          disconnectClient();
          return;
        }
        continue;
      }

      commandBytes[receivedByteCount] = static_cast<uint8_t>(nextByte);
      receivedByteCount++;
      if (receivedByteCount == sizeof(commandBytes)) {
        receivedByteCount = 0;
        if (!applyCommand()) {
          disconnectClient();
          return;
        }
      }
    }

    if (!client.connected()) {
      disconnectClient();
    }
  }

private:
  WifiTcpServer tcpServer;
  WiFiClient client;
  Actuator* actuator = nullptr;
  Ina226Sensor* electricalSensor = nullptr;
  uint16_t inputLowerLimitUs = 0;
  uint16_t inputUpperLimitUs = 0;
  uint8_t handshakeBytes[4] = {};
  size_t handshakeByteCount = 0;
  bool handshakeComplete = false;
  uint8_t commandBytes[sizeof(uint16_t)] = {};
  size_t receivedByteCount = 0;
  bool hasClient = false;

  bool applyCommand() {
    const uint16_t pulseWidthUs = static_cast<uint16_t>(commandBytes[0]) |
      (static_cast<uint16_t>(commandBytes[1]) << 8);
    const bool commandIsValid = pulseWidthUs >= inputLowerLimitUs &&
      pulseWidthUs <= inputUpperLimitUs;
    const uint8_t acknowledgement = commandIsValid ? 1 : 0;

    if (commandIsValid) {
      actuator->setInput(static_cast<float>(pulseWidthUs));
    } else {
      actuator->stop();
    }

    // Both channels use the INA226's configured on-chip averaging.
    const float measurements[] = {
      electricalSensor->readCurrentMilliamps(),
      electricalSensor->readShuntVoltageMillivolts()};
    return client.write(&acknowledgement, sizeof(acknowledgement)) ==
        sizeof(acknowledgement) &&
      client.write(reinterpret_cast<const uint8_t*>(measurements),
                   sizeof(measurements)) == sizeof(measurements);
  }

  bool completeHandshake() {
    const bool handshakeIsValid =
      handshakeBytes[0] == 'T' &&
      handshakeBytes[1] == 'S' &&
      handshakeBytes[2] == 'C' &&
      handshakeBytes[3] == '3';
    const uint8_t response[] = {
      'T', 'S', handshakeIsValid ? static_cast<uint8_t>('A') :
                                   static_cast<uint8_t>('E'),
      '3',
      static_cast<uint8_t>(inputLowerLimitUs & 0xFF),
      static_cast<uint8_t>(inputLowerLimitUs >> 8),
      static_cast<uint8_t>(inputUpperLimitUs & 0xFF),
      static_cast<uint8_t>(inputUpperLimitUs >> 8)};

    if (client.write(response, sizeof(response)) != sizeof(response)) {
      return false;
    }

    if (handshakeIsValid) {
      handshakeComplete = true;
      return true;
    }

    return false;
  }

  void disconnectClient() {
    if (hasClient) {
      client.stop();
      actuator->stop();
    }

    hasClient = false;
    handshakeByteCount = 0;
    handshakeComplete = false;
    receivedByteCount = 0;
  }
};
