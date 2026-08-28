#pragma once

#include <Arduino.h>
#include <OpenLoopBinary.h>
#include <OpenLoopCommandServer.h>

#include <cstring>

#include "ExperimentRunner.h"
#include "ResultSample.h"

struct SelfBalancingResultCodec final {
  static constexpr uint32_t schemaId = ResultSample::schemaId;
  static constexpr size_t serializedResultSize = ResultSample::serializedSize;

  static size_t serializeResult(
      uint8_t* buffer,
      const ResultSample& sample) {
    size_t offset = 0;

    offset = OpenLoopBinary::encodeUint32(buffer, offset, sample.timestampUs);
    offset = OpenLoopBinary::encodeUint16(
      buffer,
      offset,
      static_cast<uint16_t>(sample.actuatorCommand.motorA));
    offset = OpenLoopBinary::encodeUint16(
      buffer,
      offset,
      static_cast<uint16_t>(sample.actuatorCommand.motorB));
    offset = encodeFloat(buffer, offset, sample.motorAVelocityRadPerSec);
    offset = encodeFloat(buffer, offset, sample.motorBVelocityRadPerSec);
    offset = encodeFloat(buffer, offset, sample.pitchRad);

    return offset;
  }

private:
  static size_t encodeFloat(uint8_t* buffer, size_t offset, float value) {
    uint32_t rawValue = 0;
    std::memcpy(&rawValue, &value, sizeof(rawValue));

    return OpenLoopBinary::encodeUint32(buffer, offset, rawValue);
  }
};

using WifiCommandServer =
  OpenLoopCommandServer<ExperimentRunner, SelfBalancingResultCodec>;
