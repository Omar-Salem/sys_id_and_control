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
      static_cast<uint16_t>(sample.actuatorCommand));

    uint32_t rawVelocity = 0;
    std::memcpy(&rawVelocity, &sample.velocityRadPerSec, sizeof(rawVelocity));
    offset = OpenLoopBinary::encodeUint32(buffer, offset, rawVelocity);
    offset = OpenLoopBinary::encodeUint64(
      buffer,
      offset,
      static_cast<uint64_t>(sample.encoderCount));

    return offset;
  }
};

using WifiCommandServer =
  OpenLoopCommandServer<ExperimentRunner, SelfBalancingResultCodec>;
