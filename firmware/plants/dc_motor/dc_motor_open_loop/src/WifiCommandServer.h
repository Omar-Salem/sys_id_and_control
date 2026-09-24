#pragma once

#include <Arduino.h>
#include <OpenLoopBinary.h>
#include <OpenLoopCommandServer.h>

#include <cstring>

#include "ExperimentRunner.h"
#include "ResultSample.h"

struct DcMotorResultCodec final {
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
      static_cast<uint16_t>(sample.actuatorCommand.pwm));

    uint32_t filteredVelocity = 0;
    std::memcpy(
      &filteredVelocity,
      &sample.output.filteredVelocityRadPerSec,
      sizeof(filteredVelocity));
    offset = OpenLoopBinary::encodeUint32(buffer, offset, filteredVelocity);

    uint32_t rawVelocityEstimate = 0;
    std::memcpy(
      &rawVelocityEstimate,
      &sample.output.rawVelocityEstimateRadPerSec,
      sizeof(rawVelocityEstimate));
    offset = OpenLoopBinary::encodeUint32(
      buffer,
      offset,
      rawVelocityEstimate);

    return offset;
  }
};

using WifiCommandServer =
  OpenLoopCommandServer<ExperimentRunner, DcMotorResultCodec>;
