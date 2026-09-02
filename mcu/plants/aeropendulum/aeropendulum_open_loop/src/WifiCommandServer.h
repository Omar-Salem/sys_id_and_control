#pragma once

#include <Arduino.h>
#include <OpenLoopBinary.h>
#include <OpenLoopCommandServer.h>

#include <cstring>

#include "ExperimentRunner.h"
#include "ResultSample.h"

struct AeropendulumResultCodec final {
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
      sample.actuatorCommand.escPulseWidthUs);

    uint32_t rawPitch = 0;
    std::memcpy(&rawPitch, &sample.output.rawPitchRad, sizeof(rawPitch));
    offset = OpenLoopBinary::encodeUint32(buffer, offset, rawPitch);

    uint32_t filteredPitch = 0;
    std::memcpy(
      &filteredPitch,
      &sample.output.filteredPitchRad,
      sizeof(filteredPitch));
    offset = OpenLoopBinary::encodeUint32(buffer, offset, filteredPitch);

    return offset;
  }
};

using WifiCommandServer =
  OpenLoopCommandServer<ExperimentRunner, AeropendulumResultCodec>;
