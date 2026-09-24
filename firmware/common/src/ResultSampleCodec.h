#pragma once

#include <Arduino.h>

#include <cstring>
#include <type_traits>

#include "OpenLoopBinary.h"
#include "ResultSample.h"

template <typename Sample>
struct ResultSampleCodec final {
  using InputType = typename Sample::Input::value_type;

  static constexpr uint32_t schemaId = Sample::schemaId;
  static constexpr size_t serializedResultSize = Sample::serializedSize;

  static_assert(sizeof(InputType) == sizeof(uint16_t),
    "ResultSample inputs must use a 16-bit wire type");
  static_assert(std::is_integral<InputType>::value,
    "ResultSample inputs must use an integer wire type");

  static size_t serializeResult(uint8_t* buffer, const Sample& sample) {
    size_t offset = OpenLoopBinary::encodeUint32(
      buffer,
      0,
      sample.timestampUs);

    for (const InputType input : sample.inputs) {
      offset = OpenLoopBinary::encodeUint16(
        buffer,
        offset,
        static_cast<uint16_t>(input));
    }

    for (const float output : sample.outputs) {
      uint32_t rawOutput = 0;
      std::memcpy(&rawOutput, &output, sizeof(rawOutput));
      offset = OpenLoopBinary::encodeUint32(buffer, offset, rawOutput);
    }

    return offset;
  }
};
