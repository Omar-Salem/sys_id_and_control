#pragma once

#include <Arduino.h>

#include <array>

template <typename InputType, size_t InputCount, size_t OutputCount>
struct ResultSample {
  using Input = std::array<InputType, InputCount>;
  using Output = std::array<float, OutputCount>;

  static constexpr uint32_t schemaId = 0x53594436;
  static constexpr size_t serializedSize =
    sizeof(uint32_t) + InputCount * sizeof(InputType) +
    OutputCount * sizeof(float);

  uint32_t timestampUs;
  Input inputs;
  Output outputs;
};
