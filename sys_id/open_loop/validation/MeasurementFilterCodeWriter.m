classdef MeasurementFilterCodeWriter
    methods (Static)
        function headerPath = write(outputFolder, sos, sampleRateHz)
        arguments
            outputFolder (1, 1) string
            sos (:, 6) double {mustBeReal, mustBeFinite, mustBeNonempty}
            sampleRateHz (1, 1) double {mustBeReal, mustBePositive, mustBeFinite}
        end
        coefficients = single(sos);
        if any(~isfinite(coefficients), 'all') || any(coefficients(:, 4) ~= 1)
            error('MeasurementFilter:InvalidCoefficients', ...
                'SOS coefficients must be finite single values with a0 equal to one.');
        end
        for index = 1:size(coefficients, 1)
            if any(abs(roots(double(coefficients(index, 4:6)))) >= 1)
                error('MeasurementFilter:UnstableCoefficients', ...
                    'Every quantized SOS section must have poles inside the unit circle.');
            end
        end
        numerator = coefficients(:, 1) + coefficients(:, 2) + coefficients(:, 3);
        denominator = single(1) + coefficients(:, 5) + coefficients(:, 6);
        dcGain = prod(double(numerator) ./ double(denominator));
        if ~isfinite(dcGain) || abs(dcGain - 1) > 1e-4
            error('MeasurementFilter:NonUnityDcGain', ...
                'The quantized SOS cascade must preserve a constant angle with unity DC gain.');
        end

        rows = strings(size(coefficients, 1), 1);
        for index = 1:numel(rows)
            values = coefficients(index, [1 2 3 5 6]);
            rows(index) = "      { " + strjoin(compose('%.9ef', values), ', ') + " }";
        end
        source = [ ...
            "#pragma once"
            ""
            "class GeneratedMeasurementFilter final {"
            "public:"
            "  static constexpr double SampleRateHz = " + ...
                string(sprintf('%.17g', sampleRateHz)) + ";"
            ""
            "  void reset(float initialValue) {"
            "    const Section* sections = coefficients();"
            "    for (unsigned index = 0; index < sectionCount; ++index) {"
            "      const Section& section = sections[index];"
            "      const float gain = (section.b0 + section.b1 + section.b2) /"
            "        (1.0f + section.a1 + section.a2);"
            "      const float output = gain * initialValue;"
            "      states[index].z1 = output - section.b0 * initialValue;"
            "      states[index].z2 = section.b2 * initialValue - section.a2 * output;"
            "      initialValue = output;"
            "    }"
            "  }"
            ""
            "  float update(float input) {"
            "    const Section* sections = coefficients();"
            "    for (unsigned index = 0; index < sectionCount; ++index) {"
            "      const Section& section = sections[index];"
            "      State& state = states[index];"
            "      const float output = section.b0 * input + state.z1;"
            "      state.z1 = section.b1 * input - section.a1 * output + state.z2;"
            "      state.z2 = section.b2 * input - section.a2 * output;"
            "      input = output;"
            "    }"
            "    return input;"
            "  }"
            ""
            "private:"
            "  struct Section { float b0, b1, b2, a1, a2; };"
            "  struct State { float z1, z2; };"
            "  static constexpr unsigned sectionCount = " + string(numel(rows)) + ";"
            "  State states[sectionCount] = {};"
            ""
            "  static const Section* coefficients() {"
            "    static constexpr Section sections[sectionCount] = {"
            strjoin(rows, "," + newline)
            "    };"
            "    return sections;"
            "  }"
            "};"];
        if ~isfolder(outputFolder)
            mkdir(outputFolder);
        end
        headerPath = fullfile(outputFolder, 'GeneratedMeasurementFilter.h');
        fileId = fopen(headerPath, 'w');
        if fileId < 0
            error('MeasurementFilter:CannotWriteHeader', ...
                'Cannot write generated measurement-filter header to %s.', headerPath);
        end
        closeFile = onCleanup(@() fclose(fileId));
        fprintf(fileId, '%s\n', strjoin(source, newline));
        end
    end
end
