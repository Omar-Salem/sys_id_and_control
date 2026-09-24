classdef StaticSosFilterCodeWriter < measurement_filtering.codegen.MeasurementFilterCodeWriter
    methods
        function supported = supports(~, filterDesign)
        supported = string(filterDesign.ImplementationKind) == "static-sos";
        end

        function write(obj, outputPath, filterDesign)
        obj.write_text_file( ...
            fullfile(outputPath, "GeneratedMeasurementFilter.h"), ...
            obj.header_lines(filterDesign));
        obj.write_text_file( ...
            fullfile(outputPath, "GeneratedMeasurementFilter.cpp"), ...
            obj.source_lines(filterDesign));
        end
    end

    methods (Access = private)
        function write_text_file(~, filePath, lines)
        fileId = fopen(char(filePath), "w");
        if fileId < 0
            error("MeasurementFilterCodegen:CannotWriteFile", ...
                "Could not write generated filter: %s", filePath);
        end
        cleanup = onCleanup(@() fclose(fileId));
        for lineIndex = 1:numel(lines)
            fprintf(fileId, "%s\n", char(lines(lineIndex)));
        end
        end

        function lines = header_lines(~, filterDesign)
        sectionCount = size(filterDesign.SecondOrderSections, 1);
        lines = [
            "#pragma once"
            ""
            "#include <stddef.h>"
            ""
            "class GeneratedMeasurementFilter final {"
            "public:"
            "  void reset();"
            "  float update(float input);"
            ""
            "private:"
            "  static constexpr size_t sectionCount = " + sectionCount + ";"
            "  float state1[sectionCount > 0 ? sectionCount : 1] = {};"
            "  float state2[sectionCount > 0 ? sectionCount : 1] = {};"
            "};"
            ];
        end

        function lines = source_lines(obj, filterDesign)
        sections = single(filterDesign.SecondOrderSections);
        lines = [
            "#include ""GeneratedMeasurementFilter.h"""
            ""
            "namespace {"
            "struct Section { float b0; float b1; float b2; float a1; float a2; };"
            "constexpr Section sections[] = {"
            obj.coefficient_lines(sections)
            "};"
            "}"
            ""
            "void GeneratedMeasurementFilter::reset() {"
            "  for (size_t index = 0; index < sectionCount; ++index) {"
            "    state1[index] = 0.0f;"
            "    state2[index] = 0.0f;"
            "  }"
            "}"
            ""
            "float GeneratedMeasurementFilter::update(float input) {"
            "  for (size_t index = 0; index < sectionCount; ++index) {"
            "    const Section& section = sections[index];"
            "    const float output = section.b0 * input + state1[index];"
            "    state1[index] = section.b1 * input - section.a1 * output + state2[index];"
            "    state2[index] = section.b2 * input - section.a2 * output;"
            "    input = output;"
            "  }"
            "  return input;"
            "}"
            ];
        end

        function lines = coefficient_lines(obj, sections)
        if isempty(sections)
            lines = "  {1.0f, 0.0f, 0.0f, 0.0f, 0.0f}";
            return
        end
        lines = strings(size(sections, 1), 1);
        for sectionIndex = 1:size(sections, 1)
            coefficient = sections(sectionIndex, :);
            lines(sectionIndex) = sprintf( ...
                "  {%#.9gf, %#.9gf, %#.9gf, %#.9gf, %#.9gf}%s", ...
                coefficient(1), coefficient(2), coefficient(3), ...
                coefficient(4), coefficient(5), ...
                obj.comma_suffix(sectionIndex, size(sections, 1)));
        end
        end

        function suffix = comma_suffix(~, index, count)
        if index < count
            suffix = ",";
        else
            suffix = "";
        end
        end
    end
end
