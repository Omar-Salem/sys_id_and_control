classdef StaticSosFilterCodeWriter < measurement_filtering.codegen.MeasurementFilterCodeWriter
    methods
        function supported = supports(~, filterDesign)
        supported = string(filterDesign.ImplementationKind) == "static-sos";
        end

        function write(obj, outputPath, filterDesign)
        sectionCount = size(filterDesign.SecondOrderSections, 1);
        obj.write_template( ...
            fullfile(outputPath, "GeneratedMeasurementFilter.h"), ...
            "GeneratedMeasurementFilter.h.template", ...
            "{{SECTION_COUNT}}", ...
            string(sectionCount));
        coefficientText = strjoin( ...
            obj.coefficient_lines(single(filterDesign.SecondOrderSections)), ...
            newline);
        obj.write_template( ...
            fullfile(outputPath, "GeneratedMeasurementFilter.cpp"), ...
            "GeneratedMeasurementFilter.cpp.template", ...
            "{{COEFFICIENTS}}", ...
            coefficientText);
        end
    end

    methods (Access = private)
        function write_template(obj, filePath, templateName, tokens, values)
        templatePath = fullfile( ...
            fileparts(mfilename("fullpath")), ...
            "templates", ...
            templateName);
        renderedText = string(fileread(templatePath));
        for tokenIndex = 1:numel(tokens)
            renderedText = replace( ...
                renderedText, tokens(tokenIndex), values(tokenIndex));
        end
        obj.write_text_file(filePath, renderedText);
        end

        function write_text_file(~, filePath, text)
        fileId = fopen(char(filePath), "w");
        if fileId < 0
            error("MeasurementFilterCodegen:CannotWriteFile", ...
            "Could not write generated filter: %s", filePath);
        end
        cleanup = onCleanup(@() fclose(fileId));
        fprintf(fileId, "%s", char(text));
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
