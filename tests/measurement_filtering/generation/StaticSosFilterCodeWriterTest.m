classdef StaticSosFilterCodeWriterTest < matlab.unittest.TestCase
    methods (Test)
        function rendersStaticSosTemplates(testCase)
        outputFolder = string(tempname);
        mkdir(outputFolder);
        cleanup = onCleanup(@() rmdir(outputFolder, "s"));
        filterDesign = struct( ...
            "ImplementationKind", "static-sos", ...
            "SecondOrderSections", [ ...
                1.0 0.5 0.25 -0.4 0.1
                1.0 -0.2 0.3 -0.6 0.2]);
        writer = measurement_filtering.codegen.StaticSosFilterCodeWriter();

        writer.write(outputFolder, filterDesign);

        headerText = string(fileread(fullfile( ...
            outputFolder, "GeneratedMeasurementFilter.h")));
        sourceText = string(fileread(fullfile( ...
            outputFolder, "GeneratedMeasurementFilter.cpp")));
        testCase.verifyTrue(contains(headerText, "sectionCount = 2;"));
        testCase.verifyTrue(contains(sourceText, "constexpr Section sections[]"));
        testCase.verifyTrue(contains(sourceText, "0.500000000f"));
        testCase.verifyFalse(contains(headerText, "{{SECTION_COUNT}}"));
        testCase.verifyFalse(contains(sourceText, "{{COEFFICIENTS}}"));
        end
    end
end
