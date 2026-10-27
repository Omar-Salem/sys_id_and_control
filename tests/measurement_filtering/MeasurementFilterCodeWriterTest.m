classdef MeasurementFilterCodeWriterTest < matlab.unittest.TestCase
    properties (TestParameter)
        plant = struct('Aeropendulum', "aeropendulum", 'DcMotor', "dc_motor")
    end

    methods (TestMethodSetup)
        function prepareEnvironment(~)
        setup_sys_id_paths;
        end
    end

    methods (Test)
        function compiledFilterMatchesCausalSinglePrecisionMatlab(testCase, plant)
        folder = testCase.temporary_folder(plant);
        % Different section DC gains exercise initialization through the cascade.
        sos = [.125 .25 .125 1 -.5 .5; .5 1 .5 1 0 0];
        measurement_filtering.MeasurementFilterCodeWriter.write( ...
            fullfile(folder, 'generated_measurement_filter'), sos, 300);
        executable = testCase.compile_replay(folder, 300, plant);
        time = (0:1499).' / 300;
        input = single(1.6 - .4*(time >= 1) + .02*sin(2*pi*45*time));
        actual = testCase.replay(executable, folder, input, single(1.6));
        expected = MeasurementFilterCodeWriterTest.matlab_filter(sos, input, single(1.6));

        testCase.verifyEqual(actual, double(expected), 'AbsTol', 2e-6);
        constant = single(1.6) * ones(1000, 1, 'single');
        actual = testCase.replay(executable, folder, constant, single(1.6));
        testCase.verifyEqual(actual, double(constant), 'AbsTol', 2e-6);
        actual = testCase.replay(executable, folder, zeros(1000, 1, 'single'), single(0));
        testCase.verifyEqual(actual, zeros(1000, 1));
        end

        function compiledFirMatchesCausalSinglePrecisionMatlab(testCase, plant)
        folder = testCase.temporary_folder(plant);
        sos = tf2sos(fir1(7, 25/150), 1);
        for index = 1:size(sos, 1)
            sos(index, 1:3) = sos(index, 1:3)*sum(sos(index, 4:6))/sum(sos(index, 1:3));
        end
        measurement_filtering.MeasurementFilterCodeWriter.write(fullfile(folder, 'generated_measurement_filter'), sos, 300);
        executable = testCase.compile_replay(folder, 300, plant);
        time = (0:999).'/300;
        input = single(1.6-.4*(time >= 1)+.02*sin(2*pi*45*time));
        actual = testCase.replay(executable, folder, input, single(1.6));
        expected = MeasurementFilterCodeWriterTest.matlab_filter(sos, input, single(1.6));
        testCase.verifyEqual(actual, double(expected), 'AbsTol', 2e-6);
        end

        function firmwareWrapperBypassesWhenNoGeneratedHeaderExists(testCase, plant)
        folder = testCase.temporary_folder(plant);
        executable = testCase.compile_replay(folder, 300, plant);
        input = single([1.6; 1.2; 0; -.2; .7]);

        actual = testCase.replay(executable, folder, input, input(1));

        testCase.verifyEqual(actual, double(input), 'AbsTol', 5e-9);
        end

        function rejectsFirmwareSampleRateMismatchAtCompileTime(testCase, plant)
        folder = testCase.temporary_folder(plant);
        measurement_filtering.MeasurementFilterCodeWriter.write( ...
            fullfile(folder, 'generated_measurement_filter'), [1 0 0 1 0 0], 300);

        [status, output] = testCase.compile_replay_command(folder, 200, plant);

        testCase.verifyNotEqual(status, 0);
        testCase.verifySubstring(regexprep(output, '\s+', ' '), ...
            'Measurement filter sample rate does not match the firmware.');
        end

        function generatedHeaderCompilesWithoutPlantDefines(testCase, plant)
        folder = testCase.temporary_folder(plant);
        measurement_filtering.MeasurementFilterCodeWriter.write(folder, [1 0 0 1 0 0], 300);
        source = { ...
            '#include "GeneratedMeasurementFilter.h"'
            'static_assert(GeneratedMeasurementFilter::SampleRateHz == 300, "Sample rate metadata");'
            'int main() { GeneratedMeasurementFilter filter; filter.reset(1.6f); return filter.update(1.6f) != 1.6f; }'};
        sourcePath = fullfile(folder, 'neutral.cpp');
        MeasurementFilterCodeWriterTest.write_text(sourcePath, strjoin(string(source), newline));

        [status, output] = system(sprintf('clang++ -std=c++11 "%s" -o "%s"', ...
            sourcePath, fullfile(folder, 'neutral')));

        testCase.verifyEqual(status, 0, output);
        end

        function invalidDesignDoesNotReplaceExistingHeader(testCase, plant)
        folder = testCase.temporary_folder(plant);
        headerPath = measurement_filtering.MeasurementFilterCodeWriter.write(folder, [1 0 0 1 0 0], 300);
        original = fileread(headerPath);

        testCase.verifyError(@() measurement_filtering.MeasurementFilterCodeWriter.write( ...
            folder, [.5 0 0 1 0 0], 300), 'MeasurementFilter:NonUnityDcGain');
        testCase.verifyEqual(fileread(headerPath), original);
        testCase.verifyError(@() measurement_filtering.MeasurementFilterCodeWriter.write( ...
            folder, [1 0 0 1 -1.1 0], 300), 'MeasurementFilter:UnstableCoefficients');
        testCase.verifyError(@() measurement_filtering.MeasurementFilterCodeWriter.write( ...
            folder, [1 0 0 2 0 0], 300), 'MeasurementFilter:InvalidCoefficients');
        testCase.verifyError(@() measurement_filtering.MeasurementFilterCodeWriter.write( ...
            folder, [realmax 0 0 1 0 0], 300), 'MeasurementFilter:InvalidCoefficients');
        testCase.verifyEqual(fileread(headerPath), original);
        end
    end

    methods (Access = private)
        function folder = temporary_folder(testCase, plant)
        folder = string(tempname);
        mkdir(folder);
        testCase.addTeardown(@() rmdir(folder, 's'));
        root = fileparts(which('setup_sys_id_paths'));
        copyfile(fullfile(root, 'firmware', 'plants', plant, ...
            plant + "_common", 'src', 'MeasurementFilter.h'), folder);
        source = { ...
            '#include "MeasurementFilter.h"'
            '#include <cstdio>'
            'int main() {'
            '  MeasurementFilter filter;'
            '  float input;'
            '  if (std::scanf("%f", &input) != 1) return 1;'
            '  filter.reset(input);'
            '  while (std::scanf("%f", &input) == 1) {'
            '    std::printf("%.9g\n", filter.update(input));'
            '  }'
            '  return 0;'
            '}'};
        MeasurementFilterCodeWriterTest.write_text(fullfile(folder, 'replay.cpp'), ...
            strjoin(string(source), newline));
        end

        function executable = compile_replay(testCase, folder, sampleRateHz, plant)
        [status, output] = testCase.compile_replay_command(folder, sampleRateHz, plant);
        testCase.assertEqual(status, 0, output);
        executable = fullfile(folder, 'replay');
        end

        function [status, output] = compile_replay_command(~, folder, sampleRateHz, plant)
        command = sprintf( ...
            'clang++ -std=c++11 -ffp-contract=off -D%s_CONTROL_LOOP_RATE_HZ=%.17g "%s" -o "%s"', ...
            upper(plant), sampleRateHz, fullfile(folder, 'replay.cpp'), fullfile(folder, 'replay'));
        [status, output] = system(command);
        end

        function output = replay(testCase, executable, folder, input, initialValue)
        inputPath = fullfile(folder, 'input.txt');
        outputPath = fullfile(folder, 'output.txt');
        values = [initialValue; input(:)];
        MeasurementFilterCodeWriterTest.write_text(inputPath, ...
            strjoin(compose('%.9g', values), newline));
        [status, message] = system(sprintf('"%s" < "%s" > "%s"', ...
            executable, inputPath, outputPath));
        testCase.assertEqual(status, 0, message);
        output = readmatrix(outputPath);
        end
    end

    methods (Static, Access = private)
        function output = matlab_filter(sos, input, initialValue)
        coefficients = single(sos);
        output = input;
        for index = 1:size(coefficients, 1)
            b = coefficients(index, 1:3);
            a = coefficients(index, 4:6);
            steadyOutput = ((b(1)+b(2)+b(3)) / (a(1)+a(2)+a(3))) * initialValue;
            state = [steadyOutput-b(1)*initialValue; b(3)*initialValue-a(3)*steadyOutput];
            output = filter(b, a, output, state);
            initialValue = steadyOutput;
        end
        end

        function write_text(path, content)
        fileId = fopen(path, 'w');
        closeFile = onCleanup(@() fclose(fileId));
        fprintf(fileId, '%s\n', content);
        end
    end
end
