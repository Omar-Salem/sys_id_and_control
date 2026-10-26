classdef RunValidatorTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(~)
        setup_sys_id_paths;
        end
    end

    methods (Test)
        function operationalOutputsExcludeDiagnosticsForEveryPlant(testCase)
        cfg.outputs = struct('signalType', {'differentiated', 'diagnostic', 'direct'});
        rawRun.y = [1 NaN 2; 3 Inf 4];
        testCase.verifyEqual(signals.RunData.operational_outputs(rawRun, cfg), [1 2; 3 4]);
        testCase.verifyEqual(signals.RunData.primary_output(rawRun), [1; 3]);
        end

        function nonfiniteFilteredResponseStillFails(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        rawRun.y(100, 1) = NaN;
        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            rawRun, "invalid filtered response", cfg), 'SYSID:NonFiniteRunValues');
        end

        function rawDiagnosticSpikesDoNotRejectTheFilteredResponse(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        rawRun.y(100, 2) = 100;
        original = rawRun;

        acquisition.RunValidator.validate_output_sanity(rawRun, "diagnostic spike", cfg);

        testCase.verifyEqual(rawRun, original);
        end

        function filteredGrossSpikeStillFails(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        rawRun.y(100, 1) = 100;

        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            rawRun, "filtered spike", cfg), 'SYSID:GrossIsolatedSpike');
        end

        function filteredRobustSpikeStillFails(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        rawRun.y(100, 1) = rawRun.y(100, 1) + .3;

        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            rawRun, "filtered spike", cfg), 'SYSID:RobustIsolatedOutputSpike');
        end

        function nonfiniteDiagnosticDoesNotRejectFilteredResponse(~)
        [cfg, rawRun] = RunValidatorTest.fixture();
        for value = [NaN Inf]
            rawRun.y(100, 2) = value;
            acquisition.RunValidator.validate_output_sanity(rawRun, "invalid diagnostic", cfg);
        end
        end

        function everyConfiguredResponseChannelIsChecked(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        cfg.outputs(2).signalType = 'differentiated';
        cfg.outputs(3).signalType = 'diagnostic';
        rawRun.y(:, 3) = rawRun.y(:, 1);
        rawRun.y(100, 2) = 100;

        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            rawRun, "second response spike", cfg), 'SYSID:GrossIsolatedSpike');
        end

        function dcMotorScalarResponseRetainsAuxiliaryRawData(testCase)
        [cfg, rawRun] = RunValidatorTest.fixture();
        cfg.outputs = cfg.outputs(1);
        rawRun.y(100, 2) = 100;

        acquisition.RunValidator.validate_output_sanity(rawRun, "retained auxiliary", cfg);

        testCase.verifySize(rawRun.y, [300 2]);
        end
    end

    methods (Static, Access = private)
        function [cfg, rawRun] = fixture()
        cfg = struct('outputs', struct('signalType', {'direct', 'diagnostic'}), ...
            'validation', struct('outputSanity', struct( ...
            'isolatedSpikeOutputSpanFraction', .1, 'isolatedSpikeJumpFloor', .01)));
        response = linspace(1, 2, 300).';
        rawRun = struct('y', [response response], 'u', 1100*ones(300, 1));
        end
    end
end
