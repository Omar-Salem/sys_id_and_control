classdef RepeatabilityDiagnosticsTest < matlab.unittest.TestCase
    methods (Test)
        function recordedRunDiagnosticsPreserveAcceptanceMetrics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
            'motorValidation');
        recorded=evidence.motorValidation.Repeatability;
        before=recorded.Metrics;
        diagnostics=RepeatabilityDiagnostics.run(recorded);
        testCase.verifyEqual(diagnostics,recorded.Diagnostics);
        testCase.verifyEqual(recorded.Metrics,before);
        testCase.verifyEqual(height(diagnostics.RunTable),numel(recorded.RawRuns));
        testCase.verifyFalse(any(diagnostics.RunTable.CommandMismatchSamples));
        end
    end
end
