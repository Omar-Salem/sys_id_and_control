classdef RepeatabilityDiagnosticsTest < matlab.unittest.TestCase
    methods (Test, TestTags = {'DCMotor'})
        function recordedRunDiagnosticsPreserveAcceptanceMetrics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'motorValidation');
        recorded=evidence.motorValidation.Repeatability;
        testCase.assertNotEmpty(recorded, ...
            'The latest velocity validation must complete repeatability before diagnostics replay.');
        before=recorded.Metrics;
        diagnostics=RepeatabilityDiagnostics.run(recorded);
        testCase.verifyEqual(diagnostics.RunTable,recorded.Diagnostics.RunTable, ...
            'AbsTol',eps(max(recorded.TimeSeconds)));
        testCase.verifyEqual(diagnostics.MaximumLagSeconds,recorded.Diagnostics.MaximumLagSeconds);
        testCase.verifyEqual(recorded.Metrics,before);
        testCase.verifyEqual(height(diagnostics.RunTable),numel(recorded.RawRuns));
        testCase.verifyFalse(any(diagnostics.RunTable.CommandMismatchSamples));
        testCase.verifyEqual(diagnostics.PhaseBoundarySeconds,recorded.Settings.ResetDurationSeconds);
        testCase.verifyEqual(sum(diagnostics.PhaseSummary.SampleCount(2:3)),numel(recorded.TimeSeconds));
        testCase.verifyEqual(diagnostics.PhaseSummary.WorstRunP95Percent(1),before.WorstRunDeviationP95Percent, ...
            'AbsTol',eps(before.WorstRunDeviationP95Percent));
        testCase.verifyEqual(diagnostics.PhaseSummary.RepeatabilityNoisePercent(1),before.RepeatabilityNoisePercent, ...
            'AbsTol',eps(before.RepeatabilityNoisePercent));
        end

    end

    methods (Test)
        function recordedThrustRunPreservesPhaseDiagnostics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded thrust-stand repeatability capture is required.');
        evidence=load(path,'fastValidation');
        recorded=evidence.fastValidation.Repeatability;
        testCase.assertNotEmpty(recorded,'Recorded repeatability trials are required.');
        % Project historical timing metadata; measured samples remain unchanged.
        recorded.Settings.ExcitationFrequencyReferenceHz=recorded.Settings.ExcitationBandwidthHz;
        recorded.Settings=rmfield(recorded.Settings,'ExcitationBandwidthHz');
        diagnostics=RepeatabilityDiagnostics.run(recorded);
        running=recorded.TimeSeconds>=recorded.Settings.ResetDurationSeconds;
        centre=median(recorded.OutputMatrix,2);
        errors=abs(recorded.OutputMatrix(running,:)-centre(running,:));
        expected=100*prctile(errors,95,1,Method="inclusive")/recorded.Metrics.ResponseSpan;
        testCase.verifyEqual(diagnostics.PhaseRunTable.RunningP95Percent,expected.');
        testCase.verifyEqual(diagnostics.PhaseSummary.WorstRunP95Percent(1),recorded.Metrics.WorstRunDeviationP95Percent, ...
            'AbsTol',eps(recorded.Metrics.WorstRunDeviationP95Percent));
        end
    end
end
