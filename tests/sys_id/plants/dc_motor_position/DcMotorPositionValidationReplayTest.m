classdef DcMotorPositionValidationReplayTest < matlab.unittest.TestCase
    methods (Test)
        function recordedProbeResolvesStartupBeforeFullRecordValidation(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat');
        testCase.assertTrue(isfile(path),'A real position validation capture is required.');
        saved = load(path,'cfg','motorValidation');
        plan = DcMotorPositionPolicy.probe_plan(saved.cfg,[]);
        dataset = plan.Candidates(1);
        testCase.assertNotEmpty(saved.motorValidation.RawRuns.SystemDynamics, ...
            'A retained real position probe is required.');
        dataset.RawRun = saved.motorValidation.RawRuns.SystemDynamics{1};
        result = DcMotorPositionPolicy.fit_probe(saved.cfg,dataset);
        testCase.verifyGreaterThan(result.Tau,3*dataset.SampleTimeSeconds);
        testCase.verifyGreaterThanOrEqual(result.FitQuality.MinimumFitPercent, ...
            saved.cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyEqual(numel(result.FittedOutput),numel(dataset.RawRun.t));
        testCase.verifyEqual(result.Output,signals.RunData.primary_output(dataset.RawRun));
        assessment = model_fitting.ModelFitMetrics.assess_integrator_structure(result.Model,1);
        testCase.verifyTrue(assessment.Passed);
        end

        function recordedPositionStagesRetainTheirPhysicalMeaning(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat');
        testCase.assertTrue(isfile(path), ...
            'A real position validation capture is required. Run run_dc_motor_position_validation; velocity captures cannot substitute.');
        saved = load(path,'cfg','motorValidation');
        result = saved.motorValidation;
        testCase.assertTrue(result.Passed,result.Failure.Message);
        testCase.verifyFalse(ismember('SettlingTime',fieldnames(result.SystemDynamics)));
        testCase.verifyEqual(result.OutputRange.Mode,"UnrestrictedRotation");
        raw = result.RawRuns.OutputSanity{1};
        cfg = saved.cfg;
        cfg.outputs = cfg.outputs(result.ValidatedOutputIndices);
        sanity = DcMotorPositionPolicy.analyze_sanity(cfg,raw);
        testCase.verifyTrue(sanity.Passed);
        for index = 1:numel(result.Repeatability.RawRuns)
            recorded = result.Repeatability.AnalysisRuns{index};
            measured = signals.RunData.primary_output(recorded);
            testCase.verifyEqual(result.Repeatability.OutputMatrix(:,index),measured-measured(1));
        end
        rangeOutput = signals.RunData.primary_output(result.OutputRange.RawRun);
        testCase.verifyEqual(result.OutputRange.MeasuredExcursionRadians,[min(rangeOutput),max(rangeOutput)]);
        testCase.verifyTrue(result.NoiseProfile.SignalIsClean);
        end
    end
end
