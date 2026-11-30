classdef DcMotorPositionValidationReplayTest < matlab.unittest.TestCase
    methods (Test)
        function identificationLengthReplayRejectsMeasuredDriftBeforeFitting(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_rejected_identification.mat'));
        policy = DcMotorPositionPolicy(saved.systemDynamics);
        cfg = saved.cfg;
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        analysis = RepeatabilityAnalysis(policy,cfg,protocol, ...
            DcMotorPositionPolicy.validation_timing(saved.systemDynamics),@replay);
        profile = policy.plan(cfg,protocol,saved.systemDynamics);
        plan = analysis.plan();
        testCase.verifyEqual(double(plan.InputVector),double(profile.DataSets(2).InputCommands{1}), ...
            'Validation must exercise the exact identification chirp, duration, bounds and recovery.');
        captured = []; calls = 0;
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        testCase.verifyError(@() analysis.run(ResultObserver=@retain),'SYSID:RepeatabilityCriticalFailure');
        testCase.verifyEqual(calls,numel(saved.identification.Validation.OutputData));
        testCase.assertNotEmpty(captured,'Qualification failures must retain real captures and metrics.');
        testCase.verifyFalse(captured.Qualification.Passed);
        testCase.verifyLessThan(captured.Qualification.MinimumFitPercent, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyEqual(captured.Qualification.RequiredFitPercent, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyGreaterThan(captured.Settings.ActiveDurationSeconds,5);
        testCase.verifyNumElements(captured.Qualification.FitPercentByExperiment,calls);
            function raw = replay(~,~,commands,~)
                calls = calls+1;
                raw = saved.RawRuns.Identification{numel(saved.identification.Training.OutputData)+calls};
                testCase.assertEqual(double(commands),double(raw.u));
            end
            function retain(result)
                captured = result;
            end
        end

        function olderShortValidationCannotAuthorizeIdentification(testCase)
        path = hardware_fixture(fullfile('sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
        saved = load(path,'cfg');
        testCase.verifyError(@() require_plant_validation(saved.cfg,path,"motorValidation"), ...
            'PlantValidation:RepeatabilityQualificationRequired');
        end

        function recordedMultiRunPositionMotionHasItsOwnAcceptanceGate(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_open_loop.mat'));
        testCase.assertTrue(isfile(path),'A real position identification capture is required.');
        saved = load(path,'systemDynamics','identification');
        policy = DcMotorPositionPolicy(saved.systemDynamics);
        model = saved.systemDynamics.Model;
        data = saved.identification.Validation;
        model.InputName = data.InputName;
        model.OutputName = data.OutputName;
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        report = policy.assess_candidate(model,data,cfg.identification.modelSelection.minimumValidationFitPercent);
        angle = model_fitting.ModelFitMetrics.evaluate_dataset(data,model,compareOptions('InitialCondition','z'));
        testCase.verifyTrue(angle.Available);
        testCase.verifyNotEqual(angle.MinimumFitPercent,min(report.MotionIncrementFitPercentByExperiment));
        testCase.verifyFalse(report.Passed,'The saved probe does not resolve motion across the recorded identification trajectories.');
        testCase.verifyNumElements(report.MotionIncrementFitPercentByExperiment,numel(data.ExperimentName));
        end

        function recordedProbeDrivesSharedDiscoveryAndNoisePlans(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        saved = load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat')));
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        probe = DcMotorPositionPolicy.probe_plan(cfg,[]);
        dataset = probe.Candidates(1);
        testCase.assertNotEmpty(saved.motorValidation.RawRuns.SystemDynamics);
        dataset.RawRun = saved.motorValidation.RawRuns.SystemDynamics{1};
        dynamics = DcMotorPositionPolicy.fit_probe(cfg,dataset);
        policy = DcMotorPositionPolicy(dynamics);
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        discovery = DeadzonePlanner(policy.deadzone_policy(),cfg,dynamics).run();
        testCase.verifyGreaterThanOrEqual(discovery.Timing.SettleSampleCount/cfg.mcu.sampleRateHz, ...
            dynamics.TransientDecaySeconds);
        motion = policy.deadzone_policy().motion_output(dataset.RawRun,discovery.Timing.MeasureSampleCount);
        testCase.verifyTrue(any(motion>0) && any(motion<0));
        testCase.verifyEqual(discovery.Sweeps(1).OneStepOutput, ...
            abs(dynamics.VelocityGain)*discovery.Sweeps(1).InputIncrement);
        noise = NoiseProfileAnalysis(policy,cfg,protocol,dynamics).plan();
        testCase.verifyTrue(any(noise.InputVector==0) && any(noise.InputVector>0) && any(noise.InputVector<0));
        profile = policy.plan(cfg,protocol,dynamics);
        testCase.verifyGreaterThan(profile.ExcitationStartSample,discovery.Timing.MeasureSampleCount+1);
        testCase.verifyGreaterThanOrEqual(dynamics.TransientDecaySeconds, ...
            dynamics.RecoveryAssessment.PoweredDecaySeconds);
        testCase.verifyEqual(dynamics.TransientDecaySeconds, ...
            dynamics.RecoveryAssessment.MotorOffRecoverySeconds);
        testCase.verifyLessThanOrEqual(dynamics.RecoveryAssessment.TerminalSpanRadians, ...
            dynamics.RecoveryAssessment.EncoderQuantumRadians);
        testCase.verifyTrue(all(profile.OperatingInputBounds(:,1)>profile.ExtrapolationInputBounds(:,1)));
        testCase.verifyTrue(all(profile.OperatingInputBounds(:,2)<profile.ExtrapolationInputBounds(:,2)));
        for group = profile.DataSets'
            for run = group.InputCommands'
                testCase.verifyEqual(sum(double(run{1})),0);
                testCase.verifyEqual(numel(run{1})*profile.SampleTimeSeconds,profile.PhaseDurationSeconds);
            end
        end
        end

        function recordedProbeResolvesStartupBeforeFullRecordValidation(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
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
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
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
