classdef RepeatabilityAnalysisTest < matlab.unittest.TestCase
    methods (Test)
        function recordedBldcRepeatabilityPassesAtSixPercentLimit(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded full-range ESC validation is required.');
        saved=load(path,'cfg','fastValidation');cfg=saved.cfg;recorded=saved.fastValidation;
        testCase.assertLessThanOrEqual(recorded.Repeatability.Metrics.WorstRunDeviationP95Percent, ...
            BLDCCurrentRepeatabilityPolicy.MaximumDeviationPercent, ...
            'The recorded full-range repeatability must meet the BLDC current limit.');
        testCase.assertNotEmpty(recorded.PoweredRepeatability,'Recorded powered repeatability is required.');
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability','PoweredRepeatability'};
        runs=cell(0,1);
        for stage=1:numel(stages)
            runs=[runs;recorded.RawRuns.(stages{stage})(:)]; %#ok<AGROW>
        end
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        sanity=OutputSanityAnalysis(cfg).plan();
        policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@BLDCCurrentSanityPolicy.assess), ...
            'SamplingReferences',@SampleRateAudit.settling_references, ...
            'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
            'SystemDynamicsInput',@(cfg,~) SystemDynamicsPlanner.step_plan(cfg, ...
                signals.ActuatorInput.lower_limit(cfg.actuators),max(sanity.InputLevels)),'Fitter',@(~,dataset) BLDCCurrentResponseFitter().run(dataset), ...
            'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
            'Repeatability',@(~,~,~) BLDCCurrentRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
                signals.ActuatorInput.lower_limit(cfg.actuators),[]), ...
            'RepeatabilityRequired',@BLDCCurrentSanityPolicy.repeatability_required, ...
            'PoweredRepeatability',@(cfg,~,sanity) BLDCCurrentSanityPolicy.powered_repeatability(cfg,sanity), ...
            'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
        calls=0;
        options=struct('ActuatorIndices',1,'Label',recorded.Label,'ThrowOnFailure',false);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,ChannelValidationWorkflow(policies),@replay,@replay_interactive,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"OutputRange");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:RecordedOutputRangeCaptureRequired");
        testCase.verifyEmpty(result.RepeatabilityFailures);
        testCase.verifyFalse(result.Repeatability.QualificationRequired);
        testCase.verifyTrue(result.Repeatability.Qualification.Passed);
        testCase.verifyTrue(result.PoweredRepeatability.QualificationRequired);
        testCase.verifyTrue(result.PoweredRepeatability.Qualification.Passed);
        testCase.verifyEqual(result.PoweredRepeatability.CommandRange, ...
            [min(recorded.PoweredRepeatability.ActiveInput),max(recorded.PoweredRepeatability.ActiveInput)]);
        testCase.verifyEqual(result.PoweredRepeatability.Metrics,recorded.PoweredRepeatability.Metrics, ...
            'AbsTol',eps(max(recorded.PoweredRepeatability.TimeSeconds)));
        testCase.verifyNotEmpty(result.Repeatability.Diagnostics.PhaseRunTable);
        testCase.verifyEqual(numel(result.RawRuns.Repeatability),numel(recorded.RawRuns.Repeatability));
        testCase.verifyEqual(calls,numel(runs));
            function raw=replay(runCfg,protocol,commands,name)
                calls=calls+1;
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,runCfg.mcu.sampleRateHz,name);
            end
            function raw=replay_interactive(~,~,~,~,~,~,~,~,~,~,~,~)
                raw=recorded.RawRuns.OutputRange{1};
                testCase.assertNotEmpty(raw.t,'Recorded failed fixed-duration capture is required.');
                error('SYSID:RecordedOutputRangeCaptureRequired', ...
                    'A fresh adaptive output-range hardware capture is required.');
            end
        end

    end

    methods (Test, TestTags = {'DCMotor'})
        function recordedMotorMeasurementsPreserveP95AndPeakEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'motorValidation');
        recorded=evidence.motorValidation.Repeatability;
        testCase.assertNotEmpty(recorded, ...
            'The latest velocity validation must complete repeatability before metrics replay.');
        count=numel(recorded.RawRuns);
        outputs=zeros(size(recorded.OutputMatrix));
        active=numel(recorded.ResetInput)+(1:numel(recorded.ActiveInput));
        for run=1:count
            measured=signals.RunData.primary_output(recorded.RawRuns{run});
            outputs(:,run)=measured(active);
        end
        testCase.verifyEqual(outputs,recorded.OutputMatrix);
        metrics=RepeatabilityAnalysis.calculate_metrics(recorded.TimeSeconds,outputs);
        testCase.verifyEqual(metrics,recorded.Metrics);
        testCase.verifyLessThanOrEqual(metrics.RepeatabilityNoisePercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        testCase.verifyLessThanOrEqual(metrics.WorstRunDeviationP95Percent, ...
            DcMotorVelocityIdentificationPolicy().maximum_deviation_percent());
        testCase.verifyGreaterThan(metrics.PeakDeviationPercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        end

        function recordedMotorRunsPassAcceptanceDespiteBriefPeaks(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'cfg','motorValidation');
        validation=evidence.motorValidation;
        recorded=validation.Repeatability;
        testCase.assertNotEmpty(recorded, ...
            'The latest velocity validation must complete repeatability before acceptance replay.');
        cfg=evidence.cfg;
        cfg.actuators=cfg.actuators(validation.ActuatorIndices);
        cfg.outputs=cfg.outputs(validation.ValidatedOutputIndices);
        protocol=validation.Protocol;
        timing=RepeatabilityAnalysis.settling_timing(validation.SystemDynamics);
        policy=DcMotorVelocityIdentificationPolicy();
        analysis=RepeatabilityAnalysis(policy,cfg,protocol,timing);
        plan=analysis.plan();
        activeTime=(0:1/cfg.mcu.sampleRateHz: ...
            (TwoToneRepeatabilityPolicy.ActiveDurationSeconds-1/cfg.mcu.sampleRateHz)).';
        expected=policy.active_input(cfg,activeTime,timing,cfg.mcu.sampleRateHz);
        testCase.verifyEqual(double(plan.ActiveInput),double(expected));
        testCase.verifyEqual(numel(plan.ActiveInput)/cfg.mcu.sampleRateHz, ...
            TwoToneRepeatabilityPolicy.ActiveDurationSeconds,'AbsTol',1/cfg.mcu.sampleRateHz);
        testCase.verifyEqual(double(plan.InputVector),double(recorded.AppliedInput));
        metrics=RepeatabilityAnalysis.calculate_metrics(recorded.TimeSeconds,recorded.OutputMatrix);
        testCase.verifyEqual(metrics,recorded.Metrics,'AbsTol',eps(max(recorded.TimeSeconds)));
        qualification=policy.qualify_repeatability(cfg,struct( ...
            'OutputMatrix',recorded.OutputMatrix,'Metrics',metrics));
        testCase.verifyTrue(qualification.Passed);
        testCase.verifyGreaterThan(metrics.PeakDeviationPercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        end

    end
end
