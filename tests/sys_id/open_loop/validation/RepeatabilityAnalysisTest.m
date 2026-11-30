classdef RepeatabilityAnalysisTest < matlab.unittest.TestCase
    methods (Test)
        function recordedEscPoweredPassContinuesAfterDiagnosticFailure(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation_single_supply.mat'));
        testCase.assertTrue(isfile(path),'Recorded full-range ESC validation is required.');
        saved=load(path,'cfg','fastValidation');cfg=saved.cfg;recorded=saved.fastValidation;
        testCase.assertGreaterThan(recorded.Repeatability.Metrics.WorstRunDeviationP95Percent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent, ...
            'A recorded rejected full-range repeatability experiment is required.');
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
        policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@EscCurrentSanityPolicy.assess), ...
            'SamplingReferences',@SampleRateAudit.settling_references, ...
            'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
            'SystemDynamicsInput',@(cfg,~) SystemDynamicsPlanner.step_plan(cfg, ...
                signals.ActuatorInput.lower_limit(cfg.actuators),max(sanity.InputLevels)),'Fitter',@(~,dataset) FopdtStepResponseFitter().run(dataset), ...
            'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
            'Repeatability',@(~,~,~) TwoToneRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
                signals.ActuatorInput.lower_limit(cfg.actuators),[]), ...
            'RepeatabilityRequired',@EscCurrentSanityPolicy.repeatability_required, ...
            'PoweredRepeatability',@(cfg,~,sanity) EscCurrentSanityPolicy.powered_repeatability(cfg,sanity), ...
            'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
        calls=0;
        options=struct('ActuatorIndices',1,'Label',recorded.Label,'ThrowOnFailure',false);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,ChannelValidationWorkflow(policies),@replay,@replay_interactive,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"OutputRange");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:RecordedOutputRangeCaptureRequired");
        testCase.verifyEqual(result.RepeatabilityFailures(1).Stage,"Repeatability");
        testCase.verifyFalse(result.RepeatabilityFailures(1).QualificationRequired);
        testCase.verifyFalse(result.Repeatability.QualificationRequired);
        testCase.verifyTrue(result.PoweredRepeatability.QualificationRequired);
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

        function recordedMotorMeasurementsPreserveP95AndPeakEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'motorValidation');
        recorded=evidence.motorValidation.Repeatability;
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
            RepeatabilityAnalysis.MaximumDeviationPercent);
        testCase.verifyGreaterThan(metrics.PeakDeviationPercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        end

        function recordedMotorRunsPassAcceptanceDespiteBriefPeaks(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'cfg','motorValidation');
        validation=evidence.motorValidation;
        recorded=validation.Repeatability;
        cfg=evidence.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        cfg.actuators=cfg.actuators(validation.ActuatorIndices);
        cfg.outputs=cfg.outputs(validation.ValidatedOutputIndices);
        protocol=validation.Protocol;
        timing=RepeatabilityAnalysis.settling_timing(validation.SystemDynamics);
        previousVisibility=get(groot,'DefaultFigureVisible');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',previousVisibility));
        previousFigures=findall(groot,'Type','figure');
        testCase.addTeardown(@() delete(setdiff(findall(groot,'Type','figure'),previousFigures)));
        calls=0;
        analysis=RepeatabilityAnalysis(TwoToneRepeatabilityPolicy([],0,[]),cfg,protocol,timing,@replay);
        result=analysis.run();
        testCase.verifyEqual(calls,numel(recorded.RawRuns));
        testCase.verifyEqual(result.Metrics,recorded.Metrics,'AbsTol',eps(max(recorded.TimeSeconds)));
            function raw=replay(~,~,commands,~)
                calls=calls+1;
                raw=recorded.RawRuns{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol, ...
                    cfg.mcu.sampleRateHz,'recorded motor hardware capture');
            end
        end

    end
end
