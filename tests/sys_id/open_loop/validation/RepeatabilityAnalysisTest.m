classdef RepeatabilityAnalysisTest < matlab.unittest.TestCase
    methods (Test)
        function recordedEscFailureStillRequestsPoweredCapture(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','thrust_stand','thrust_stand_validation.mat');
        testCase.assertTrue(isfile(path),'Recorded full-range ESC validation is required.');
        saved=load(path,'cfg','fastValidation');cfg=saved.cfg;recorded=saved.fastValidation;
        testCase.assertEqual(recorded.Failure.Stage,"Repeatability", ...
            'A recorded rejected full-range repeatability experiment is required.');
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability'};
        runs=cell(0,1);
        for stage=1:numel(stages)
            runs=[runs;recorded.RawRuns.(stages{stage})(:)]; %#ok<AGROW>
        end
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        sanity=OutputSanityAnalysis(cfg).plan();
        policies=struct('OutputSanityDelta',@EscCurrentSanityPolicy.assess, ...
            'SystemDynamicsInput',max(sanity.InputLevels),'Fitter',FopdtStepResponseFitter(), ...
            'NoiseProfile',NoiseProfilePolicy(),'OutputRange',OutputRangePolicy(), ...
            'Repeatability',TwoToneRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
                signals.ActuatorInput.lower_limit(cfg.actuators),[]), ...
            'PoweredRepeatability',@EscCurrentSanityPolicy.powered_repeatability, ...
            'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
        calls=0;
        options=struct('ActuatorIndices',1,'Label',recorded.Label,'ThrowOnFailure',false);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,policies,@replay,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"PoweredRepeatability");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:RecordedPoweredCaptureRequired");
        testCase.verifyEqual(result.RepeatabilityFailures(1).Stage,"Repeatability");
        testCase.verifyNotEmpty(result.Repeatability.Diagnostics.PhaseRunTable);
        testCase.verifyEqual(numel(result.RawRuns.Repeatability),numel(recorded.RawRuns.Repeatability));
        testCase.verifyEqual(calls,numel(runs)+1);
            function raw=replay(runCfg,protocol,commands,name)
                calls=calls+1;
                if calls>numel(runs)
                    testCase.verifyGreaterThan(min(commands),signals.ActuatorInput.lower_limit(cfg.actuators));
                    testCase.verifyLessThanOrEqual(max(commands),max(recorded.OutputSanity.InputLevels));
                    error('SYSID:RecordedPoweredCaptureRequired', ...
                        'Fresh hardware captures are required for the measured powered command range.');
                end
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,runCfg.mcu.sampleRateHz,name);
            end
        end

        function recordedMotorMeasurementsPreserveP95AndPeakEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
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
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
            'cfg','motorValidation');
        validation=evidence.motorValidation;
        recorded=validation.Repeatability;
        cfg=evidence.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        cfg.actuators=cfg.actuators(validation.ActuatorIndices);
        cfg.outputs=cfg.outputs(validation.ValidatedOutputIndices);
        protocol=validation.Protocol;
        dynamics=struct('BandwidthHz',max([validation.SystemDynamics.BandwidthHz]), ...
            'SettlingTime',max([validation.SystemDynamics.SettlingTime]));
        previousVisibility=get(groot,'DefaultFigureVisible');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',previousVisibility));
        previousFigures=findall(groot,'Type','figure');
        testCase.addTeardown(@() delete(setdiff(findall(groot,'Type','figure'),previousFigures)));
        calls=0;
        analysis=RepeatabilityAnalysis(TwoToneRepeatabilityPolicy([],0,[]),cfg,protocol,dynamics,@replay);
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
