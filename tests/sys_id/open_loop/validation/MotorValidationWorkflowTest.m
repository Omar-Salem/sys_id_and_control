classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    methods (Test)
        function recordedContinuousStaircasePassesMeasuredSettling(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation_single_supply.mat'),'cfg','fastValidation');
        raw=saved.fastValidation.RawRuns.OutputSanity{1};
        cfg=saved.cfg;current=find(string({cfg.outputs.name})=="currentMilliamps");
        cfg.outputs=cfg.outputs(current);raw.y=raw.y(:,current);
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        analysis=OutputRangeAnalysis(OutputRangePolicy(),cfg,protocol,saved.fastValidation.SystemDynamics, ...
            saved.fastValidation.NoiseProfile,saved.fastValidation.OutputSanity);
        result=analysis.analyze(raw);
        testCase.verifyTrue(all(result.SettlingChecks.Passed));
        testCase.verifyEqual(result.RawRun,raw);
        for index=1:numel(result.DiscoveredInputs)
            selected=result.SteadySampleBounds(index,1):result.SteadySampleBounds(index,2);
            testCase.verifyEqual(numel(selected),OutputRangeAnalysis.SettledWindowCount*result.WindowSampleCount);
            testCase.verifyEqual(double(raw.u(selected)),repmat(result.DiscoveredInputs(index),numel(selected),1));
            testCase.verifyEqual(result.DiscoveredOutputs(index),median(double(raw.y(selected))));
        end
        end

        function recordedStartupWaitsForMeasuredSettling(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation_single_supply.mat'),'cfg','fastValidation');
        cfg=saved.cfg;current=find(string({cfg.outputs.name})=="currentMilliamps");
        cfg.outputs=cfg.outputs(current);
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        analysis=OutputRangeAnalysis(OutputRangePolicy(),cfg,protocol,saved.fastValidation.SystemDynamics, ...
            saved.fastValidation.NoiseProfile,saved.fastValidation.OutputSanity);
        plan=analysis.plan();
        raw=saved.fastValidation.RawRuns.OutputRange{1};
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u,1);
        startup=find(levels==1085,1);
        testCase.assertNotEmpty(startup,'Recorded startup hold is required.');
        last=min(ends(startup),starts(startup)+plan.MinimumHoldSampleCount-1);
        early=double(raw.y(starts(startup):last,current));
        pending=analysis.assess_hold(early);
        testCase.verifyFalse(pending.Passed);
        testCase.verifyFalse(pending.TimedOut);
        raw=saved.fastValidation.RawRuns.OutputSanity{1};
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u,1);
        startup=find(levels==1085,1);
        settled=analysis.assess_hold(double(raw.y(starts(startup):ends(startup),current)));
        testCase.verifyTrue(settled.Passed);
        testCase.verifyFalse(settled.TimedOut);
        testCase.verifyEqual(plan.MaximumHoldSampleCount, ...
            max(saved.fastValidation.OutputSanity.PlateauEnds-saved.fastValidation.OutputSanity.PlateauStarts+1));
        end

        function selectedAuxiliaryResponseKeepsItsRoleAndRejectsRawDiagnostics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat'),'motorValidation');
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        raw=saved.motorValidation.RawRuns.OutputSanity{1};
        cfg.outputs(1).signalRole=config.OutputSignalRole.Auxiliary;
        acquisition.RunValidator.validate_output_sanity(raw,'recorded auxiliary response',cfg,1);
        testCase.verifyEqual(cfg.outputs(1).signalRole,config.OutputSignalRole.Auxiliary);
        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            raw,'recorded raw diagnostic',cfg,2),'SYSID:DiagnosticResponse');
        end

        function recordedMotorStagesRequireNewAdaptiveRangeCapture(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat'), ...
            'cfg','motorValidation');
        recorded=evidence.motorValidation;
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability'};
        runs=cell(0,1);
        for stage=1:numel(stages)
            runs=[runs;recorded.RawRuns.(stages{stage})(:)]; %#ok<AGROW>
        end
        visibility=get(groot,'DefaultFigureVisible');
        figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        calls=0;
        cfg=evidence.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@OutputSanityAnalysis.assess_deltas), ...
            'SamplingReferences',@SampleRateAudit.settling_references, ...
            'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
    'SystemDynamicsInput',@(cfg,protocol) DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg,protocol), ...
            'Fitter',@(~,dataset) FopdtStepResponseFitter().run(dataset),'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()), ...
            'RepeatabilityRequired',@(~) true, ...
            'PoweredRepeatability',@(~,~,~) [], ...
            'Repeatability',@(~,~,~) TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
            'ValidateCapture',@(~,~,~) []);
        options=struct('ActuatorIndices',recorded.ActuatorIndices,'Label',"",'ThrowOnFailure',false);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,policies,@replay,@replay_interactive,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"OutputRange");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:ContinuousRangeCaptureRequired");
        testCase.verifyTrue(result.Repeatability.QualificationRequired);
        testCase.verifyEqual(calls,numel(runs)+1);
        testCase.verifyNotEmpty(result.RawRuns.OutputRange);
        retained=result.RawRuns.OutputRange{1};
        source=recorded.RawRuns.OutputSanity{1};
        testCase.verifyEqual(retained.y,source.y(1:numel(retained.t),:));
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
        testCase.verifyEqual(result.Repeatability.Metrics,recorded.Repeatability.Metrics, ...
            'AbsTol',eps(max(recorded.Repeatability.TimeSeconds)));
            function raw=replay(cfg,protocol,commands,name)
                calls=calls+1;
                testCase.assertLessThanOrEqual(calls,numel(runs));
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,cfg.mcu.sampleRateHz,name);
            end
            function raw=replay_interactive(~,liveProtocol,initial,maximum,lead,provide,observe,~,~,~,optionName,closeOnStop)
                calls=calls+1;
                testCase.verifyEqual(optionName,"CloseOnStop");
                testCase.verifyTrue(closeOnStop);
                testCase.verifyGreaterThan(maximum,liveProtocol.preResponseCommandSampleCount);
                testCase.verifyEqual(lead,liveProtocol.commandChunkSampleCount);
                raw=recorded.RawRuns.OutputSanity{1};
                channelCfg=cfg;
                channelCfg.actuators=cfg.actuators(recorded.ActuatorIndices);
                channelCfg.outputs=cfg.outputs(recorded.ValidatedOutputIndices);
                analysis=OutputRangeAnalysis(OutputRangePolicy(),channelCfg, ...
                    acquisition.Firmware.build_firmware_protocol_contract(channelCfg.actuators,channelCfg.outputs), ...
                    recorded.SystemDynamics,recorded.NoiseProfile,recorded.OutputSanity);
                plan=analysis.plan();
                counts=unique([plan.MinimumHoldSampleCount-1:lead:plan.MaximumHoldSampleCount,plan.MaximumHoldSampleCount]);
                advanced=false;
                for count=counts
                    prefix=raw;prefix.t=raw.t(1:count);prefix.u=raw.u(1:count,:);prefix.y=raw.y(1:count,:);
                    testCase.verifyFalse(observe(prefix));
                    command=provide(prefix);
                    if count<plan.MinimumHoldSampleCount
                        testCase.verifyEqual(double(command),double(initial));
                    elseif isequal(double(command),double(plan.InputLevels(2)))
                        advanced=true;
                        break
                    else
                        testCase.verifyEqual(double(command),double(initial));
                    end
                end
                testCase.verifyTrue(advanced,'The recorded hold must settle before the observed hold budget expires.');
                error('SYSID:ContinuousRangeCaptureRequired','A fresh adaptive output-range hardware capture is required.');
            end
        end
    end
end
