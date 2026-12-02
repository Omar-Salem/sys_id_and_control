classdef ElectricalIdentificationReplayTest < matlab.unittest.TestCase
    methods (Test)
        function repeatabilityUsesRecordedIdentificationPreparationAndChirp(testCase)
        saved = load(hardware_fixture(fullfile('sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat')));
        cfg = saved.cfg;
        policy = AeropendulumIdentificationPolicy(saved.equilibriumMap,cfg.safeStep.maximumExcursionFromHangingDegrees);
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        analysis = RepeatabilityAnalysis(policy,cfg,protocol, ...
            RepeatabilityAnalysis.settling_timing(saved.systemDynamics),@deny_acquisition);
        plan = analysis.plan();
        firstValidation = numel(saved.identification.Training.OutputData)+1;
        testCase.verifyEqual(double(plan.ActiveInput),double(saved.captures{firstValidation}.u));
        data = saved.identification.Validation;
        outputs = cellfun(@(y) y(:,1),data.OutputData,'UniformOutput',false);
        outputs = cat(2,outputs{:});
        metrics = RepeatabilityAnalysis.calculate_metrics((0:size(outputs,1)-1).'/cfg.mcu.sampleRateHz,outputs);
        qualification = policy.qualify_repeatability(cfg,struct('OutputMatrix',outputs,'Metrics',metrics));
        testCase.verifyEqual(qualification.RequiredFitPercent,cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyNumElements(qualification.FitPercentByExperiment,numel(data.OutputData));
            function raw = deny_acquisition(~,~,~,~) %#ok<STOUT>
                error('Tests:UnexpectedHardware','Repeatability planning uses recorded aeropendulum data only.');
            end
        end

        function recordedEscStartupRequiresCommandAwarePolicy(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded ESC startup capture is required.');
        saved=load(path,'cfg','fastValidation');
        raw=saved.fastValidation.RawRuns.OutputSanity{1};
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        cfg=saved.cfg;current=find(string({cfg.outputs.name})=="currentMilliamps");
        cfg.outputs=cfg.outputs(current);projected=raw;projected.y=raw.y(:,current);
        generic=OutputSanityAnalysis(cfg).analyze(projected,@OutputSanityAnalysis.assess_deltas);
        esc=BLDCCurrentSanityPolicy.run(raw,saved.cfg);
        testCase.verifyFalse(generic.Checks.DeltaPlausible);
        testCase.verifyTrue(esc.Checks.DeltaPlausible);
        testCase.verifyEqual(esc.Metrics,generic.Metrics);
        testCase.verifyEqual(esc.DeltaAssessment.AcceptedTransitionIndices, ...
            generic.DeltaAssessment.RejectedDeltaIndices);
        testCase.verifyTrue(esc.Passed);
        event=generic.Metrics.LargestDeltaIndex;
        [~,starts,ends]=signals.StaircaseInput.observed(raw.u,2);
        plateau=find(starts<=event,1,'last');
        samples=starts(plateau):ends(plateau);
        unwitnessed=raw;
        unwitnessed.t=raw.t(samples);
        unwitnessed.u=raw.u(samples,:);
        unwitnessed.y=raw.y(samples,:);
        withoutCommandChange=BLDCCurrentSanityPolicy.run(unwitnessed,saved.cfg);
        testCase.verifyFalse(withoutCommandChange.Checks.DeltaPlausible);
        testCase.verifyEmpty(withoutCommandChange.DeltaAssessment.AcceptedTransitionIndices);
        end

        function configuredRolesUseEnumsAndCanonicalWireTokens(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'firmware','plants','aeropendulum','config.json'));
        for index=1:numel(cfg.outputs)
            testCase.verifyClass(cfg.outputs(index).signalType,'config.OutputSignalType');
            testCase.verifyClass(cfg.outputs(index).signalRole,'config.OutputSignalRole');
        end
        testCase.verifyEqual(cfg.outputs(3).signalRole,config.OutputSignalRole.Disturbance);
        testCase.verifyEqual(cfg.outputs(4).signalRole,config.OutputSignalRole.Auxiliary);
        protocol=acquisition.FirmwareProtocol.build_contract(cfg.actuators,cfg.outputs);
        testCase.verifySubstring(protocol.channelContract,'filteredPitchAngle|rad|fused|operational');
        testCase.verifySubstring(protocol.channelContract,'rawPitchAngle|rad|fused|diagnostic');
        testCase.verifySubstring(protocol.channelContract,'busVoltageVolts|V|direct|disturbance');
        testCase.verifySubstring(protocol.channelContract,'currentMilliamps|mA|direct|auxiliary');
        motor=config.ProjectConfig.build_cfg(fullfile(root,'firmware','plants','dc_motor_velocity','config.json'));
        testCase.verifyEqual(motor.outputs(1).signalType,config.OutputSignalType.Differentiated);
        testCase.verifyEqual(motor.outputs(2).signalRole,config.OutputSignalRole.Diagnostic);
        testCase.verifyEqual(motor.outputs(2).signalType,config.OutputSignalType.Differentiated);
        testCase.verifyEqual(cfg.outputs(1).signalType,config.OutputSignalType.Fused);
        testCase.verifyEqual(cfg.outputs(2).signalType,config.OutputSignalType.Fused);
        testCase.verifyEqual(cfg.outputs(2).signalRole,config.OutputSignalRole.Diagnostic);
        balancing=config.ProjectConfig.build_cfg(fullfile(root,'firmware','plants','self_balancing','config.json'));
        testCase.verifyEqual(balancing.outputs(3).signalType,config.OutputSignalType.Fused);
        testCase.verifyEqual(config.SignalConfig.operational_output_indices(cfg),1);
        testCase.verifyEqual(config.SignalConfig.model_output_indices(cfg),[1 4]);
        end

        function stagedFastValidationReplaysAcceptedHardwareEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded staged fast validation is required.');
        saved=load(path,'cfg','fastValidation','supplyProbes');cfg=saved.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','thrust_stand','config.json'));
        plan=ThrustStandCalibrationValidation.supply_plan(current);
        testCase.assertNumElements(saved.fastValidation,numel(plan.TargetsVolts),'Recorded multi-voltage fast qualification is required.');
        ThrustStandCalibrationValidation.require_fast(saved,cfg);
        for session=1:numel(saved.fastValidation)
        recorded=saved.fastValidation(session);
        testCase.assertTrue(recorded.Passed,'Accepted hardware evidence for every stage, including powered repeatability, is required.');
        testCase.assertNumElements(recorded.RawRuns.OutputRange,1, ...
            'One qualified continuous output-range capture is required; restarted level captures cannot substitute.');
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
            'RepeatabilityRequired',@BLDCCurrentSanityPolicy.repeatability_required, ...
            'PoweredRepeatability',@(cfg,~,sanity) BLDCCurrentSanityPolicy.powered_repeatability(cfg,sanity), ...
            'Repeatability',@(~,~,~) BLDCCurrentRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
                signals.ActuatorInput.lower_limit(cfg.actuators),[]), ...
            'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
        options=struct('ActuatorIndices',1,'Label',recorded.Label,'ThrowOnFailure',true);
        calls=0;
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,ChannelValidationWorkflow(policies),@replay,@replay_interactive,options);
        result=ThrustStandCalibrationValidation.finalize_fast(result,cfg);
        testCase.verifyEqual(result.Passed,recorded.Passed);
        testCase.verifyEqual(result.Failure,recorded.Failure);
        testCase.verifyEqual(calls,numel(runs)+1);
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
        testCase.verifyEqual(result.NoiseProfile.Checks,recorded.NoiseProfile.Checks);
        testCase.verifyEqual(result.OutputRange.DiscoveredInputs,recorded.OutputRange.DiscoveredInputs);
        testCase.verifyTrue(all(result.OutputRange.SettlingChecks.Passed));
        testCase.verifyNotEmpty(result.ElectricalContext);
        testCase.verifyEqual(cfg.outputs(2).signalRole,config.OutputSignalRole.Auxiliary);
        testCase.verifyNotEmpty(result.Repeatability.Diagnostics.RunTable);
        testCase.verifyNotEmpty(result.PoweredRepeatability.Diagnostics.RunTable);
        end
            function raw=replay(runCfg,protocol,commands,name)
                calls=calls+1;
                testCase.assertLessThanOrEqual(calls,numel(runs));
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,runCfg.mcu.sampleRateHz,name);
            end
            function raw=replay_interactive(~,liveProtocol,initial,~,~,~,observe,~,name,~,optionName,closeOnStop)
                calls=calls+1;
                testCase.assertEqual(optionName,"CloseOnStop");
                testCase.assertTrue(closeOnStop);
                source=recorded.RawRuns.OutputRange{1};
                testCase.assertEqual(double(initial),double(source.u(1,:)));
                for count=1:numel(source.t)
                    raw=source;
                    raw.t=source.t(1:count);raw.u=source.u(1:count,:);raw.y=source.y(1:count,:);
                    raw.requestedInput=source.requestedInput(1:count,:);
                    if observe(raw), break; end
                end
                acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,liveProtocol,cfg.mcu.sampleRateHz,name);
            end
        end

        function slowStageRetainsFixedErrorAndFastEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_open_loop.mat'));
        testCase.assertTrue(isfile(path),'Recorded accepted multi-voltage manual calibration is required.');
        saved=load(path);
        ThrustStandCalibrationValidation.require_compatible(saved,saved.cfg);
        replayMap=ThrustStandThrustMap.fit(saved.acquisitionRecords,saved.cfg);
        testCase.verifyEqual(replayMap,saved.thrustMap);
        evaluate=str2func(['@(command,voltage) ' ThrustStandThrustMap.expression(replayMap)]);
        actual=saved.mapTable;
        predicted=evaluate(actual.escPulseWidthUs,actual.busVoltageVolts)/ThrustStandThrustMap.NewtonPerGram;
        testCase.verifyLessThanOrEqual(abs(predicted-actual.thrustGrams),saved.cfg.manualThrustMap.maximumThrustErrorGrams);
        for session=1:numel(saved.acquisitionRecords)
            record=saved.acquisitionRecords{session};
            replay=ThrustStandCalibrationValidation.assess_repeatability(record);
            testCase.verifyTrue(replay.Passed);
            testCase.verifyEqual(replay,record.Repeatability);
        end
        for session=1:numel(saved.verificationRecords)
            record=saved.verificationRecords{session};
            checks=ThrustStandMapVerification.prediction_checks(saved.acquisitionRecords{1},replayMap,record.Acquisition);
            testCase.verifyEqual(checks,record.Checks);
            testCase.verifyLessThanOrEqual(checks.ErrorGrams,checks.AllowedErrorGrams);
        end
        command=replayMap.CommandBoundsUs(2);
        outside=ppval(replayMap.Slices(1).VoltageCurve,command)-diff(replayMap.RequestedVoltageRangeVolts);
        testCase.verifyError(@()ThrustStandThrustMap.evaluate(command,outside,replayMap),'ThrustMap:VoltageOutsideCalibration');
        testCase.verifyFalse(saved.thrustMapValidation.ScaleAccuracyEstablished);
        end

        function voltagePlanUsesRequestedRangeAndRejectsSingleSupplyEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','thrust_stand','config.json'));
        plan=ThrustStandCalibrationValidation.supply_plan(cfg);
        testCase.verifyEqual(plan.CalibrationVoltages([1 end]),cfg.manualThrustMap.voltageRangeVolts(:).');
        testCase.verifyEqual(plan.VerificationVoltages,(plan.CalibrationVoltages(1:end-1)+plan.CalibrationVoltages(2:end))/2);
        testCase.verifyFalse(any(ismember(plan.CalibrationVoltages,plan.VerificationVoltages)));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded single-supply electrical evidence is required.');
        saved=load(path);
        testCase.verifyError(@()ThrustStandCalibrationValidation.require_fast(saved,cfg),'ThrustStand:VoltageQualificationRequired');
        end

        function activeDatasetPreservesRecordedElectricalChannels(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat'));
        testCase.assertTrue(isfile(path),'Recorded aeropendulum electrical acquisition is required.');
        saved=load(path,'cfg','identification');
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
        testCase.assertEqual(string({saved.cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            saved.cfg.outputs(index).signalType=current.outputs(index).signalType;
            saved.cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        data=saved.identification;
        raw=data.RawRuns{1};
        roles=[saved.cfg.outputs.signalRole];
        testCase.assertEqual(nnz(roles==config.OutputSignalRole.Disturbance),1);
        testCase.assertEqual(nnz(roles==config.OutputSignalRole.Auxiliary),1);
        first=getexp(data.Training,1);
        testCase.assertEqual(size(first.InputData,2),2,'A current two-input acquisition is required.');
        testCase.assertEqual(size(first.OutputData,2),2,'A current angle/current acquisition is required.');
        testCase.verifyEqual(first.InputData(:,1),double(raw.u)-saved.cfg.actuators(1).lowerLimit);
        testCase.verifyEqual(first.InputData(:,2),double(raw.y(:,roles==config.OutputSignalRole.Disturbance)));
        testCase.verifyEqual(first.OutputData(:,2),double(raw.y(:,roles==config.OutputSignalRole.Auxiliary)));
        testCase.verifyEqual(first.OutputData(:,1),unwrap(double(raw.y(:,1)))- ...
            data.EquilibriumMap.BaselinePitchRadians);
        testCase.verifyEqual(signals.RunData.model_inputs(raw,saved.cfg), ...
            [double(raw.u),double(raw.y(:,roles==config.OutputSignalRole.Disturbance))]);
        testCase.verifyEqual(signals.RunData.model_outputs(raw,saved.cfg), ...
            double(raw.y(:,[1,find(roles==config.OutputSignalRole.Auxiliary)])));
        testCase.verifyEqual(config.SignalConfig.operational_output_indices(saved.cfg),1);
        end

        function nativeNonlinearModelUsesMeasuredPathDelays(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat'));
        testCase.assertTrue(isfile(path),'Recorded nonlinear identification evidence is required.');
        saved=load(path,'best_model','modelFit');
        model=saved.best_model;fit=saved.modelFit;
        testCase.verifyClass(model,'idnlarx');
        testCase.verifyEqual(size(model),[2 2]);
        testCase.verifyEqual(model.InputName,{'escPulseWidthAboveMotorOff';'busVoltageVolts'});
        testCase.verifyEqual(model.OutputName,{'angleFromHanging';'currentMilliamps'});
        expected=model_fitting.InputDelaySearch.channel_candidates(fit.DelaySearch.Evidence.Samples,2,2);
        for index=1:numel(expected)
            testCase.verifyTrue(any(cellfun(@(matrix)isequal(matrix,expected{index}),fit.DelaySearch.Matrices)));
        end
        testCase.verifySubstring(fit.DelaySearch.Source,'Full nonlinear simulation');
        testCase.verifySubstring(fit.DelaySearch.Evidence.Source,'Nonlinear powered-step delay profile');
        testCase.verifyEqual(fit.DelaySearch.SelectedInputOutputSamples,model.UserData.InputOutputDelaySamples);
        testCase.verifyFalse(any(model.OutputFcn(1).LinearFcn.Free(1:3)));
        testCase.verifyTrue(fit.TestMetrics.Available);
        testCase.verifyGreaterThanOrEqual(fit.TestMetrics.MinimumFitPercent,fit.Settings.MinimumValidationFitPercent);
        end

        function poweredProbeFitsTheRecordedNonlinearResponse(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat'));
        testCase.assertTrue(isfile(path),'Recorded nonlinear powered-step and ringdown evidence is required.');
        saved=load(path,'cfg','stepDataset','mechanics');
        data=saved.stepDataset;
        fitted=AeropendulumStepResponseFitter(saved.cfg,saved.mechanics).run( ...
            data);
        testCase.verifyClass(fitted.Model,'struct');
        testCase.verifySubstring(fitted.ModelName,'Nonlinear');
        testCase.verifyGreaterThanOrEqual(fitted.FitQuality.RSquared,saved.cfg.validation.stepResponse.minimumRSquared);
        testCase.verifyLessThanOrEqual(fitted.FitQuality.NormalizedRmse,saved.cfg.validation.stepResponse.maximumNormalizedRmse);
        testCase.verifyEqual(fitted.Model.Mechanics,saved.mechanics);
        testCase.verifyEqual(fitted.Model.InputDelay,fitted.InputDelay);
        end

        function passiveCertificateStatesItsModelAndDomain(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_validation.mat'));
        testCase.assertTrue(isfile(path),'Recorded nonlinear passive-mechanics evidence is required.');
        saved=load(path,'aeropendulumValidation');mechanics=saved.aeropendulumValidation.SystemDynamics.Model.Mechanics;
        testCase.assertTrue(mechanics.Accepted);
        testCase.verifyGreaterThan(mechanics.DampingPerSecond,0);
        testCase.verifyGreaterThan(mechanics.GravityPerSecondSquared,0);
        certificate=mechanics.PassiveStability;
        testCase.verifyTrue(certificate.AsymptoticStabilityCertified);
        testCase.verifyEqual(certificate.EnergyUpperBound,2*mechanics.GravityPerSecondSquared);
        testCase.verifySubstring(certificate.Scope,'passive ODE only');
        testCase.verifySubstring(certificate.Scope,'not the powered NLARX');
        end

        function staticReadingUsesOnlyItsRecordedSettledInterval(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_open_loop.mat'));
        testCase.assertTrue(isfile(path),'Recorded thrust and electrical calibration is required.');
        saved=load(path,'acquisitionRecords');
        testCase.assertNumElements(saved.acquisitionRecords,ThrustStandCalibrationValidation.CalibrationSupplyCount);
        for session=1:numel(saved.acquisitionRecords)
        record=saved.acquisitionRecords{session};
        testCase.assertNotEmpty(record,'Every voltage session needs real manual capture evidence.');
        for index=1:numel(record.Attempts)
            attempt=record.Attempts{index};
            if ~attempt.Accepted, continue; end
            summary=ThrustStandCalibrationAcquisition.settled_electrical_summary( ...
                record.ElectricalTelemetry,attempt.CommandUs,attempt.SettledAtSeconds, ...
                attempt.ReadingTimesSeconds,record.Config,record.FastValidation);
            samples=record.ElectricalTelemetry(summary.FirstSampleIndex:summary.LastSampleIndex,:);
            testCase.verifyEqual(summary,attempt.Electrical);
            testCase.verifyEqual(attempt.BusVoltageVolts,mean(samples.BusVoltageVolts));
            testCase.verifyEqual(attempt.CurrentMilliamps,mean(samples.CurrentMilliamps));
            testCase.verifyGreaterThanOrEqual(samples.TimeSeconds,attempt.SettledAtSeconds);
            testCase.verifyLessThanOrEqual(samples.TimeSeconds,attempt.ReadingTimesSeconds);
            testCase.verifyEqual(samples.EscPulseWidthUs,repmat(attempt.CommandUs,height(samples),1));
        end
        testCase.verifyNotEmpty(record.PairedReadings);
        end
        end
    end
end
