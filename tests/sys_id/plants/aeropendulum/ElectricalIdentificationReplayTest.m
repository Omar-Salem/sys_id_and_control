classdef ElectricalIdentificationReplayTest < matlab.unittest.TestCase
    methods (Test)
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
        motor=config.ProjectConfig.build_cfg(fullfile(root,'firmware','plants','dc_motor','config.json'));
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

        function stagedFastValidationReplaysRecordedVerdict(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','thrust_stand','thrust_stand_validation.mat');
        testCase.assertTrue(isfile(path),'Recorded staged fast validation is required.');
        saved=load(path,'cfg','fastValidation');recorded=saved.fastValidation;cfg=saved.cfg;
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability','OutputRange'};
        runs=cell(0,1);
        for stage=1:numel(stages)
            runs=[runs;recorded.RawRuns.(stages{stage})(:)]; %#ok<AGROW>
        end
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        sanity=OutputSanityAnalysis(cfg).plan();
        policies=struct('SystemDynamicsInput',max(sanity.InputLevels),'Fitter',FopdtStepResponseFitter(), ...
            'NoiseProfile',NoiseProfilePolicy(),'OutputRange',OutputRangePolicy(), ...
            'Repeatability',TwoToneRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
                signals.ActuatorInput.lower_limit(cfg.actuators)), ...
            'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
        options=struct('ActuatorIndices',1,'Label',recorded.Label,'ThrowOnFailure',false);
        calls=0;
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,policies,@replay,options);
        result=ThrustStandCalibrationValidation.finalize_fast(result,cfg);
        testCase.verifyEqual(result.Passed,recorded.Passed);
        testCase.verifyEqual(result.Failure,recorded.Failure);
        testCase.verifyEqual(calls,numel(runs));
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
        testCase.verifyEqual(result.NoiseProfile.Checks,recorded.NoiseProfile.Checks);
        testCase.verifyEqual(result.OutputRange,recorded.OutputRange);
        testCase.verifyEqual(result.ElectricalContext,recorded.ElectricalContext);
        testCase.verifyEqual(cfg.outputs(2).signalRole,config.OutputSignalRole.Auxiliary);
        if result.Failure.Stage == "Repeatability"
            testCase.verifyNotEmpty(result.Repeatability.Diagnostics.RunTable);
            testCase.verifyEqual(numel(result.Repeatability.RawRuns), ...
                numel(recorded.RawRuns.Repeatability));
        end
            function raw=replay(runCfg,protocol,commands,name)
                calls=calls+1;
                testCase.assertLessThanOrEqual(calls,numel(runs));
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,runCfg.mcu.sampleRateHz,name);
            end
        end

        function slowStageRetainsFixedErrorAndFastEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','thrust_stand','thrust_stand_open_loop.mat');
        testCase.assertTrue(isfile(path),'Recorded accepted slow manual calibration is required.');
        saved=load(path);
        ThrustStandCalibrationValidation.require_compatible(saved,saved.cfg);
        replay=ThrustStandCalibrationValidation.assess_repeatability(saved.acquisitionRecord);
        testCase.verifyTrue(replay.Passed);
        testCase.verifyEqual(replay,saved.acquisitionRecord.Repeatability);
        testCase.verifyEqual(saved.verificationRecord.Checks.AllowedErrorGrams, ...
            repmat(saved.cfg.manualThrustMap.maximumThrustErrorGrams,height(saved.verificationRecord.Checks),1));
        testCase.verifyLessThanOrEqual(saved.verificationRecord.Checks.ErrorGrams, ...
            saved.verificationRecord.Checks.AllowedErrorGrams);
        testCase.verifyFalse(saved.thrustMapValidation.ScaleAccuracyEstablished);
        end

        function activeDatasetPreservesRecordedElectricalChannels(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat');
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
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat');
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
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat');
        testCase.assertTrue(isfile(path),'Recorded nonlinear powered-step and ringdown evidence is required.');
        saved=load(path,'cfg','stepDataset','mechanics');
        data=saved.stepDataset;timing=data.InputTiming;
        fitted=AeropendulumStepResponseFitter(saved.cfg,saved.mechanics).run( ...
            data.RawRun,data.CommandDelta,timing.StepStartTimeSeconds, ...
            timing.StepDurationSeconds,data.SampleTimeSeconds);
        testCase.verifyClass(fitted.Model,'struct');
        testCase.verifySubstring(fitted.ModelName,'Nonlinear');
        testCase.verifyGreaterThanOrEqual(fitted.FitQuality.RSquared,saved.cfg.validation.stepResponse.minimumRSquared);
        testCase.verifyLessThanOrEqual(fitted.FitQuality.NormalizedRmse,saved.cfg.validation.stepResponse.maximumNormalizedRmse);
        testCase.verifyEqual(fitted.Model.Mechanics,saved.mechanics);
        testCase.verifyEqual(fitted.Model.InputDelay,fitted.InputDelay);
        end

        function passiveCertificateStatesItsModelAndDomain(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_ringdown_results.mat');
        testCase.assertTrue(isfile(path),'Recorded nonlinear passive-mechanics evidence is required.');
        saved=load(path,'mechanics');mechanics=saved.mechanics;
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
        path=fullfile(root,'sys_id','plants','thrust_stand','thrust_stand_open_loop_acquisition.mat');
        testCase.assertTrue(isfile(path),'Recorded thrust and electrical calibration is required.');
        saved=load(path,'acquisitionRecord');record=saved.acquisitionRecord;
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
