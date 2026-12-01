classdef AeropendulumIdentificationWorkflow < handle
    % Plant experiments and nonlinear implementation of the shared lifecycle.
    properties (Constant)
        ValidationResultVariable = "aeropendulumValidation"
        ControlImplemented = false
    end
    properties (Access=private)
        PlantRoot
        RestGuard
    end
    methods
        function obj = AeropendulumIdentificationWorkflow(plantRoot)
        obj.PlantRoot = plantRoot;
        end

        function policy = validation_repeatability_policy(~,cfg,result)
        policy = AeropendulumIdentificationPolicy(result.OutputSanity.EquilibriumMap, ...
            cfg.safeStep.maximumExcursionFromHangingDegrees);
        end

        function fields = characterize(obj,state,io)
        cfg = state.cfg; protocol = state.protocol;
        settings = cfg.identification.modelSelection;
        outputPath = io.EvidencePath; outputDirectory = io.DataRoot;
        obj.RestGuard = AeropendulumBaselineGuard( ...
            deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees), ...
            cfg.validation.movementDiscovery.maximumRestWaitSeconds,io.Acquire);
        thrustMapPath=fullfile(fileparts(obj.PlantRoot),'thrust_stand','data','thrust_stand_open_loop.mat');
        thrustCalibration=load(thrustMapPath,'thrustMap','thrustMapValidation','deadbandUpperCommandUs','mapTable','cfg','fastEvidence','acquisitionRecords','verificationRecords');
        ThrustStandCalibrationValidation.require_compatible(thrustCalibration,cfg);
        thrustMapNewton=thrustCalibration.thrustMap;
        commandLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        ThrustStandThrustMap.evaluate(commandLimits,thrustMapNewton.RequestedVoltageRangeVolts,thrustMapNewton);
        assert(all(ThrustStandThrustMap.evaluate(commandLimits(1),thrustMapNewton.RequestedVoltageRangeVolts,thrustMapNewton)==0),'Aeropendulum:MotorOffThrust', ...
            'The calibrated map must measure zero thrust at the pendulum motor-off command.');

        modelThrustMap=ThrustStandThrustMap.shift_commands(thrustMapNewton,commandLimits(1));
        ThrustStandThrustMap.evaluate(commandLimits-commandLimits(1),modelThrustMap.RequestedVoltageRangeVolts,modelThrustMap);

        io.Save(struct('settings',settings,'thrustCalibration',thrustCalibration));
        %% Stage 0: motor-off discovery, guided releases and validated passive mechanics.
        [ringdownTrials,mechanics]=AeropendulumRingdown.run(cfg,protocol,outputDirectory, ...
            io.ReadInteractive,@(prompt) input(prompt,'s'));
        io.Save(struct('ringdownTrials',ringdownTrials,'mechanics',mechanics));
        fprintf('Ringdown mechanics: damping/inertia %.5g 1/s, gravity/inertia %.5g 1/s^2.\n', ...
            mechanics.DampingPerSecond,mechanics.GravityPerSecondSquared);
        fprintf('Ringdown mechanical validation PASSED for all training and held-out releases.\n');
        %% Stage 1: incremental protected powered steps from hanging rest.
        dynamicsAnalysis = SystemDynamicsAnalysis(cfg, @(dataset) AeropendulumStepResponseFitter(cfg,mechanics).run(dataset));
        [stepDataset,systemDynamics]=AeropendulumEquilibriumAcquisition.fit_step( ...
            cfg,protocol,obj.RestGuard,outputPath, ...
            io.ReadInteractive,@(dataset) dynamicsAnalysis.run(dataset),thrustCalibration.deadbandUpperCommandUs);
        ThrustStandCalibrationValidation.require_supply_coverage(stepDataset.RawRun,cfg,thrustCalibration.thrustMapValidation);
        stepCommandUs=stepDataset.StepCommand;
        baselineAngleRadians=obj.RestGuard.BaselineOutput;
        io.Save(struct('stepDataset',stepDataset,'systemDynamics',systemDynamics, ...
            'stepCommandUs',stepCommandUs,'baselineAngleRadians',baselineAngleRadians));

        firstPoweredCommand=stepCommandUs;
        io.Save(struct('firstPoweredCommand',firstPoweredCommand));
        fprintf('Equilibrium mapping starts at the accepted dynamics command: %.0f us.\n',firstPoweredCommand);

        %% Equilibrium coverage for identification, timed from the accepted arm-plus-actuator fit.
        obj.RestGuard.wait(cfg,protocol);
        equilibriumMapPath=fullfile(outputDirectory,"aeropendulum_equilibrium_map_"+ ...
            string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
        plan=AeropendulumEquilibriumAcquisition.plan(cfg,systemDynamics,firstPoweredCommand);
        save(equilibriumMapPath,'cfg','systemDynamics','plan');
        [rawRun,plan,acquisitionStatus]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,systemDynamics,io.ReadInteractive);
        save(equilibriumMapPath,'rawRun','plan','acquisitionStatus','-append');
        assert(~acquisitionStatus.AngleLimitReached,'EquilibriumMap:AngleLimit', ...
            'Mapping stopped at motor-off: %s. Evidence saved.',acquisitionStatus.Reason);
        ThrustStandCalibrationValidation.require_supply_coverage(rawRun,cfg,thrustCalibration.thrustMapValidation);
        equilibriumMap=AeropendulumEquilibriumMap.analyze(cfg,plan,rawRun);
        stablePowered=equilibriumMap.Holds.Direction=="Ascending" & equilibriumMap.Holds.Stable;
        assert(any(stablePowered),'EquilibriumMap:NoStablePoweredCoverage', ...
            'No stable hold above the powered floor; do not lower the floor automatically.');
        equilibriumEvidence=struct('rawRun',rawRun,'plan',plan,'Result',equilibriumMap);
        save(equilibriumMapPath,'equilibriumMap','-append');
        io.Save(struct('equilibriumMap',equilibriumMap,'equilibriumMapPath',equilibriumMapPath));

        fprintf('Paired local-dynamics probes disabled; proceeding to identification.\n');

        fields = struct('thrustCalibration',thrustCalibration,'modelThrustMap',modelThrustMap, ...
            'mechanics',mechanics,'ringdownTrials',ringdownTrials,'systemDynamics',systemDynamics, ...
            'stepDataset',stepDataset,'stepCommandUs',stepCommandUs, ...
            'baselineAngleRadians',baselineAngleRadians,'firstPoweredCommand',firstPoweredCommand, ...
            'equilibriumMap',equilibriumMap,'equilibriumMapPath',equilibriumMapPath, ...
            'equilibriumEvidence',equilibriumEvidence);
        end

        function fields = acquire(obj,state,io)
        cfg = state.cfg; protocol = state.protocol;
        identificationPolicy=AeropendulumIdentificationPolicy( ...
            state.equilibriumMap,cfg.safeStep.maximumExcursionFromHangingDegrees);
        captures=cell(0,1);
        io.Save(struct('captures',{captures}));
        identificationAcquirer=IdentificationDataAcquirer( ...
            identificationPolicy,cfg,protocol,state.systemDynamics,@(runCfg,runProtocol,input,name) obj.RestGuard.acquire(runCfg,runProtocol,input,name), ...
            @record_capture);
        identification=identificationAcquirer.run();
        for capture=1:numel(captures)
            ThrustStandCalibrationValidation.require_supply_coverage(captures{capture},cfg,state.thrustCalibration.thrustMapValidation);
        end
        identification=AeropendulumIdentificationDataset.prepare( ...
            cfg,state.equilibriumEvidence,identification,captures);
        fields = struct('identification',identification,'captures',{captures});


            function record_capture(raw)
                captures{end+1,1} = raw;
                io.Save(struct('captures',{captures}));
            end
        end

        function fields = richness(~,state,io)
        cfg = state.cfg;
        richnessAnalysis = DataRichnessAnalysis();
        richnessIdentification = AeropendulumIdentificationDataset.richness_data(state.identification);
        fprintf('Richness checks use excitation only; motor-off baseline, preparation and calibration ramp are excluded.\n');
        history=max(3,ceil(state.systemDynamics.InputDelayUpperConfidence*cfg.mcu.sampleRateHz)+1);
        richness=richnessAnalysis.assess_inputs(richnessIdentification,2*history);
        io.Save(struct('richness',richness));
        DataRichnessAnalysis.require_usable(richness);

        fields = struct('richness',richness);
        end

        function fields = fit(obj,state,io)
        cfg = state.cfg;
        settings = cfg.identification.modelSelection;
        identification = state.identification;
        systemDynamics = state.systemDynamics;
        mechanics = state.mechanics;
        modelThrustMap = state.modelThrustMap;
        commandLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        training=identification.Training;
        validation=identification.Validation;
        test=identification.Test;
        fittingData=struct('Training',training,'Validation',validation,'Test',test, ...
            'LoggingSampleRateHz',cfg.mcu.sampleRateHz);
        io.Save(struct('fittingData',fittingData));
        fprintf('Fitting all measured channels at their recorded sample rate %.2f Hz.\n',cfg.mcu.sampleRateHz);
        % Identification commands are relative to motor-off; preserve the calibrated shape.
        assert(identification.Coordinates.InputOffsetUs==commandLimits(1), ...
            'Aeropendulum:ModelInputCoordinates','Identification and thrust-map motor-off coordinates must agree.');
        modelData = struct("Mechanics",mechanics,"MotorOffCommandUs", 0, ...
            "CommandSpanUs", diff(identification.CommandLimits),"ThrustMapNewton",modelThrustMap);
        measuredInputs=vertcat(training.InputData{:});
        modelData.BusVoltageReferenceVolts=mean(measuredInputs(:,2));
        modelData.BusVoltageScaleVolts=diff(modelThrustMap.RequestedVoltageRangeVolts);
        firstTrainingExperiment = getexp(training,1);
        delaySampleTimeSeconds = firstTrainingExperiment.Ts;
        delaySamples=model_fitting.InputDelaySearch.from_dynamics(systemDynamics,delaySampleTimeSeconds);
        maximumDelay=ceil(identification.Profile.Design.MaximumDelaySeconds/delaySampleTimeSeconds);
        delaySamples=unique([0,delaySamples,maximumDelay]);
        delayEvidence=struct('Samples',delaySamples,'MaximumDelaySamples',maximumDelay, ...
            'Source',"Nonlinear powered-step delay profile; refined by nonlinear validation simulations");
        delayMatrices=model_fitting.InputDelaySearch.channel_candidates(delaySamples,2,2);
        fprintf('Measured delay search: %d input/output delay matrices per model family.\n',numel(delayMatrices));
        modelFitter = model_fitting.non_linear.NonlinearModelComparison();
        selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
            'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
        signature = struct('Training', training, 'Validation', validation, 'Config', cfg, ...
            'Dynamics', systemDynamics, 'ModelData', modelData, 'Settings', settings, ...
            'Sources', {AeropendulumModelCandidates.fitting_sources()});
        factory=@(matrices) AeropendulumModelCandidates.candidates(settings,matrices,modelData);
        execute=@(specifications,searchRound) fit_checkpointed_round( ...
            obj.PlantRoot,signature,specifications,searchRound,training,validation,selectionSettings);
        modelFit=modelFitter.search_delays(factory,delayMatrices,execute,validation,test,selectionSettings,maximumDelay);
        modelFit.DelaySearch.Evidence = delayEvidence;
        modelFit.DelaySearch.SampleTimeSeconds = delaySampleTimeSeconds;
        modelFit.DelaySearch.StepDelaySeconds = systemDynamics.InputDelay;
        modelFit.DelaySearch.ConfidenceLevel = systemDynamics.ConfidenceLevel;
        modelFit.DelaySearch.LowerConfidenceSeconds = systemDynamics.InputDelayLowerConfidence;
        modelFit.DelaySearch.UpperConfidenceSeconds = systemDynamics.InputDelayUpperConfidence;
        best_model = modelFit.BestModel;
        io.Save(struct('best_model',best_model,'modelData',modelData,'modelFit',modelFit));
        assert(modelFit.TestMetrics.Available && ...
            modelFit.TestMetrics.MinimumFitPercent>=settings.minimumValidationFitPercent, ...
            'Aeropendulum:TestFit','Independent test must pass for both angle and current.');

        % Plot independent test diagnostics for the selected model without refitting.
        comparisonOptions = compareOptions("InitialCondition", "z");
        [prediction,testFit]=compare(test,best_model,Inf,comparisonOptions);
        fprintf('Independent per-output test fits (%%):\n');disp(testFit);
        io.Save(struct('prediction',{prediction},'testFit',{testFit}));
        figure("Name", "Aeropendulum nonlinear test response");
        compare(test, best_model, Inf, comparisonOptions);
        sgtitle("Held-out test fit: selected experiment/output; validation ranking scores are reported separately");
        figure("Name", "Aeropendulum nonlinear test residuals");
        resid(test, best_model);

        fields = struct('modelFit',modelFit,'best_model',best_model,'modelData',modelData, ...
            'prediction',{prediction},'testFit',{testFit});
        end
    end
end

function [outcomes, executionMode] = fit_checkpointed_round( ...
        plantRoot, signature, specifications, searchRound, training, validation, settings)
checkpointPath = fullfile(plantRoot, 'data', ...
    sprintf('aeropendulum_candidate_checkpoint_round_%d.mat', searchRound));
signature.Names = string({specifications.Name});
checkpoint = execution.CandidateCheckpoint(checkpointPath, signature, numel(specifications));
fprintf('Delay refinement round %d; checkpoint: %s\n', searchRound, checkpointPath);
[outcomes, executionMode] = model_fitting.non_linear.NonlinearCandidateExecutor.run( ...
    specifications, training, validation, settings, true, ...
    InitialOutcomes=checkpoint.Outcomes, Completed=@(index,outcome) checkpoint.completed(index,outcome));
end


