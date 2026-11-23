clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);
    restGuard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds);
    readFromRest = @(runCfg, runProtocol, input, runName) ...
        restGuard.acquire(runCfg, runProtocol, input, runName);
    settings = cfg.identification.modelSelection;
    thrustMapPath=fullfile(fileparts(plantRoot),'thrust_stand','static_thrust_map.mat');
    thrustCalibration=load(thrustMapPath,'thrustMapFitNewton','thrustMapValidation','deadbandUpperCommandUs');
    assert(thrustCalibration.thrustMapValidation.Passed,'Aeropendulum:ThrustMapValidation', ...
        'Complete and validate the thrust-stand static map before pendulum acquisition.');
    thrustMapNewton=thrustCalibration.thrustMapFitNewton;
    commandLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
    AeropendulumPhysicsNlarx.thrust_values(commandLimits,thrustMapNewton);
    assert(ppval(thrustMapNewton,commandLimits(1))==0,'Aeropendulum:MotorOffThrust', ...
        'The calibrated map must measure zero thrust at the pendulum motor-off command.');

    modelThrustMap=thrustMapNewton;
    modelThrustMap.breaks=modelThrustMap.breaks-commandLimits(1);
    AeropendulumPhysicsNlarx.thrust_values(commandLimits-commandLimits(1),modelThrustMap);

    % Validate search settings and available estimator interfaces before hardware use.
    preflightNormalization = struct('Mechanics',struct(),'MotorOffCommandUs',0, ...
        'CommandSpanUs',diff(commandLimits),'ThrustMapNewton',modelThrustMap);
    AeropendulumModelCandidates.candidates(settings, 0, preflightNormalization);
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings");

    %% Stage 0: motor-off discovery, guided releases and validated passive mechanics.
    [ringdownTrials,mechanics]=AeropendulumRingdown.run(cfg,protocol,outputDirectory, ...
        @acquisition.Firmware.read_interactive_hardware_run,@(prompt) input(prompt,'s'));
    save(outputPath,'ringdownTrials','mechanics','-append');
    fprintf('Ringdown mechanics: damping/inertia %.5g 1/s, gravity/inertia %.5g 1/s^2.\n', ...
        mechanics.DampingPerSecond,mechanics.GravityPerSecondSquared);
    fprintf('Ringdown mechanical validation PASSED for all training and held-out releases.\n');
    %% Stage 1: incremental protected powered steps from hanging rest.
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, AeropendulumStepResponseFitter(cfg));
    [stepDataset,systemDynamics]=AeropendulumEquilibriumAcquisition.fit_step( ...
        cfg,protocol,restGuard,outputPath, ...
        @acquisition.Firmware.read_interactive_hardware_run,@(dataset) dynamicsAnalysis.run(dataset),thrustCalibration.deadbandUpperCommandUs);
    stepCommandUs=stepDataset.StepCommand;
    baselineAngleRadians=restGuard.BaselineOutput;
    save(outputPath,'stepDataset','systemDynamics','stepCommandUs','baselineAngleRadians','-append');

    attempts=stepDataset.DiscoveryAttempts;
    firstResponse=find(cellfun(@(attempt) ~attempt.NoMovement,attempts),1);
    firstResponseCommandUs=attempts{firstResponse}.StepCommandUs;
    margin=cfg.identification.minimumPoweredCommandMarginUs;
    validateattributes(margin,{'numeric'},{'scalar','integer','positive','finite'});
    deadzoneCommandUs=firstResponseCommandUs+margin;
    limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
    assert(deadzoneCommandUs<limits(2),'Aeropendulum:DeadzoneCommandRange', ...
        'First measurable response plus margin must leave powered command coverage.');
    deadzone=struct('OnsetBoundsUs',repmat(deadzoneCommandUs,1,2), ...
        'FirstResponseCommandUs',firstResponseCommandUs,'MarginUs',margin, ...
        'Source',"Stage 1 first measurable arm response plus configured margin");
    firstPoweredCommand = deadzoneCommandUs;
    save(outputPath,'deadzone','firstPoweredCommand','-append');
    fprintf('Deadzone command: first measurable response %.0f + %.0f us margin = %.0f us. Mapping floor: %.0f us.\n', ...
        firstResponseCommandUs,margin,deadzoneCommandUs,firstPoweredCommand);

    %% Equilibrium coverage for identification, timed from the accepted arm-plus-actuator fit.
    restGuard.wait(cfg,protocol);
    equilibriumMapPath=fullfile(outputDirectory,"aeropendulum_equilibrium_map_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    plan=AeropendulumEquilibriumAcquisition.plan(cfg,systemDynamics,firstPoweredCommand);
    save(equilibriumMapPath,'cfg','systemDynamics','plan');
    [rawRun,plan,acquisitionStatus]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,systemDynamics);
    save(equilibriumMapPath,'rawRun','plan','acquisitionStatus','-append');
    assert(~acquisitionStatus.AngleLimitReached,'EquilibriumMap:AngleLimit', ...
        'Mapping stopped at motor-off: %s. Evidence saved.',acquisitionStatus.Reason);
    equilibriumMap=AeropendulumEquilibriumMap.analyze(cfg,plan,rawRun);
    stablePowered=equilibriumMap.Holds.Direction=="Ascending" & equilibriumMap.Holds.Stable;
    assert(any(stablePowered),'EquilibriumMap:NoStablePoweredCoverage', ...
        'No stable hold above the powered floor; do not lower the floor automatically.');
    equilibriumEvidence=struct('rawRun',rawRun,'plan',plan,'Result',equilibriumMap);
    save(equilibriumMapPath,'equilibriumMap','-append');
    save(outputPath,'equilibriumMap','equilibriumMapPath','-append');

    fprintf('Paired local-dynamics probes disabled; proceeding to identification.\n');

    %% Stage 3: acquire mapped identification experiments.
    identificationPolicy=AeropendulumIdentificationPolicy( ...
        equilibriumMap,cfg.safeStep.maximumExcursionFromHangingDegrees);
    captures=cell(0,1);
    save(outputPath,'captures','-append');
    identificationAcquirer=IdentificationDataAcquirer( ...
        identificationPolicy,cfg,protocol,systemDynamics,readFromRest, ...
        @(rawRun) AeropendulumIdentificationDataset.record_capture(outputPath,rawRun));
    identification=identificationAcquirer.run();
    savedCaptures=load(outputPath,'captures');
    identification=AeropendulumIdentificationDataset.prepare( ...
        cfg,equilibriumEvidence,identification,savedCaptures.captures);
    save(outputPath, "identification", "-append");

    %% Stage 4: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richnessIdentification = AeropendulumIdentificationDataset.richness_data(identification);
    fprintf('Richness checks use excitation only; motor-off baseline, preparation and calibration ramp are excluded.\n');
    richness = richnessAnalysis.run(richnessIdentification, systemDynamics);
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    save(outputPath, "richness", "-append");
    DataRichnessAnalysis.require_usable(richness);
    estimated_order = richness.EstimatedOrder;

    %% Stage 5: fit and rank nonlinear model candidates.
    sampleRateAudit=SampleRateAudit(cfg,systemDynamics).run();
    fittingFactor=max(1,floor(cfg.mcu.sampleRateHz/sampleRateAudit.Metrics.RecommendedSampleRateHz));
    training=AeropendulumIdentificationDataset.decimate(identification.Training,fittingFactor);
    validation=AeropendulumIdentificationDataset.decimate(identification.Validation,fittingFactor);
    test=AeropendulumIdentificationDataset.decimate(identification.Test,fittingFactor);
    fittingData=struct('Training',training,'Validation',validation,'Test',test, ...
        'DecimationFactor',fittingFactor,'LoggingSampleRateHz',cfg.mcu.sampleRateHz);
    save(outputPath,'fittingData','sampleRateAudit','-append');
    fprintf('Fitting at %.2f Hz; logging at %.2f Hz; filtered output anti-aliased before decimation.\n', ...
        cfg.mcu.sampleRateHz/fittingFactor,cfg.mcu.sampleRateHz);
    % Identification commands are relative to motor-off; preserve the calibrated shape.
    assert(identification.Coordinates.InputOffsetUs==commandLimits(1), ...
        'Aeropendulum:ModelInputCoordinates','Identification and thrust-map motor-off coordinates must agree.');
    modelData = struct("Mechanics",mechanics,"MotorOffCommandUs", 0, ...
        "CommandSpanUs", diff(identification.CommandLimits),"ThrustMapNewton",modelThrustMap);
    firstTrainingExperiment = getexp(training,1);
    delaySampleTimeSeconds = firstTrainingExperiment.Ts;
    delaySamples=max(0,round(systemDynamics.InputDelayLowerConfidence/delaySampleTimeSeconds)): ...
        max(0,round(systemDynamics.InputDelayUpperConfidence/delaySampleTimeSeconds));
    delayEvidence=struct('Samples',delaySamples,'Source',"Startup-fit confidence interval quantized to fitting sample time");
    fprintf('Delay search: probe %.4f s; %.0f%% probe CI %.4f to %.4f s; measurement-guided sample delays %s (%d candidates per structure).\n', ...
        systemDynamics.InputDelay, 100*systemDynamics.ConfidenceLevel, ...
        systemDynamics.InputDelayLowerConfidence, systemDynamics.InputDelayUpperConfidence, ...
        mat2str(delaySamples), numel(delaySamples));
    modelFitter = model_fitting.non_linear.NonlinearModelComparison();
    selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
        'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
    signature = struct('Training', training, 'Validation', validation, 'Config', cfg, ...
        'Dynamics', systemDynamics, 'ModelData', modelData, 'Settings', settings, ...
        'Sources', {AeropendulumModelCandidates.fitting_sources()});
    specifications=AeropendulumModelCandidates.candidates(settings,delaySamples,modelData);
    [outcomes,executionMode]=fit_checkpointed_round( ...
        plantRoot,signature,specifications,1,training,validation,selectionSettings);
    modelFit=modelFitter.select(outcomes,validation,test,selectionSettings,executionMode);
    selected=find(string({specifications.Name})==modelFit.BestCandidate.Name,1);
    modelFit.DelaySearch=struct('Samples',delaySamples, ...
        'SelectedSamples',specifications(selected).InputDelaySamples, ...
        'AtBoundary',ismember(specifications(selected).InputDelaySamples,delaySamples([1 end])));
    modelFit.DelaySearch.Evidence = delayEvidence;
    modelFit.DelaySearch.SampleTimeSeconds = delaySampleTimeSeconds;
    modelFit.DelaySearch.StepDelaySeconds = systemDynamics.InputDelay;
    modelFit.DelaySearch.ConfidenceLevel = systemDynamics.ConfidenceLevel;
    modelFit.DelaySearch.LowerConfidenceSeconds = systemDynamics.InputDelayLowerConfidence;
    modelFit.DelaySearch.UpperConfidenceSeconds = systemDynamics.InputDelayUpperConfidence;
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;
    [~,originalValidationFit]=AeropendulumIdentificationDataset.replay_original_rate( ...
        best_model,identification.Validation,validation);
    modelFit.OriginalRateValidationFit=originalValidationFit;
    save(outputPath,"best_model","modelData","modelFit",'-append');
    assert(all(originalValidationFit>=settings.minimumValidationFitPercent), ...
        'Aeropendulum:OriginalRateValidationFit','Original-rate validation failed the %.2f%% minimum.', ...
        settings.minimumValidationFitPercent);

    % Plot independent test diagnostics for the selected model without refitting.
    comparisonOptions = compareOptions("InitialCondition", "z");
    [prediction,testFit]=AeropendulumIdentificationDataset.replay_original_rate( ...
        best_model,identification.Test,test);
    fprintf('Original-rate saved test fits (%%): %s\n',mat2str(testFit,4));
    save(outputPath, "prediction", "testFit", "-append");
    figure("Name", "Aeropendulum nonlinear test response");
    compare(test, best_model, comparisonOptions);
    figure("Name", "Aeropendulum nonlinear test residuals");
    resid(test, best_model);

    % A single retained structure cannot establish model-family uncertainty.
    fprintf('Model-family uncertainty unavailable: only one model family is fitted.\n');

    fprintf("Saved nonlinear model and measured coverage to %s\n", outputPath);
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "failed");
    rethrow(scriptError);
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


function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end
