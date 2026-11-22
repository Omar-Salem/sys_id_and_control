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

    % Validate search settings and available estimator interfaces before hardware use.
    preflightNormalization = struct('Mechanics',struct(),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[0 0], ...
        'CommandSpanUs',diff(commandLimits),'ThrustMapNewton',thrustMapNewton);
    AeropendulumModelCandidates.candidates(1, settings, 0, preflightNormalization);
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

    %% Paired local probes around measured powered equilibria.
    localDynamicsPath=fullfile(outputDirectory,"aeropendulum_local_dynamics_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    save(outputPath,'localDynamicsPath','-append');
    localDynamics=AeropendulumLocalDynamics.run(cfg,protocol,equilibriumMap,systemDynamics, ...
        restGuard,localDynamicsPath,@acquisition.Firmware.read_interactive_hardware_run, ...
        @(dataset) dynamicsAnalysis.run(dataset));
    save(outputPath,'localDynamics','-append');
    assert(localDynamics.Passed,'LocalDynamics:IncompleteEnvelope', ...
        'Local dynamics coverage is incomplete. Review the saved captures and envelope report before identification.');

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
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    % Identification commands are relative to motor-off; preserve the calibrated shape.
    modelThrustMap=thrustMapNewton;
    modelThrustMap.breaks=modelThrustMap.breaks-identification.Coordinates.InputOffsetUs;
    modelData = struct("Mechanics",mechanics,"MotorOffCommandUs", 0, ...
        "DeadzoneBoundsUs", deadzone.OnsetBoundsUs-identification.Coordinates.InputOffsetUs, ...
        "CommandSpanUs", diff(identification.CommandLimits),"ThrustMapNewton",modelThrustMap);
    fprintf('Model threshold scenarios: %.0f..%.0f us above motor-off. %s\n', ...
        modelData.DeadzoneBoundsUs,deadzone.Source);
    firstTrainingExperiment = getexp(training,1);
    delaySampleTimeSeconds = firstTrainingExperiment.Ts;
    delayEvidence = model_fitting.InputDelaySearch.plan(systemDynamics, training, richness.CandidateOrders);
    delaySamples = delayEvidence.Samples;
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
    specificationFactory = @(delays) AeropendulumModelCandidates.candidates( ...
        richness.CandidateOrders, settings, delays, modelData);
    executeRound = @(specifications, searchRound) fit_checkpointed_round( ...
        plantRoot, signature, specifications, searchRound, training, validation, selectionSettings);
    modelFit = modelFitter.search_delays(specificationFactory, delaySamples, executeRound, validation, test, selectionSettings);
    trainingInputs=training.InputData;
    validationInputs=validation.InputData;
    trainingInputs=vertcat(trainingInputs{:});
    validationInputs=vertcat(validationInputs{:});
    bracket=modelData.DeadzoneBoundsUs;
    samplesInsideBracket=[nnz(trainingInputs>bracket(1) & trainingInputs<bracket(2)), ...
        nnz(validationInputs>bracket(1) & validationInputs<bracket(2))];
    acceptedThresholds=arrayfun(@(candidate) candidate.Model.UserData.DeadzoneCommandUs,modelFit.FamilyFinalists);
    modelFit.DeadzoneSensitivity=struct('RequestedBoundsUs',modelData.DeadzoneBoundsUs, ...
        'AcceptedThresholdsUs',unique(acceptedThresholds), ...
        'TrainingSamplesInsideBracket',samplesInsideBracket(1), ...
        'ValidationSamplesInsideBracket',samplesInsideBracket(2), ...
        'AllEndpointsRepresented',all(ismember(modelData.DeadzoneBoundsUs,acceptedThresholds)), ...
        'Interpretation',deadzone.Source);
    fprintf('Deadzone sensitivity: all bracket endpoints represented by eligible finalists: %d.\n', ...
        modelFit.DeadzoneSensitivity.AllEndpointsRepresented);
    fprintf('Samples strictly inside the onset bracket: training %d, validation %d; zero means onset was not directly excited.\n',samplesInsideBracket);
    modelFit.DelaySearch.Evidence = delayEvidence;
    modelFit.DelaySearch.SampleTimeSeconds = delaySampleTimeSeconds;
    modelFit.DelaySearch.StepDelaySeconds = systemDynamics.InputDelay;
    modelFit.DelaySearch.ConfidenceLevel = systemDynamics.ConfidenceLevel;
    modelFit.DelaySearch.LowerConfidenceSeconds = systemDynamics.InputDelayLowerConfidence;
    modelFit.DelaySearch.UpperConfidenceSeconds = systemDynamics.InputDelayUpperConfidence;
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;
    save(outputPath, "best_model", "modelData", "modelFit", "-append");

    % Plot independent test diagnostics for the selected model without refitting.
    comparisonOptions = compareOptions("InitialCondition", "z");
    [prediction, testFit] = compare(test, best_model, comparisonOptions);
    save(outputPath, "prediction", "testFit", "-append");
    figure("Name", "Aeropendulum nonlinear test response");
    compare(test, best_model, comparisonOptions);
    figure("Name", "Aeropendulum nonlinear test residuals");
    resid(test, best_model);

    %% Stage 6: estimate plant uncertainty across the identified frequency band.
    uncertaintyEstimator = model_fitting.non_linear.NonlinearModelUncertaintyEstimator();
    modelUncertainty = uncertaintyEstimator.run(modelFit, identification);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;
    save(outputPath, "modelUncertainty", "worst_case_relative_model_error", "-append");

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
