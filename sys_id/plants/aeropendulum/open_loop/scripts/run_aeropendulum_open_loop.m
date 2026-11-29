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
    thrustMapPath=fullfile(fileparts(plantRoot),'thrust_stand','thrust_stand_open_loop.mat');
    thrustCalibration=load(thrustMapPath,'thrustMap','thrustMapValidation','deadbandUpperCommandUs','mapTable','cfg','fastEvidence','acquisitionRecords','verificationRecords');
    ThrustStandCalibrationValidation.require_compatible(thrustCalibration,cfg);
    thrustMapNewton=thrustCalibration.thrustMap;
    commandLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
    ThrustStandThrustMap.evaluate(commandLimits,thrustMapNewton.RequestedVoltageRangeVolts,thrustMapNewton);
    assert(all(ThrustStandThrustMap.evaluate(commandLimits(1),thrustMapNewton.RequestedVoltageRangeVolts,thrustMapNewton)==0),'Aeropendulum:MotorOffThrust', ...
        'The calibrated map must measure zero thrust at the pendulum motor-off command.');

    modelThrustMap=ThrustStandThrustMap.shift_commands(thrustMapNewton,commandLimits(1));
    ThrustStandThrustMap.evaluate(commandLimits-commandLimits(1),modelThrustMap.RequestedVoltageRangeVolts,modelThrustMap);

    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings","thrustCalibration");

    %% Stage 0: motor-off discovery, guided releases and validated passive mechanics.
    [ringdownTrials,mechanics]=AeropendulumRingdown.run(cfg,protocol,outputDirectory, ...
        @acquisition.Firmware.read_interactive_hardware_run,@(prompt) input(prompt,'s'));
    save(outputPath,'ringdownTrials','mechanics','-append');
    fprintf('Ringdown mechanics: damping/inertia %.5g 1/s, gravity/inertia %.5g 1/s^2.\n', ...
        mechanics.DampingPerSecond,mechanics.GravityPerSecondSquared);
    fprintf('Ringdown mechanical validation PASSED for all training and held-out releases.\n');
    %% Stage 1: incremental protected powered steps from hanging rest.
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, @(dataset) AeropendulumStepResponseFitter(cfg,mechanics).run(dataset));
    [stepDataset,systemDynamics]=AeropendulumEquilibriumAcquisition.fit_step( ...
        cfg,protocol,restGuard,outputPath, ...
        @acquisition.Firmware.read_interactive_hardware_run,@(dataset) dynamicsAnalysis.run(dataset),thrustCalibration.deadbandUpperCommandUs);
    ThrustStandCalibrationValidation.require_supply_coverage(stepDataset.RawRun,cfg,thrustCalibration.thrustMapValidation);
    stepCommandUs=stepDataset.StepCommand;
    baselineAngleRadians=restGuard.BaselineOutput;
    save(outputPath,'stepDataset','systemDynamics','stepCommandUs','baselineAngleRadians','-append');

    firstPoweredCommand=stepCommandUs;
    save(outputPath,'firstPoweredCommand','-append');
    fprintf('Equilibrium mapping starts at the accepted dynamics command: %.0f us.\n',firstPoweredCommand);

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
    ThrustStandCalibrationValidation.require_supply_coverage(rawRun,cfg,thrustCalibration.thrustMapValidation);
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
    for capture=1:numel(identification.RawRuns)
        ThrustStandCalibrationValidation.require_supply_coverage(identification.RawRuns{capture},cfg,thrustCalibration.thrustMapValidation);
    end
    savedCaptures=load(outputPath,'captures');
    identification=AeropendulumIdentificationDataset.prepare( ...
        cfg,equilibriumEvidence,identification,savedCaptures.captures);
    save(outputPath, "identification", "-append");

    %% Stage 4: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richnessIdentification = AeropendulumIdentificationDataset.richness_data(identification);
    fprintf('Richness checks use excitation only; motor-off baseline, preparation and calibration ramp are excluded.\n');
    history=max(3,ceil(systemDynamics.InputDelayUpperConfidence*cfg.mcu.sampleRateHz)+1);
    richness=richnessAnalysis.assess_inputs(richnessIdentification,2*history);
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    save(outputPath, "richness", "-append");
    DataRichnessAnalysis.require_usable(richness);

    %% Stage 5: fit and rank nonlinear model candidates.
    training=identification.Training;
    validation=identification.Validation;
    test=identification.Test;
    fittingData=struct('Training',training,'Validation',validation,'Test',test, ...
        'LoggingSampleRateHz',cfg.mcu.sampleRateHz);
    save(outputPath,'fittingData','-append');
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
        plantRoot,signature,specifications,searchRound,training,validation,selectionSettings);
    modelFit=modelFitter.search_delays(factory,delayMatrices,execute,validation,test,selectionSettings,maximumDelay);
    modelFit.DelaySearch.Evidence = delayEvidence;
    modelFit.DelaySearch.SampleTimeSeconds = delaySampleTimeSeconds;
    modelFit.DelaySearch.StepDelaySeconds = systemDynamics.InputDelay;
    modelFit.DelaySearch.ConfidenceLevel = systemDynamics.ConfidenceLevel;
    modelFit.DelaySearch.LowerConfidenceSeconds = systemDynamics.InputDelayLowerConfidence;
    modelFit.DelaySearch.UpperConfidenceSeconds = systemDynamics.InputDelayUpperConfidence;
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;
    save(outputPath,"best_model","modelData","modelFit",'-append');
    assert(modelFit.TestMetrics.Available && ...
        modelFit.TestMetrics.MinimumFitPercent>=settings.minimumValidationFitPercent, ...
        'Aeropendulum:TestFit','Independent test must pass for both angle and current.');

    % Plot independent test diagnostics for the selected model without refitting.
    comparisonOptions = compareOptions("InitialCondition", "z");
    [prediction,testFit]=compare(test,best_model,Inf,comparisonOptions);
    fprintf('Independent per-output test fits (%%):\n');disp(testFit);
    save(outputPath, "prediction", "testFit", "-append");
    figure("Name", "Aeropendulum nonlinear test response");
    compare(test, best_model, Inf, comparisonOptions);
    sgtitle("Held-out test fit: selected experiment/output; validation ranking scores are reported separately");
    figure("Name", "Aeropendulum nonlinear test residuals");
    resid(test, best_model);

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
