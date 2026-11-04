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
    % Validate search settings and available estimator interfaces before hardware use.
    preflightNormalization = struct('Mechanics',struct(),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[0 0], ...
        'CommandSpanUs',diff(signals.ActuatorInput.configured_input_limits(cfg.actuators)));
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
    %% Stage 1: incremental protected SOPDT steps from hanging rest.
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter(cfg.validation.sopdt));
    [stepDataset,systemDynamics]=AeropendulumEquilibriumAcquisition.fit_step( ...
        cfg,protocol,restGuard,outputPath, ...
        @acquisition.Firmware.read_interactive_hardware_run,@(dataset) dynamicsAnalysis.run(dataset));
    stepCommandUs=stepDataset.StepCommand;
    baselineAngleRadians=restGuard.BaselineOutput;
    save(outputPath,'stepDataset','systemDynamics','stepCommandUs','baselineAngleRadians','-append');

    %% Stage 2: DC-pattern deadzone discovery using fitted dynamics.
    deadzonePath=fullfile(outputDirectory,"aeropendulum_deadzone_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    captures=cell(0,1);
    save(deadzonePath,'cfg','systemDynamics','stepDataset','captures');
    deadzonePolicy=AeropendulumDeadzonePolicy(stepDataset, ...
        deadzonePath,restGuard,@acquisition.Firmware.read_interactive_hardware_run);
    deadzoneDiscovery=DeadzoneDiscovery(deadzonePolicy,cfg,protocol,systemDynamics, ...
        @(runCfg,runProtocol,input,name) deadzonePolicy.acquire(runCfg,runProtocol,input,name));
    deadzone=deadzoneDiscovery.run();
    onsetBrackets=zeros(numel(deadzone.Runs),2);
    for repeat=1:numel(deadzone.Runs)
        summary=deadzone.RunSummaries{repeat};
        ascending=double(summary.Input(1:summary.UpCount));
        moving=find(ascending==deadzone.Runs(repeat).UpBreakawayCommand,1);
        onsetBrackets(repeat,:)=ascending([moving-1 moving]);
    end
    deadzone.OnsetBracketsUs=onsetBrackets;
    deadzone.OnsetBoundsUs=[min(onsetBrackets(:,1)),max(onsetBrackets(:,2))];
    save(outputPath,'deadzone','deadzonePath','-append');

    %% Equilibrium coverage for identification, timed from the accepted SOPDT fit.
    restGuard.wait(cfg,protocol);
    equilibriumMapPath=fullfile(outputDirectory,"aeropendulum_equilibrium_map_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    margin=cfg.identification.minimumPoweredCommandMarginUs;
    validateattributes(margin,{'numeric'},{'scalar','integer','positive','finite'});
    measuredBoundary=max([deadzone.OnsetBoundsUs(2), ...
        [deadzone.Runs.UpBreakawayCommand],[deadzone.Runs.DownHoldCommand], ...
        [deadzone.Runs.DownDropoutCommand]]);
    firstPoweredCommand=max(stepCommandUs,measuredBoundary+margin);
    fprintf('Equilibrium powered floor: %.0f us; measured boundary %.0f us + %.0f us clearance, accepted step %.0f us. Below the floor: motor-off only.\n', ...
        firstPoweredCommand,measuredBoundary,margin,stepCommandUs);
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
    minimumAngle=min(equilibriumMap.Holds.AngleFromHangingDegrees(stablePowered));
    targetTolerance=AeropendulumEquilibriumMap.settings().targetToleranceDegrees;
    excluded=equilibriumMap.Targets.TargetFromHangingDegrees<minimumAngle-targetTolerance;
    if any(excluded)
        fprintf('Excluding targets below powered-floor coverage: %s degrees.\n', ...
            mat2str(equilibriumMap.Targets.TargetFromHangingDegrees(excluded)'));
        equilibriumMap.Targets(excluded,:)=[];
    end
    equilibriumEvidence=struct('rawRun',rawRun,'plan',plan,'Result',equilibriumMap);
    refinementPath=replace(equilibriumMapPath,'.mat','_refinement.mat');
    equilibriumEvidence=AeropendulumEquilibriumRefinement.run( ...
        cfg,protocol,systemDynamics,equilibriumEvidence,refinementPath);
    equilibriumMap=equilibriumEvidence.Result;
    save(equilibriumMapPath,'equilibriumMap','-append');
    save(outputPath,'equilibriumMap','equilibriumMapPath','refinementPath','-append');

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
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    coverage = identification.Coverage;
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
    modelData = struct("Mechanics",mechanics,"MotorOffCommandUs", 0, ...
        "DeadzoneBoundsUs", deadzone.OnsetBoundsUs-identification.Coordinates.InputOffsetUs, ...
        "CommandSpanUs", diff(identification.CommandLimits));
    fprintf('Deadzone sensitivity: %.0f..%.0f us above motor-off; observed repeated-sweep envelope, not a confidence interval.\n', ...
        modelData.DeadzoneBoundsUs);
    firstTrainingExperiment = getexp(training,1);
    delaySampleTimeSeconds = firstTrainingExperiment.Ts;
    delaySamples = model_fitting.InputDelaySearch.from_dynamics( ...
        systemDynamics, delaySampleTimeSeconds);
    fprintf('Delay search: step %.4f s; %.0f%% CI %.4f to %.4f s; sample delays %s (%d candidates per structure).\n', ...
        systemDynamics.InputDelay, 100*systemDynamics.ConfidenceLevel, ...
        systemDynamics.InputDelayLowerConfidence, systemDynamics.InputDelayUpperConfidence, ...
        mat2str(delaySamples), numel(delaySamples));
    specifications = AeropendulumModelCandidates.candidates(richness.CandidateOrders, settings, delaySamples, modelData);

    modelFitter = model_fitting.NonlinearModelComparison();
    selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
        'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
    limit=settings.maximumCandidateSeconds;
    checkpointPath=fullfile(plantRoot,'data','aeropendulum_candidate_checkpoint.mat');
    signature=struct('Training',training,'Validation',validation,'Config',cfg, ...
        'Dynamics',systemDynamics,'ModelData',modelData,'Settings',settings,'Names',string({specifications.Name}), ...
        'Sources',{AeropendulumModelCandidates.fitting_sources()});
    checkpoint=execution.CandidateCheckpoint(checkpointPath,signature,numel(specifications));
    fprintf('Per-candidate runtime limit: %.0f s; checkpoint: %s\n',limit,checkpointPath);
    modelFit = modelFitter.run(specifications, training, validation, test, selectionSettings, ...
        UseParallel=true,MaximumCandidateSeconds=limit, ...
        InitialOutcomes=checkpoint.Outcomes,Completed=@(index,outcome) checkpoint.completed(index,outcome));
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
        'Interpretation',"Repeated ascending arm-response bracket sensitivity; observed envelope only, not a confidence interval.");
    fprintf('Deadzone sensitivity: all bracket endpoints represented by eligible finalists: %d.\n', ...
        modelFit.DeadzoneSensitivity.AllEndpointsRepresented);
    fprintf('Samples strictly inside the onset bracket: training %d, validation %d; zero means onset was not directly excited.\n',samplesInsideBracket);
    modelFit.DelaySearch = struct('Samples',delaySamples, 'SampleTimeSeconds',delaySampleTimeSeconds, ...
        'StepDelaySeconds',systemDynamics.InputDelay, 'ConfidenceLevel',systemDynamics.ConfidenceLevel, ...
        'LowerConfidenceSeconds',systemDynamics.InputDelayLowerConfidence, ...
        'UpperConfidenceSeconds',systemDynamics.InputDelayUpperConfidence);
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
    uncertaintyEstimator = model_fitting.NonlinearModelUncertaintyEstimator();
    modelUncertainty = uncertaintyEstimator.run(modelFit, identification);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;
    save(outputPath, "modelUncertainty", "worst_case_relative_model_error", "-append");

    fprintf("Saved nonlinear model and measured coverage to %s\n", outputPath);
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "failed");
    rethrow(scriptError);
end


function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end
