clc;
clear;
close all;
setup_sys_id_paths;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);
    restGuard = acquisition.BaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds);
    readFromRest = @(runCfg, runProtocol, input, runName) ...
        restGuard.acquire(runCfg, runProtocol, input, runName);
    settings = cfg.identification.modelSelection;
    % Validate search settings and available estimator interfaces before hardware use.
    preflightNormalization = struct('MotorOffCommandUs',0, ...
        'CommandSpanUs',diff(signals.ActuatorInput.configured_input_limits(cfg.actuators)));
    AeropendulumModelCandidates.candidates(1, settings, 0, preflightNormalization);
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings");

    %% Stage 1: discover deadzone and map equilibria in one capture.
    restGuard.wait(cfg,protocol);
    equilibriumMapPath = fullfile(outputDirectory,"aeropendulum_equilibrium_map_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    dynamics=[];
    plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics);
    save(equilibriumMapPath,'cfg','dynamics','plan');
    fprintf('Combined deadzone/equilibrium sweep: %.0f..%.0f us, ascending then descending; %.2f s per level, up to %.1f s planned signal.\n', ...
        plan.CommandBoundsUs,plan.SamplesPerLevel/cfg.mcu.sampleRateHz,plan.ExpectedSeconds);
    fprintf('Per level: %.2f s settling allowance + %d stability windows of %.2f s; unstable levels are rejected.\n', ...
        plan.SettlingSampleCount/cfg.mcu.sampleRateHz,AeropendulumEquilibriumMap.settings().settledWindowCount, ...
        plan.WindowSampleCount/cfg.mcu.sampleRateHz);
    fprintf('Motor-off baseline and return: %.0f us.\n',plan.LevelsUs(1));
    fprintf('Live filtered-angle supervision; reach %.1f° (%.4f rad) from hanging, then staircase down.\n', ...
        cfg.safeStep.maximumExcursionFromHangingDegrees,deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees));
    fprintf('Host latency and momentum can still produce overshoot; firmware is unchanged.\n');
    [rawRun,plan,acquisitionStatus] = AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics);
    save(equilibriumMapPath,'rawRun','plan','acquisitionStatus','-append');
    assert(~acquisitionStatus.AngleLimitReached,'EquilibriumMap:AngleLimit', ...
        'Mapping stopped at motor-off: %s. Capture saved; do not use this map for identification.',acquisitionStatus.Reason);
    acquisition.RunValidator.validate_acquisition(rawRun,plan.Commands,protocol, ...
        cfg.mcu.sampleRateHz,'aeropendulum equilibrium map');
    result = AeropendulumEquilibriumMap.analyze(cfg,plan,rawRun);
    deadzone = result.Deadzone;
    save(equilibriumMapPath,'result','deadzone','-append');
    fprintf('Deadzone confirmed: %d; bracket %.0f..%.0f us; movement threshold %.3f° (%.5f rad).\n', ...
        deadzone.Confirmed,deadzone.LowerBoundUs,deadzone.BreakawayCommandUs, ...
        rad2deg(deadzone.MovementThresholdRadians),deadzone.MovementThresholdRadians);
    fprintf('Hanging-reference return shift: %+.3f° (%+.5f rad); reference stable: %d.\n', ...
        result.ReturnShiftDegrees,deg2rad(result.ReturnShiftDegrees),result.ReferenceStable);
    fprintf('Saved equilibrium map: %s\n',equilibriumMapPath);
    equilibriumMap=result;
    equilibriumEvidence = load(equilibriumMapPath,'rawRun','plan');
    equilibriumEvidence.Result = equilibriumMap;
    save(outputPath,'equilibriumMap','equilibriumMapPath','-append');
    deadzone=equilibriumMap.Deadzone;
    stepCommandUs=AeropendulumEquilibriumMap.step_command(cfg,equilibriumMap);
    save(outputPath,'deadzone','stepCommandUs','-append');

    %% Stage 2: fit dynamics with the mapped half-excursion step.
    dynamicsPlanner = SystemDynamicsPlanner( ...
        stepCommandUs, cfg, protocol);
    dynamicsPlan = dynamicsPlanner.run();
    dynamicsAcquisition = SystemDynamicsAcquisition(cfg, protocol, readFromRest);
    stepDataset = dynamicsAcquisition.run_candidate(dynamicsPlan, 1);
    baselineAngleRadians = restGuard.BaselineOutput;
    save(outputPath, "stepDataset", "baselineAngleRadians", "-append");
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter());
    systemDynamics = dynamicsAnalysis.run(stepDataset);
    save(outputPath, "systemDynamics", "-append");

    refinementPath=replace(equilibriumMapPath,'.mat','_refinement.mat');
    equilibriumEvidence=AeropendulumEquilibriumRefinement.run( ...
        cfg,protocol,systemDynamics,equilibriumEvidence,refinementPath);
    equilibriumMap=equilibriumEvidence.Result;
    deadzone = equilibriumMap.Deadzone;
    save(outputPath,'deadzone','equilibriumMap','equilibriumMapPath','refinementPath','-append');
    assert(deadzone.Confirmed,'AeropendulumDeadzone:NotFound', ...
        'The combined sweep did not establish a deadzone with a stable hanging reference. Review the saved capture.');

    %% Stage 3: identify free mechanics from independent motor-off releases.
    ringdownPath=fullfile(outputDirectory,"aeropendulum_ringdown_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    ringdown=AeropendulumRingdown.run(cfg,protocol,systemDynamics,restGuard,ringdownPath,equilibriumMap);
    save(outputPath,'ringdown','ringdownPath','-append');

    %% Stage 4: acquire mapped identification experiments.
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
    if ringdown.Usable
        for experiment=1:numel(ringdown.Training.ExperimentName)
            decay=getexp(ringdown.Training,experiment);
            time=(0:size(decay.OutputData,1)-1)'*decay.Ts;
            identification=IdentificationDataset.append_training(identification,decay,time, ...
                repmat(identification.Coordinates.InputOffsetUs,numel(time),1), ...
                sprintf('ringdown_training_%d',experiment));
        end
        identification.Training=identification.DataSets(1).IdData;
        identification.DataSets(1).InputSamples=identification.Training.InputData;
        identification.DataSets(1).OutputSamples=identification.Training.OutputData;
        identification.Coverage.TrainingAngleRangeRadians=IdentificationDataset.output_range(identification.Training);
    end
    identification.Ringdown=ringdown;
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    coverage = identification.Coverage;
    save(outputPath, "identification", "-append");

    %% Stage 5: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richnessIdentification = AeropendulumIdentificationDataset.richness_data(identification);
    fprintf('Richness checks use excitation only; motor-off baseline, preparation and calibration ramp are excluded.\n');
    richness = richnessAnalysis.run(richnessIdentification, systemDynamics);
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    save(outputPath, "richness", "-append");
    DataRichnessAnalysis.require_usable(richness);
    estimated_order = richness.EstimatedOrder;

    %% Stage 6: fit and rank nonlinear model candidates.
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    modelData = struct("MotorOffCommandUs", 0, ...
        "CommandSpanUs", diff(identification.CommandLimits));
    trainingSnapshot = struct('identification',identification,'systemDynamics',systemDynamics,'ringdown',ringdown);
    [equilibriumModel,equilibriumCalibration] = AeropendulumEquilibriumOde.fixed_model( ...
        trainingSnapshot,cfg.mcu.sampleRateHz,modelData);
    modelData.EquilibriumCalibration = equilibriumCalibration;
    firstTrainingExperiment = getexp(training,1);
    delaySampleTimeSeconds = firstTrainingExperiment.Ts;
    delaySamples = model_fitting.InputDelaySearch.from_dynamics( ...
        systemDynamics, delaySampleTimeSeconds);
    fprintf('Delay search: step %.4f s; %.0f%% CI %.4f to %.4f s; sample delays %s (%d candidates per structure).\n', ...
        systemDynamics.InputDelay, 100*systemDynamics.ConfidenceLevel, ...
        systemDynamics.InputDelayLowerConfidence, systemDynamics.InputDelayUpperConfidence, ...
        mat2str(delaySamples), numel(delaySamples));
    specifications = AeropendulumModelCandidates.candidates(richness.CandidateOrders, settings, delaySamples, modelData, equilibriumModel);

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

    %% Stage 7: estimate plant uncertainty across the identified frequency band.
    uncertaintyEstimator = model_fitting.NonlinearModelUncertaintyEstimator();
    modelUncertainty = uncertaintyEstimator.run(modelFit, identification);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;
    save(outputPath, "modelUncertainty", "worst_case_relative_model_error", "-append");

    %% Stage 8: tune and compare controller candidates.
    controllerOutputDirectory=fullfile(outputDirectory,'controller_design');
    controllerDesign=AeropendulumControllerTuner.tune( ...
        cfg,modelFit,modelUncertainty,systemDynamics,controllerOutputDirectory);
    save(outputPath,'controllerDesign','-append');

    %% Stage 9: evaluate controller robustness.
    controllerDesign=AeropendulumControllerRobustness.evaluate_candidates(controllerDesign,modelFit,controllerOutputDirectory);
    save(outputPath,'controllerDesign','-append');

    %% Stage 10: verify deployment readiness.
    controllerDesign=AeropendulumDeploymentReadinessChecker.evaluate_candidates(controllerDesign,cfg,identification,controllerOutputDirectory);
    save(outputPath,'controllerDesign','-append');

    %% Stage 11: generate controller firmware.
    controllerDesign=AeropendulumControllerCodeGenerator.generate_selected(controllerDesign,cfg,controllerOutputDirectory);
    controller_is_robust = controllerDesign.ControllerIsRobust;
    controller_is_deployment_ready = controllerDesign.ControllerIsDeploymentReady;
    save(outputPath,'controllerDesign','controller_is_robust','controller_is_deployment_ready','-append');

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
