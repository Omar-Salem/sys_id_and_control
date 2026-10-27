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
    restGuard = AeropendulumRestGuard();
    readFromRest = @(runCfg, runProtocol, input, runName) ...
        restGuard.acquire(runCfg, runProtocol, input, runName);
    settings = cfg.identification.modelSelection;
    % Validate search settings and available estimator interfaces before hardware use.
    AeropendulumModelInitializer.candidates([], 1, settings);
    [selection, thrustMapFitNewton, thrustMapPath] = ...
        AeropendulumStepSetup.prepare(cfg, plantRoot);
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings", "selection", "thrustMapPath");

    %% Stage 1: fit powered plant dynamics from the bounded step.
    dynamicsPlanner = SystemDynamicsPlanner( ...
        AeropendulumSystemDynamicsInputPolicy(selection.CommandUs), cfg, protocol);
    dynamicsPlan = dynamicsPlanner.run();
    dynamicsAcquisition = SystemDynamicsAcquisition(cfg, protocol, readFromRest);
    stepDataset = dynamicsAcquisition.run_candidate(dynamicsPlan, 1);
    baselineAngleRadians = restGuard.BaselineAngleRadians;
    save(outputPath, "stepDataset", "baselineAngleRadians", "-append");
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter());
    systemDynamics = dynamicsAnalysis.run(stepDataset);
    save(outputPath, "systemDynamics", "-append");

    %% Stage 2: find the aeropendulum breakaway command.
    deadzoneDiscovery = AeropendulumDeadzoneDiscovery( ...
        cfg, protocol, thrustMapFitNewton, readFromRest);
    deadzone = deadzoneDiscovery.run();
    save(outputPath, "deadzone", "-append");

    %% Stage 3: acquire training, validation, and test datasets.
    identificationAcquirer = AeropendulumIdentificationAcquirer( ...
        cfg, protocol, selection, systemDynamics, readFromRest);
    identification = identificationAcquirer.run(outputPath);
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    coverage = identification.Coverage;
    save(outputPath, "identification", "-append");

    %% Stage 4: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richness = richnessAnalysis.run(identification, systemDynamics);
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    save(outputPath, "richness", "-append");
    DataRichnessAnalysis.require_usable(richness);
    estimated_order = richness.EstimatedOrder;

    %% Stage 5: fit and rank nonlinear model candidates.
    modelData = struct("MotorOffCommandUs", 0, ...
        "CommandSpanUs", diff(identification.CommandLimits));
    modelInitializer = AeropendulumModelInitializer();
    initialModel = modelInitializer.run(cfg, systemDynamics, modelData, training);
    delaySamples = model_fitting.InputDelaySearch.candidates( ...
        systemDynamics.InputDelay, 1/cfg.mcu.sampleRateHz);
    specifications = AeropendulumModelInitializer.candidates(initialModel, richness.CandidateOrders, settings, delaySamples);

    modelFitter = model_fitting.NonlinearModelComparison();
    selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
        'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
    modelFit = modelFitter.run(specifications, training, validation, test, selectionSettings);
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
