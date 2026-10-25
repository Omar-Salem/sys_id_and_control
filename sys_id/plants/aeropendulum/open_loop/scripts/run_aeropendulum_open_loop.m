clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    sysIdRoot = fileparts(fileparts(plantRoot));
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);
    restGuard = AeropendulumRestGuard();
    readFromRest = @(runCfg, runProtocol, input, runName) ...
        restGuard.acquire(runCfg, runProtocol, input, runName);
    settings = cfg.identification.modelSelection;
    require_toolbox();
    % Validate search settings and available estimator interfaces before hardware use.
    AeropendulumModelInitializer.candidates([], 1, settings);
    thrustMapPath = latest_artifact(fullfile(sysIdRoot, "plants", "thrust_stand"), ...
        "thrust_stand_static_map_*.mat");
    ringdownPath = fullfile(plantRoot, "data", "aeropendulum_ringdown.mat");
    mapArtifact = load(thrustMapPath, "thrustMapFitNewton");
    selection = AeropendulumStepSafety.select_step(cfg, mapArtifact.thrustMapFitNewton);
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings", "selection", "thrustMapPath", "ringdownPath");

    %% Stage 1: fit plant dynamics from a bounded step and motor-off decay.
    dynamicsPlanner = SystemDynamicsPlanner( ...
        AeropendulumSystemDynamicsInputPolicy(selection.CommandUs), cfg, protocol);
    dynamicsPlan = dynamicsPlanner.run();
    passiveStep = dynamicsPlan.Candidates(1);
    fullRun = readFromRest( ...
        cfg, protocol, passiveStep.InputVector, "aeropendulum passive-identification step");
    baselineAngleRadians = restGuard.BaselineAngleRadians;
    save(outputPath, "baselineAngleRadians", "-append");
    save(ringdownPath, "fullRun", "cfg", "selection", "passiveStep", "baselineAngleRadians");
    ringdownAcquisition = AeropendulumRingdownAcquisition(cfg, protocol, ringdownPath);
    [decayRun, passiveDynamics] = ringdownAcquisition.run();
    systemDynamics = struct('PassiveDynamics', passiveDynamics, 'StepRun', fullRun, ...
        'DecayRun', decayRun, 'ArtifactPath', ringdownPath);
    % The measured passive amplitude envelope decays as exp(-t/Tau).
    systemDynamics.Tau = 1 / (passiveDynamics.dampingRatio * passiveDynamics.naturalFrequencyRadPerSecond);
    fprintf('Measured free-decay amplitude time constant: %.3f s.\n', systemDynamics.Tau);
    save(outputPath, "systemDynamics", "passiveDynamics", "-append");

    %% Stage 2: find the aeropendulum breakaway command.
    deadzoneDiscovery = AeropendulumDeadzoneDiscovery( ...
        cfg, protocol, mapArtifact.thrustMapFitNewton, readFromRest);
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
    richnessAnalysis = AeropendulumDataRichnessAnalysis();
    richness = richnessAnalysis.run(identification, passiveDynamics);
    richness_check_table = richness.CheckTable;
    save(outputPath, "richness", "-append");
    if ~richness.Passed
        error('AeropendulumIdentification:InsufficientRichness', ...
            'Dataset richness failed. Review the saved richness.CheckTable before fitting.');
    end
    estimated_order = richness.EstimatedOrder;

    %% Stage 5: fit and rank nonlinear model candidates.
    modelData = struct("MotorOffCommandUs", 0, ...
        "CommandSpanUs", diff(identification.CommandLimits));
    modelInitializer = AeropendulumModelInitializer();
    initialModel = modelInitializer.run(cfg, passiveDynamics, modelData, training);
    specifications = AeropendulumModelInitializer.candidates(initialModel, richness.CandidateOrders, settings);

    modelFitter = model_fitting.NonlinearModelComparison();
    modelFit = modelFitter.run(specifications, training, validation, test);
    candidateRows = modelFit.Candidates;
    bestCandidate = candidateRows(1);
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

function require_toolbox()
if exist('idnlgrey', 'file') ~= 2 || exist('nlgreyest', 'file') ~= 2
    error("AeropendulumIdentification:MissingToolbox", ...
        "System Identification Toolbox is required.");
end
end

function path = latest_artifact(root, pattern)
files = dir(fullfile(root, pattern));
if isempty(files)
    error("AeropendulumIdentification:MissingCalibration", ...
        "No %s under %s. Run the calibration first.", pattern, root);
end
[~, index] = max([files.datenum]);
path = fullfile(files(index).folder, files(index).name);
end


function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end
