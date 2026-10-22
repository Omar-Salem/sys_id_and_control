clc;
clear;
close all;

scriptTimer = tic;
try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    sysIdRoot = fileparts(fileparts(plantRoot));
    cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, cfg.outputs);
    settings = cfg.nonlinearIdentification;
    require_toolbox();
    % Validate search settings and available estimator interfaces before hardware use.
    build_aeropendulum_model_candidates([], settings);
    thrustMapPath = latest_artifact(fullfile(sysIdRoot, "plants", "thrust_stand"), ...
        "thrust_stand_static_map_*.mat");
    ringdownPath = fullfile(plantRoot, "data", "aeropendulum_ringdown.mat");
    mapArtifact = load(thrustMapPath, "thrustMapFitNewton");
    selection = select_aeropendulum_validation_step(cfg, mapArtifact.thrustMapFitNewton);
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings", "selection", "thrustMapPath", "ringdownPath");

    %% Stage 1: identify passive dynamics from a bounded step and motor-off decay.
    dynamicsAnalysis = AeropendulumDynamicsIdentification();
    systemDynamics = dynamicsAnalysis.run(cfg, protocol, selection, ringdownPath);
    passiveDynamics = systemDynamics.PassiveDynamics;
    save(outputPath, "systemDynamics", "passiveDynamics", "-append");

    %% Stage 2: discover the rising-command deadzone.
    deadzone = discover_aeropendulum_deadzone(cfg, protocol, mapArtifact.thrustMapFitNewton);
    save(outputPath, "deadzone", "-append");

    %% Stage 3: acquire independent training, validation, and test datasets.
    identificationAcquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection);
    identification = identificationAcquirer.run(outputPath);
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    coverage = identification.Coverage;
    save(outputPath, "identification", "-append");

    %% Stage 4: initialize the nonlinear physics model using the measured dynamics.
    modelData = struct("MotorOffCommandUs", 0, ...
        "CommandSpanUs", diff(identification.CommandLimits));
    modelInitializer = AeropendulumModelInitializer();
    model = modelInitializer.run(cfg, passiveDynamics, modelData, training);
    specifications = build_aeropendulum_model_candidates(model, settings);

    %% Stage 5: fit and rank nonlinear candidates using held-out experiments.
    modelFitter = model_fitting.NonlinearModelComparison();
    modelComparison = modelFitter.run(specifications, training, validation, test);
    model = modelComparison.BestModel;
    save(outputPath, "model", "modelData", "modelComparison", "-append");

    %% Stage 6: inspect the selected model on the independent test captures.
    comparisonOptions = compareOptions("InitialCondition", "z");
    [prediction, testFit] = compare(test, model, comparisonOptions);
    save(outputPath, "prediction", "testFit", "-append");
    figure("Name", "Aeropendulum nonlinear held-out test");
    compare(test, model, comparisonOptions);
    figure("Name", "Aeropendulum nonlinear test residuals");
    resid(test, model);
    fprintf("Saved nonlinear model and measured coverage to %s\n", outputPath);
    print_script_elapsed_time(scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time(scriptTimer, "failed");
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


function print_script_elapsed_time(scriptTimer, state)
fprintf('\nAeropendulum open-loop %s in %.2f seconds.\n', state, toc(scriptTimer));
end
